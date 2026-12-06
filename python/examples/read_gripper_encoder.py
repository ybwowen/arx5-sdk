#!/usr/bin/env python3
"""Continuously read an ARX DM gripper encoder.

The ARX SDK stores each DM motor's reply on CAN ID 0.  The low nibble of the
first data byte identifies the motor; the gripper of the X5 is normally ID 8.

Examples:
  # Default: clear a latched fault, enable ID 8, then read at zero gain.
  python3 read_gripper_encoder.py can2

  # Select the unique 2*pi branch inside the saved [closed, open] travel.
  python3 read_gripper_encoder.py can2 \
    --gripper-limits-override 0.0 5.03 --gripper-width 0.088

  # Fully passive diagnostic: never send a CAN frame.
  python3 read_gripper_encoder.py can2 --passive

The default mode never resets the motor zero and never writes motor parameters.
Use ``--set-zero`` only when setting the current gripper position to zero is
acceptable, or ``--passive`` to transmit no CAN frames.
"""

from __future__ import annotations

import argparse
import errno
import math
import select
import socket
import statistics
import struct
import sys
import time
from dataclasses import dataclass


CAN_FRAME = struct.Struct("=IB3x8s")
CAN_SFF_MASK = 0x7FF
POSITION_MIN, POSITION_MAX = -12.5, 12.5
VELOCITY_MIN, VELOCITY_MAX = -45.0, 45.0
TORQUE_MIN, TORQUE_MAX = -18.0, 18.0
ENABLE = bytes.fromhex("ff ff ff ff ff ff ff fc")
DISABLE = bytes.fromhex("ff ff ff ff ff ff ff fd")
CLEAR_FAULT = bytes.fromhex("ff ff ff ff ff ff ff fb")
SET_ZERO = bytes.fromhex("ff ff ff ff ff ff ff fe")


@dataclass(frozen=True)
class Feedback:
    motor_id: int
    error: int
    position_raw: int
    position_rad: float
    velocity_rad_s: float
    torque_nm: float
    temperature_c: int


@dataclass(frozen=True)
class CompensatedPosition:
    position_rad: float
    turns: int
    opening_ratio: float


@dataclass(frozen=True)
class GripperPositionCompensator:
    """Recover a canonical gripper angle from a power-cycle 2*pi branch."""

    closed_rad: float
    open_rad: float
    tolerance_rad: float = 0.05

    def __post_init__(self) -> None:
        if not all(
            math.isfinite(value)
            for value in (self.closed_rad, self.open_rad, self.tolerance_rad)
        ):
            raise ValueError("gripper limits and tolerance must be finite")
        if self.closed_rad == self.open_rad:
            raise ValueError("closed and open gripper limits must be different")
        if self.tolerance_rad < 0.0:
            raise ValueError("gripper compensation tolerance must not be negative")
        if abs(self.open_rad - self.closed_rad) + 2.0 * self.tolerance_rad >= 2.0 * math.pi:
            raise ValueError(
                "gripper travel plus twice the tolerance must be smaller than 2*pi"
            )

    def compensate(self, measured_rad: float) -> CompensatedPosition:
        if not math.isfinite(measured_rad):
            raise ValueError("measured gripper position is not finite")

        lower = min(self.closed_rad, self.open_rad)
        upper = max(self.closed_rad, self.open_rad)
        midpoint = (lower + upper) / 2.0
        nearest_turn = round((midpoint - measured_rad) / (2.0 * math.pi))
        candidates = [
            (measured_rad + 2.0 * math.pi * turns, turns)
            for turns in (nearest_turn - 1, nearest_turn, nearest_turn + 1)
            if lower - self.tolerance_rad
            <= measured_rad + 2.0 * math.pi * turns
            <= upper + self.tolerance_rad
        ]
        if len(candidates) != 1:
            candidate_text = ", ".join(f"{value:+.6f}" for value, _ in candidates)
            raise ValueError(
                "expected one compensated gripper position in "
                f"[{lower:+.6f}, {upper:+.6f}] rad, got "
                f"{len(candidates)} ({candidate_text or 'none'}) for measured "
                f"{measured_rad:+.6f} rad"
            )

        position_rad, turns = candidates[0]
        opening_ratio = (position_rad - self.closed_rad) / (
            self.open_rad - self.closed_rad
        )
        return CompensatedPosition(position_rad, turns, opening_ratio)


def uint_to_float(value: int, minimum: float, maximum: float, bits: int) -> float:
    return value * (maximum - minimum) / ((1 << bits) - 1) + minimum


def float_to_uint(value: float, minimum: float, maximum: float, bits: int) -> int:
    value = min(maximum, max(minimum, value))
    return int((value - minimum) * ((1 << bits) - 1) / (maximum - minimum))


def decode_feedback(can_id: int, dlc: int, data: bytes) -> Feedback | None:
    """Decode one SDK DM feedback frame, or return None for unrelated traffic."""
    if can_id & CAN_SFF_MASK != 0 or not 6 <= dlc <= 8:
        return None
    motor_and_error = data[0]
    motor_id = motor_and_error & 0x0F
    if not motor_id:
        return None
    position_raw = (data[1] << 8) | data[2]
    velocity_raw = (data[3] << 4) | (data[4] >> 4)
    torque_raw = ((data[4] & 0x0F) << 8) | data[5]
    return Feedback(
        motor_id=motor_id,
        error=motor_and_error >> 4,
        position_raw=position_raw,
        position_rad=uint_to_float(position_raw, POSITION_MIN, POSITION_MAX, 16),
        velocity_rad_s=uint_to_float(velocity_raw, VELOCITY_MIN, VELOCITY_MAX, 12),
        torque_nm=uint_to_float(torque_raw, TORQUE_MIN, TORQUE_MAX, 12),
        temperature_c=data[6] if dlc >= 7 else -1,
    )


def zero_gain_command() -> bytes:
    """Build the SDK's MIT command with all gains, targets and torque zero."""
    position = float_to_uint(0.0, POSITION_MIN, POSITION_MAX, 16)
    velocity = float_to_uint(0.0, VELOCITY_MIN, VELOCITY_MAX, 12)
    kp = float_to_uint(0.0, 0.0, 500.0, 12)
    kd = float_to_uint(0.0, 0.0, 5.0, 12)
    torque = float_to_uint(0.0, TORQUE_MIN, TORQUE_MAX, 12)
    return bytes(
        (
            position >> 8,
            position & 0xFF,
            velocity >> 4,
            ((velocity & 0x0F) << 4) | (kp >> 8),
            kp & 0xFF,
            kd >> 4,
            ((kd & 0x0F) << 4) | (torque >> 8),
            torque & 0xFF,
        )
    )


def send_frame(bus: socket.socket, motor_id: int, payload: bytes) -> None:
    frame = CAN_FRAME.pack(motor_id, len(payload), payload)
    deadline = time.monotonic() + 0.25
    while True:
        try:
            if bus.send(frame) != len(frame):
                raise OSError("incomplete CAN frame write")
            return
        except OSError as exc:
            if exc.errno != errno.ENOBUFS or time.monotonic() >= deadline:
                raise
            # can2 has a short TX queue and normally carries the six joint
            # loops too.  Wait for one slot instead of failing initialization.
            time.sleep(0.001)


def configure_feedback_socket(bus: socket.socket, interface: str) -> None:
    """Filter a SocketCAN socket to SDK DM replies and bind it."""
    bus.setsockopt(
        socket.SOL_CAN_RAW,
        socket.CAN_RAW_FILTER,
        struct.pack("=II", 0, CAN_SFF_MASK),
    )
    bus.bind((interface,))


def initialize_active_gripper(
    bus: socket.socket,
    motor_id: int,
    *,
    clear_fault: bool = True,
    set_zero: bool = False,
) -> None:
    """Run the gripper-only SDK handshake without enabling position gains."""
    poll_payload = zero_gain_command()
    if clear_fault:
        send_frame(bus, motor_id, CLEAR_FAULT)
        time.sleep(0.1)
        for _ in range(10):
            send_frame(bus, motor_id, ENABLE)
            time.sleep(0.003)
    send_frame(bus, motor_id, ENABLE)
    if set_zero:
        for _ in range(10):
            send_frame(bus, motor_id, poll_payload)
            time.sleep(0.003)
        send_frame(bus, motor_id, SET_ZERO)
        for _ in range(10):
            send_frame(bus, motor_id, poll_payload)
            time.sleep(0.003)


def run(
    interface: str,
    motor_id: int,
    active: bool,
    clear_fault: bool,
    set_zero: bool,
    timeout_s: float,
    duration_s: float | None,
    compensator: GripperPositionCompensator | None,
    gripper_width_m: float | None,
    summary_only: bool,
) -> int:
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        # The SDK sends all DM replies on standard CAN ID 0.  Filtering here
        # keeps a busy six-axis control bus from starving the reader.
        configure_feedback_socket(bus, interface)
        if active:
            # This is the gripper-only equivalent of the SDK initialization.
            # clear_fault is not reset_zero_readout; set_zero remains explicit.
            initialize_active_gripper(
                bus,
                motor_id,
                clear_fault=clear_fault,
                set_zero=set_zero,
            )
        print(
            f"{interface}: motor_id={motor_id}; "
            f"mode={('ID8 clear/enable + set-current-zero + polling' if set_zero else 'ID8 clear/enable + polling') if active else 'passive listen'}; "
            "Ctrl+C to stop.",
            flush=True,
        )
        if compensator is not None:
            width_text = (
                ""
                if gripper_width_m is None
                else f", width={gripper_width_m:.6f} m"
            )
            print(
                "2*pi compensation enabled: "
                f"closed={compensator.closed_rad:+.6f} rad, "
                f"open={compensator.open_rad:+.6f} rad, "
                f"tolerance={compensator.tolerance_rad:.6f} rad{width_text}.",
                flush=True,
            )
        poll_payload = zero_gain_command()
        started = last_reply = last_print = time.monotonic()
        next_poll = started
        samples = 0
        intervals: list[float] = []
        compensated_samples: list[CompensatedPosition] = []
        try:
            while True:
                now = time.monotonic()
                if duration_s is not None and now - started >= duration_s:
                    break
                if now - last_reply > timeout_s:
                    mode_hint = " Try the default active mode only after stopping other controllers." if not active else ""
                    print(
                        f"No valid feedback from motor {motor_id} for {timeout_s:.1f}s.{mode_hint}",
                        file=sys.stderr,
                    )
                    return 2
                if active and now >= next_poll:
                    send_frame(bus, motor_id, poll_payload)
                    next_poll = now + 0.05  # Match the SDK diagnostic's 20 Hz polling.
                wake_at = min(last_reply + timeout_s, next_poll if active else last_reply + timeout_s)
                readable, _, _ = select.select([bus], [], [], max(0.001, wake_at - time.monotonic()))
                if not readable:
                    continue
                frame = bus.recv(CAN_FRAME.size)
                if len(frame) != CAN_FRAME.size:
                    continue
                can_id, dlc, data = CAN_FRAME.unpack(frame)
                feedback = decode_feedback(can_id, dlc, data)
                if feedback is None or feedback.motor_id != motor_id:
                    continue
                compensation_text = ""
                if compensator is not None:
                    try:
                        compensated = compensator.compensate(feedback.position_rad)
                    except ValueError as exc:
                        print(f"Compensation error: {exc}", file=sys.stderr)
                        return 3
                    compensated_samples.append(compensated)
                    width_text = ""
                    if gripper_width_m is not None:
                        width_text = (
                            f" width={compensated.opening_ratio * gripper_width_m:+.6f} m"
                        )
                    compensation_text = (
                        f"  comp={compensated.position_rad:+.6f} rad"
                        f"  turns={compensated.turns:+d}"
                        f"  opening={100.0 * compensated.opening_ratio:+6.2f}%"
                        f"{width_text}"
                    )
                now = time.monotonic()
                interval = now - last_reply
                if samples:
                    intervals.append(interval)
                last_reply = now
                samples += 1
                if not summary_only and now - last_print >= 0.05:
                    hz = 1.0 / interval if samples > 1 and interval > 0.0 else math.nan
                    temperature = "n/a" if feedback.temperature_c < 0 else f"{feedback.temperature_c}C"
                    print(
                        f"raw={feedback.position_raw:5d}  pos={feedback.position_rad:+.6f} rad  "
                        f"vel={feedback.velocity_rad_s:+.3f} rad/s  tau={feedback.torque_nm:+.3f} Nm  "
                        f"temp={temperature}  error=0x{feedback.error:X}  rate={hz:5.1f} Hz"
                        f"{compensation_text}",
                        flush=True,
                    )
                    last_print = now
        except KeyboardInterrupt:
            pass
        finally:
            if active:
                try:
                    send_frame(bus, motor_id, DISABLE)
                except OSError as exc:
                    print(f"Could not disable motor {motor_id}: {exc}", file=sys.stderr)
        if not samples:
            print(f"No feedback from motor {motor_id}.", file=sys.stderr)
            return 2
        if intervals:
            print(
                f"Summary: {samples} samples; mean={sum(intervals) / len(intervals):.4f}s; "
                f"max_gap={max(intervals):.4f}s.",
                flush=True,
            )
        if compensated_samples:
            positions = [sample.position_rad for sample in compensated_samples]
            ratios = [sample.opening_ratio for sample in compensated_samples]
            turn_values = sorted({sample.turns for sample in compensated_samples})
            width_text = ""
            if gripper_width_m is not None:
                widths = [ratio * gripper_width_m for ratio in ratios]
                width_text = (
                    f"; median_width={statistics.median(widths):+.6f} m"
                    f"; width_p2p={max(widths) - min(widths):.6f} m"
                )
            print(
                "Compensation summary: "
                f"median_pos={statistics.median(positions):+.6f} rad; "
                f"pos_p2p={max(positions) - min(positions):.6f} rad; "
                f"median_opening={100.0 * statistics.median(ratios):+.4f}%; "
                f"turns={turn_values}{width_text}.",
                flush=True,
            )
        return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("interface", help="SocketCAN interface, e.g. can2")
    parser.add_argument("--motor-id", type=int, default=8, help="DM motor ID (default: 8 for X5 gripper)")
    parser.add_argument(
        "--active",
        action="store_true",
        help="legacy no-op: active initialization is now the default",
    )
    parser.add_argument(
        "--clear-fault",
        action="store_true",
        help="legacy no-op: the SDK DM clear command is now sent by default",
    )
    parser.add_argument("--passive", action="store_true", help="only listen; never transmit CAN frames")
    parser.add_argument(
        "--no-clear-fault",
        action="store_true",
        help="enable and zero-gain poll without first sending the SDK DM clear command",
    )
    parser.add_argument(
        "--set-zero",
        action="store_true",
        help="send FE and set the current gripper position as zero (not needed for reading)",
    )
    parser.add_argument("--timeout", type=float, default=2.0, help="seconds without selected feedback before failure")
    parser.add_argument("--duration", type=float, default=None, help="optional capture duration in seconds")
    parser.add_argument(
        "--gripper-limits-override",
        "--limits",
        nargs=2,
        type=float,
        metavar=("CLOSED_RAD", "OPEN_RAD"),
        help=(
            "saved closed/open motor angles in one continuous branch; enable "
            "power-cycle 2*pi compensation"
        ),
    )
    parser.add_argument(
        "--compensation-tolerance",
        type=float,
        default=0.05,
        metavar="RAD",
        help="allowed angle outside either saved endpoint (default: 0.05 rad)",
    )
    parser.add_argument(
        "--gripper-width",
        type=float,
        default=None,
        metavar="METERS",
        help="optional physical full-open width used to print compensated width",
    )
    parser.add_argument(
        "--summary-only",
        action="store_true",
        help="suppress per-frame output and print stable-value statistics at exit",
    )
    args = parser.parse_args()
    if not 1 <= args.motor_id <= 15:
        parser.error("--motor-id must be between 1 and 15")
    if args.timeout <= 0.0 or args.duration is not None and args.duration <= 0.0:
        parser.error("--timeout and --duration must be positive")
    if args.gripper_width is not None and args.gripper_width <= 0.0:
        parser.error("--gripper-width must be positive")
    if args.gripper_width is not None and args.gripper_limits_override is None:
        parser.error("--gripper-width requires --gripper-limits-override")
    compensator = None
    if args.gripper_limits_override is not None:
        try:
            compensator = GripperPositionCompensator(
                args.gripper_limits_override[0],
                args.gripper_limits_override[1],
                args.compensation_tolerance,
            )
        except ValueError as exc:
            parser.error(str(exc))
    active = not args.passive
    clear_fault = active and not args.no_clear_fault
    set_zero = active and args.set_zero
    return run(
        args.interface,
        args.motor_id,
        active,
        clear_fault,
        set_zero,
        args.timeout,
        args.duration,
        compensator,
        args.gripper_width,
        args.summary_only,
    )


if __name__ == "__main__":
    raise SystemExit(main())
