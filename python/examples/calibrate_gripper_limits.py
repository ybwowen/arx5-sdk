#!/usr/bin/env python3
"""Capture persistent ARX gripper [closed, open] motor-angle endpoints.

The operator moves the gripper manually. This tool only clears/enables motor 8
and sends zero-gain, zero-torque polling commands. It never sends the DM FE
set-zero command and never moves the gripper automatically.
"""

from __future__ import annotations

import argparse
import math
import select
import socket
import statistics
import sys
import time
from dataclasses import dataclass

from read_gripper_encoder import (
    CAN_FRAME,
    DISABLE,
    Feedback,
    GripperPositionCompensator,
    configure_feedback_socket,
    decode_feedback,
    initialize_active_gripper,
    send_frame,
    zero_gain_command,
)


@dataclass(frozen=True)
class EndpointStatistics:
    sample_count: int
    median_position_rad: float
    position_p2p_rad: float
    median_velocity_rad_s: float
    max_abs_velocity_rad_s: float


def collect_endpoint(
    bus: socket.socket,
    motor_id: int,
    duration_s: float,
    feedback_timeout_s: float,
) -> EndpointStatistics:
    positions: list[float] = []
    velocities: list[float] = []
    poll_payload = zero_gain_command()
    started = last_reply = next_poll = time.monotonic()

    while time.monotonic() - started < duration_s:
        now = time.monotonic()
        if now - last_reply > feedback_timeout_s:
            raise RuntimeError(
                f"no valid motor {motor_id} feedback for "
                f"{feedback_timeout_s:.1f} seconds"
            )
        if now >= next_poll:
            send_frame(bus, motor_id, poll_payload)
            next_poll = now + 0.05
        wake_at = min(next_poll, last_reply + feedback_timeout_s)
        readable, _, _ = select.select(
            [bus], [], [], max(0.001, wake_at - time.monotonic())
        )
        if not readable:
            continue
        frame = bus.recv(CAN_FRAME.size)
        if len(frame) != CAN_FRAME.size:
            continue
        can_id, dlc, data = CAN_FRAME.unpack(frame)
        feedback: Feedback | None = decode_feedback(can_id, dlc, data)
        if feedback is None or feedback.motor_id != motor_id:
            continue
        last_reply = time.monotonic()
        positions.append(feedback.position_rad)
        velocities.append(feedback.velocity_rad_s)

    if not positions:
        raise RuntimeError(f"no valid motor {motor_id} samples collected")
    return EndpointStatistics(
        sample_count=len(positions),
        median_position_rad=statistics.median(positions),
        position_p2p_rad=max(positions) - min(positions),
        median_velocity_rad_s=statistics.median(velocities),
        max_abs_velocity_rad_s=max(abs(value) for value in velocities),
    )


def endpoint_is_stable(
    stats: EndpointStatistics,
    position_p2p_max_rad: float,
    velocity_median_max_rad_s: float,
) -> bool:
    return (
        stats.position_p2p_rad <= position_p2p_max_rad
        and abs(stats.median_velocity_rad_s) <= velocity_median_max_rad_s
    )


def capture_stable_endpoint(
    name: str,
    bus: socket.socket,
    motor_id: int,
    duration_s: float,
    feedback_timeout_s: float,
    position_p2p_max_rad: float,
    velocity_median_max_rad_s: float,
) -> EndpointStatistics:
    while True:
        input(
            f"Manually place the gripper at the mechanical {name} endpoint, "
            "hold it still, then press Enter to sample (Ctrl+C aborts): "
        )
        stats = collect_endpoint(
            bus, motor_id, duration_s, feedback_timeout_s
        )
        print(
            f"{name}: samples={stats.sample_count}, "
            f"median={stats.median_position_rad:+.6f} rad, "
            f"p2p={stats.position_p2p_rad:.6f} rad, "
            f"median_vel={stats.median_velocity_rad_s:+.4f} rad/s, "
            f"max_abs_vel={stats.max_abs_velocity_rad_s:.4f} rad/s",
            flush=True,
        )
        if endpoint_is_stable(
            stats, position_p2p_max_rad, velocity_median_max_rad_s
        ):
            return stats
        print(
            "Endpoint was not stable enough; keep the gripper still and retry.",
            file=sys.stderr,
        )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("interface", help="SocketCAN interface, e.g. can1")
    parser.add_argument("--motor-id", type=int, default=8)
    parser.add_argument("--sample-duration", type=float, default=3.0)
    parser.add_argument("--feedback-timeout", type=float, default=2.0)
    parser.add_argument("--gripper-width", type=float, default=0.088)
    parser.add_argument("--limits-tolerance", type=float, default=0.05)
    parser.add_argument("--position-p2p-max", type=float, default=0.005)
    parser.add_argument("--velocity-median-max", type=float, default=0.1)
    args = parser.parse_args()
    if not 1 <= args.motor_id <= 15:
        parser.error("--motor-id must be between 1 and 15")
    for name in (
        "sample_duration", "feedback_timeout", "gripper_width",
        "position_p2p_max", "velocity_median_max",
    ):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0.0:
            parser.error(f"--{name.replace('_', '-')} must be finite and positive")
    if not math.isfinite(args.limits_tolerance) or args.limits_tolerance < 0.0:
        parser.error("--limits-tolerance must be finite and non-negative")
    return args


def main() -> int:
    args = parse_args()
    print(
        "Safety: stop all arm controllers first. This tool will NOT send FE, "
        "set a zero, or drive the gripper.",
        flush=True,
    )

    closed: EndpointStatistics
    opened: EndpointStatistics
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        configure_feedback_socket(bus, args.interface)
        initialize_active_gripper(bus, args.motor_id)
        try:
            closed = capture_stable_endpoint(
                "closed", bus, args.motor_id, args.sample_duration,
                args.feedback_timeout, args.position_p2p_max,
                args.velocity_median_max,
            )
            opened = capture_stable_endpoint(
                "open", bus, args.motor_id, args.sample_duration,
                args.feedback_timeout, args.position_p2p_max,
                args.velocity_median_max,
            )
        finally:
            try:
                send_frame(bus, args.motor_id, DISABLE)
            except OSError as error:
                print(
                    f"Could not disable motor {args.motor_id}: {error}",
                    file=sys.stderr,
                )

    limits = [closed.median_position_rad, opened.median_position_rad]
    # Reuse the exact diagnostic-script validation, including the <2*pi rule.
    GripperPositionCompensator(
        limits[0], limits[1], args.limits_tolerance
    )

    print(
        f"Calibration complete: interface={args.interface}, "
        f"motor_id={args.motor_id}"
    )
    print("Paste under the matching arm in arx5_ros2/config/arms.yaml:")
    print(f"  gripper_width: {args.gripper_width:.6f}")
    print(
        "  gripper_limits_override: "
        f"[{limits[0]:.6f}, {limits[1]:.6f}]"
    )
    print(f"  gripper_limits_tolerance: {args.limits_tolerance:.6f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
