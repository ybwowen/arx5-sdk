import time
import os
import sys
import select
import termios
import tty
from dataclasses import dataclass

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.append(ROOT_DIR)
os.chdir(ROOT_DIR)

import arx5_interface as arx5
import click
import numpy as np


GRIPPER_DT = 0.002  # 500Hz


def clip(x, lo, hi):
    return max(lo, min(hi, x))


def sign_with_deadband(x, deadband):
    if x > deadband:
        return 1.0
    if x < -deadband:
        return -1.0
    return 0.0


@dataclass
class GripperParams:
    # ----------------------------
    # Low-stiffness target control
    # ----------------------------
    # IMPORTANT:
    # If gripper_kp is too large, it will fight your hand.
    # Start small.
    gripper_kp: float = 0.01
    gripper_kd: float = 0.015

    # ----------------------------
    # Admittance control:
    # tau_ext -> target velocity
    # ----------------------------
    adm_gain: float = 0.12
    tau_deadzone: float = 0.015
    target_vel_limit: float = 0.040

    # ----------------------------
    # Friction feedforward
    # ----------------------------
    static_ff: float = 0.6
    coulomb_ff: float = 0.6
    viscous_ff: float = 0.000
    max_output: float = 0.20

    # ----------------------------
    # Dither for breaking stiction
    # ----------------------------
    dither_amp: float = 0.00
    dither_freq: float = 20.0

    # ----------------------------
    # Limits
    # ----------------------------
    gripper_close_limit: float = 0.016
    gripper_open_limit: float = 0.070
    soft_zone: float = 0.020

    # ----------------------------
    # Filtering and sign
    # ----------------------------
    tau_lpf_alpha: float = 0.12

    # If the gripper assists in the wrong direction, press "s" to flip this.
    sensor_to_cmd_sign: float = 1.0

    # Velocity threshold for deciding static vs moving friction.
    vel_eps: float = 0.002

    def __str__(self):
        return (
            f"kp={self.gripper_kp:.4f}  kd={self.gripper_kd:.4f}  "
            f"adm_gain={self.adm_gain:.3f}  tau_dz={self.tau_deadzone:.4f}  "
            f"static_ff={self.static_ff:.4f}  coulomb_ff={self.coulomb_ff:.4f}  "
            f"max_out={self.max_output:.4f}  dither={self.dither_amp:.4f}@{self.dither_freq:.1f}Hz  "
            f"sign={self.sensor_to_cmd_sign:+.0f}  "
            f"close={self.gripper_close_limit:.3f}  open={self.gripper_open_limit:.3f}  "
            f"soft={self.soft_zone:.3f}"
        )


class ActiveFrictionCompensator:
    """
    One-dimensional active zero-force controller for X5 gripper.

    Control structure:

        measured gripper torque
            -> subtract bias
            -> low-pass
            -> infer human intention
            -> admittance target position
            -> static/coulomb/viscous friction feedforward
            -> soft position limits
            -> torque command

    Positive command torque is assumed to open the gripper, following your old code:
        total > 0 is softened near open_limit
        total < 0 is softened near close_limit
    """

    def __init__(self, params: GripperParams, init_state):
        self.params = params

        self.x_target = clip(
            init_state.gripper_pos,
            params.gripper_close_limit,
            params.gripper_open_limit,
        )

        self.tau_bias = float(init_state.gripper_torque)
        self.tau_lpf = 0.0
        self.tau_cmd_last = 0.0
        self.t0 = time.time()

    def reset_bias(self, state):
        # Use current measured torque as new zero.
        # Subtract previous command because measured torque may include our feedforward.
        self.tau_bias = float(state.gripper_torque - self.tau_cmd_last)
        self.tau_lpf = 0.0

    def _soft_limit_torque(self, torque, pos):
        p = self.params

        close_lim = p.gripper_close_limit
        open_lim = p.gripper_open_limit
        sz = max(p.soft_zone, 1e-6)

        # Negative torque closes the gripper.
        if torque < 0 and pos < close_lim + sz:
            if pos <= close_lim:
                torque = 0.0
            else:
                scale = (pos - close_lim) / sz
                torque *= scale * scale

        # Positive torque opens the gripper.
        if torque > 0 and pos > open_lim - sz:
            if pos >= open_lim:
                torque = 0.0
            else:
                scale = (open_lim - pos) / sz
                torque *= scale * scale

        return torque

    def _soft_limit_target_velocity(self, v_target, pos):
        p = self.params

        close_lim = p.gripper_close_limit
        open_lim = p.gripper_open_limit
        sz = max(p.soft_zone, 1e-6)

        # Negative velocity closes.
        if v_target < 0 and pos < close_lim + sz:
            if pos <= close_lim:
                v_target = 0.0
            else:
                scale = (pos - close_lim) / sz
                v_target *= scale * scale

        # Positive velocity opens.
        if v_target > 0 and pos > open_lim - sz:
            if pos >= open_lim:
                v_target = 0.0
            else:
                scale = (open_lim - pos) / sz
                v_target *= scale * scale

        return v_target

    def update(self, state, dt):
        p = self.params

        x = float(state.gripper_pos)
        v = float(state.gripper_vel)
        tau_meas = float(state.gripper_torque)

        # Estimate external torque.
        #
        # tau_meas contains:
        #   human/external torque + bias + effect from our previous feedforward
        #
        # This is not perfect, but is practical enough for active assist.
        tau_ext_raw = tau_meas - self.tau_bias - self.tau_cmd_last
        self.tau_lpf = (1.0 - p.tau_lpf_alpha) * self.tau_lpf + p.tau_lpf_alpha * tau_ext_raw
        tau_ext = self.tau_lpf

        # Map sensor sign to command sign.
        # If direction is wrong, press "s".
        tau_intent = p.sensor_to_cmd_sign * tau_ext

        # ------------------------------------------------------------
        # 1. Admittance: external torque -> target gripper velocity
        # ------------------------------------------------------------
        if abs(tau_intent) > p.tau_deadzone:
            v_target = p.adm_gain * tau_intent
            v_target = clip(v_target, -p.target_vel_limit, p.target_vel_limit)
        else:
            v_target = 0.0

        v_target = self._soft_limit_target_velocity(v_target, x)

        self.x_target += v_target * dt
        self.x_target = clip(self.x_target, p.gripper_close_limit, p.gripper_open_limit)

        # When there is no clear human force, let target sync to current position.
        # This avoids low kp fighting the hand because of old target lag.
        if abs(tau_intent) <= p.tau_deadzone and abs(v) <= p.vel_eps:
            self.x_target = x

        # ------------------------------------------------------------
        # 2. Friction feedforward
        # ------------------------------------------------------------
        if abs(v) > p.vel_eps:
            # Moving: compensate dynamic/coulomb friction along motion direction.
            # Assumption: positive velocity means opening direction.
            move_dir = np.sign(v)
            tau_ff = p.coulomb_ff * move_dir + p.viscous_ff * v
        else:
            # Static/stiction: infer direction from external torque.
            intent_dir = sign_with_deadband(tau_intent, p.tau_deadzone)
            tau_ff = p.static_ff * intent_dir

        # ------------------------------------------------------------
        # 3. Optional dither to break stiction
        # ------------------------------------------------------------
        if p.dither_amp > 0.0 and abs(tau_intent) > 0.5 * p.tau_deadzone:
            t = time.time() - self.t0
            tau_ff += p.dither_amp * np.sin(2.0 * np.pi * p.dither_freq * t)

        # ------------------------------------------------------------
        # 4. Limit and soft-zone protection
        # ------------------------------------------------------------
        tau_ff = clip(tau_ff, -p.max_output, p.max_output)
        tau_ff = self._soft_limit_torque(tau_ff, x)

        self.tau_cmd_last = tau_ff

        return self.x_target, tau_ff, tau_ext, tau_intent


def get_key_nonblocking():
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.read(1)
    return None


# key: (param_name, step)
PARAM_KEYS = {
    "1": ("gripper_kp", 0.005),
    "2": ("gripper_kd", 0.005),
    "3": ("adm_gain", 0.020),
    "4": ("tau_deadzone", 0.005),
    "5": ("static_ff", 0.26),
    "6": ("coulomb_ff", 0.32),
    "7": ("max_output", 0.020),
    "8": ("dither_amp", 0.002),
    "9": ("dither_freq", 2.000),
    "0": ("soft_zone", 0.005),
}

SHIFT_INV = {
    "!": "1",
    "@": "2",
    "#": "3",
    "$": "4",
    "%": "5",
    "^": "6",
    "&": "7",
    "*": "8",
    "(": "9",
    ")": "0",
}


def handle_key(key, params: GripperParams):
    """
    Return:
        "param"      if normal parameter changed
        "sign"       if sign flipped
        "bias"       if re-bias requested
        "print"      if print requested
        "quit"       if quit requested
        None         otherwise
    """
    if key is None:
        return None

    if key in PARAM_KEYS:
        name, step = PARAM_KEYS[key]
        val = getattr(params, name)
        setattr(params, name, round(val + step, 5))
        return "param"

    if key in SHIFT_INV:
        idx = SHIFT_INV[key]
        if idx in PARAM_KEYS:
            name, step = PARAM_KEYS[idx]
            val = getattr(params, name)

            # dither_freq should not go below 1Hz.
            if name == "dither_freq":
                new_val = max(1.0, round(val - step, 5))
            else:
                new_val = max(0.0, round(val - step, 5))

            setattr(params, name, new_val)
            return "param"

    if key == "s":
        params.sensor_to_cmd_sign *= -1.0
        return "sign"

    if key == "b":
        return "bias"

    if key == "p":
        return "print"

    if key == "q":
        return "quit"

    return None


def make_gain(dof, params: GripperParams):
    gain = arx5.Gain(dof)

    # Arm passive / gravity compensation side.
    gain.kp()[:] = 0.0
    gain.kd()[:] = 0.1

    # Gripper low-stiffness assist.
    gain.gripper_kp = params.gripper_kp
    gain.gripper_kd = params.gripper_kd

    return gain


def apply_gain(ctrls, gain):
    for c in ctrls:
        if c is not None:
            c.set_gain(gain)


def calibrate_gripper_bias(ctrl, n=200, dt=GRIPPER_DT):
    """
    Keep hands off the gripper during this short calibration.
    """
    vals = []
    for _ in range(n):
        st = ctrl.get_joint_state()
        vals.append(float(st.gripper_torque))
        time.sleep(dt)
    return float(np.mean(vals))


@click.command()
@click.option("--interface1", default="can1", help="CAN interface for arm 1")
@click.option("--interface2", default=None, help="CAN interface for arm 2 (omit for single arm)")
def main(interface1: str, interface2: str):
    if interface2:
        assert interface1 != interface2, "Two arms must use different CAN interfaces"

    ctrl1 = arx5.Arx5JointController("X5", interface1)
    ctrl2 = arx5.Arx5JointController("X5", interface2) if interface2 else None

    ctrls = [ctrl1] + ([ctrl2] if ctrl2 else [])
    dof = ctrl1.get_robot_config().joint_dof

    ctrl1.reset_to_home()
    if ctrl2:
        ctrl2.reset_to_home()

    params = GripperParams()

    gain = make_gain(dof, params)
    apply_gain(ctrls, gain)

    print("\nCalibrating gripper torque bias. Keep hands off the grippers...")
    state1 = ctrl1.get_joint_state()
    comp1 = ActiveFrictionCompensator(params, state1)
    comp1.tau_bias = calibrate_gripper_bias(ctrl1)

    comp2 = None
    if ctrl2:
        state2 = ctrl2.get_joint_state()
        comp2 = ActiveFrictionCompensator(params, state2)
        comp2.tau_bias = calibrate_gripper_bias(ctrl2)

    ifaces = f"{interface1} and {interface2}" if interface2 else interface1
    print(f"\nGravity compensation active on {ifaces}.")
    print("Arms are passive. Grippers: active friction compensation @ 500Hz.")
    print()
    print("Keyboard tuning: press key to increase, Shift+key to decrease")
    print("  1/!  gripper_kp       (+/-0.005)")
    print("  2/@  gripper_kd       (+/-0.005)")
    print("  3/#  adm_gain         (+/-0.020)")
    print("  4/$  tau_deadzone     (+/-0.005)")
    print("  5/%  static_ff        (+/-0.005)")
    print("  6/^  coulomb_ff       (+/-0.005)")
    print("  7/&  max_output       (+/-0.020)")
    print("  8/*  dither_amp       (+/-0.002)")
    print("  9/(  dither_freq      (+/-2.000)")
    print("  0/)  soft_zone        (+/-0.005)")
    print()
    print("Special keys:")
    print("  s    flip sensor_to_cmd_sign if assist direction is wrong")
    print("  b    re-zero current gripper torque bias")
    print("  p    print params")
    print("  q    reset and exit")
    print("  Ctrl+C reset and exit")
    print()
    print(f"[params] {params}\n")

    old_settings = termios.tcgetattr(sys.stdin)

    try:
        tty.setcbreak(sys.stdin.fileno())

        loop_cnt = 0
        running = True

        while running:
            key = get_key_nonblocking()
            action = handle_key(key, params)

            if action == "param":
                gain = make_gain(dof, params)
                apply_gain(ctrls, gain)
                print(f"\n[params] {params}")

            elif action == "sign":
                print(f"\n[sign] sensor_to_cmd_sign = {params.sensor_to_cmd_sign:+.0f}")

            elif action == "bias":
                st1 = ctrl1.get_joint_state()
                comp1.reset_bias(st1)
                if ctrl2 and comp2:
                    st2 = ctrl2.get_joint_state()
                    comp2.reset_bias(st2)
                print("\n[bias] re-zeroed gripper torque bias")

            elif action == "print":
                print(f"\n[params] {params}")

            elif action == "quit":
                running = False
                break

            # ----------------------------
            # Arm 1
            # ----------------------------
            state1 = ctrl1.get_joint_state()
            x_target1, torque1, tau_ext1, tau_intent1 = comp1.update(state1, GRIPPER_DT)

            cmd1 = arx5.JointState(dof)
            cmd1.gripper_pos = x_target1
            cmd1.gripper_vel = 0.0
            cmd1.gripper_torque = torque1
            ctrl1.set_joint_cmd(cmd1)

            # ----------------------------
            # Arm 2
            # ----------------------------
            if ctrl2 and comp2:
                state2 = ctrl2.get_joint_state()
                x_target2, torque2, tau_ext2, tau_intent2 = comp2.update(state2, GRIPPER_DT)

                cmd2 = arx5.JointState(dof)
                cmd2.gripper_pos = x_target2
                cmd2.gripper_vel = 0.0
                cmd2.gripper_torque = torque2
                ctrl2.set_joint_cmd(cmd2)
            else:
                state2 = None
                x_target2 = torque2 = tau_ext2 = tau_intent2 = None

            if loop_cnt % 250 == 0:
                p1 = np.array2string(state1.pos(), precision=2, suppress_small=True)
                line = (
                    f"Arm1 {p1} "
                    f"grip:{state1.gripper_pos:+.3f} "
                    f"tgt:{x_target1:+.3f} "
                    f"cmd:{torque1:+.3f} "
                    f"ext:{tau_ext1:+.3f}"
                )

                if ctrl2 and state2 is not None:
                    p2 = np.array2string(state2.pos(), precision=2, suppress_small=True)
                    line += (
                        f" | Arm2 {p2} "
                        f"grip:{state2.gripper_pos:+.3f} "
                        f"tgt:{x_target2:+.3f} "
                        f"cmd:{torque2:+.3f} "
                        f"ext:{tau_ext2:+.3f}"
                    )

                print(line, end="\r")

            loop_cnt += 1
            time.sleep(GRIPPER_DT)

    except KeyboardInterrupt:
        pass

    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

        print("\n\nResetting arms to home...")
        ctrl1.reset_to_home()
        if ctrl2:
            ctrl2.reset_to_home()
        print("Done.")


if __name__ == "__main__":
    main()