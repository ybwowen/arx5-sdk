#!/usr/bin/env python3
"""Gripper admittance control for ARX X5 teach mode.

Implements a second-order admittance controller that provides electric
assist for the gripper during teach mode, making it effortless to open
and close by hand.

Control law (continuous):
    M * x_ddot_des + D_adaptive * x_dot_des = k_assist * deadzone(tau_ext)

Discretised with symplectic (semi-implicit) Euler integration.

Usage:
    python gripper_admittance_assist.py X5 can0
    python gripper_admittance_assist.py X5 can0 --params admittance_params.yaml
"""

from __future__ import annotations

import csv
import os
import sys
import time
from dataclasses import dataclass, field
from typing import Optional

import click
import numpy as np
import yaml

# ---------------------------------------------------------------------------
# SDK import – resolve path relative to the repo root
# ---------------------------------------------------------------------------
ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.append(ROOT_DIR)
os.chdir(ROOT_DIR)

import arx5_interface as arx5


# ===========================================================================
# Parameter dataclass – every tunable is here
# ===========================================================================
@dataclass
class AdmittanceParams:
    """All tunable parameters for the gripper admittance controller.

    Load from YAML via :meth:`from_yaml` or construct directly.
    """

    # ---- admittance model ------------------------------------------------
    virtual_mass: float = 0.01
    """Virtual mass M (kg).  Larger → heavier feel, more smoothing.
    Smaller → lighter feel, more responsive but noisier."""

    base_damping: float = 1.0
    """Base virtual damping D_base (Nm·s/m).  Larger → slower steady-state
    speed for a given force.  Smaller → more sensitive."""

    min_damping: float = 0.2
    """Minimum virtual damping D_min (Nm·s/m).  Floor value when adaptive
    damping reduces D for large forces."""

    damping_decay_alpha: float = 8.0
    """Exponential decay coefficient α (Nm⁻¹) for adaptive damping.
    D_adaptive = D_base * exp(-α * |τ_ext|) + D_min"""

    assist_ratio: float = 8.0
    """Assist multiplier k_assist.  Equivalent to reducing effective damping
    by this factor.  1.0 = no assist, 2.0 = moderate, 3.0 = strong."""

    # ---- dead zone & friction --------------------------------------------
    torque_dead_zone: float = 0.08
    """Dead zone τ_dead (Nm).  Torques below this are ignored to suppress
    sensor noise, zero-drift, and spring bias.  Must be larger than the
    resting torque when gripper is untouched."""

    coulomb_friction: float = 0.08
    """Coulomb friction compensation μ (Nm).  Subtracted from measured
    torque to estimate the true external torque."""

    # ---- contact handling ------------------------------------------------
    contact_torque_threshold: float = 0.5
    """Torque threshold τ_contact (Nm) above which the gripper is
    considered to be in contact with an object."""

    contact_damping_multiplier: float = 5.0
    """Damping multiplier β_contact when contact is detected.  Prevents
    the gripper from crushing objects or chattering."""

    # ---- velocity / position limits --------------------------------------
    max_gripper_vel: float = 5.0
    """Maximum gripper velocity v_max (m/s).  Must not exceed the hardware
    limit defined in RobotConfig."""

    # ---- inner PD loop gains (applied to gripper only) -------------------
    gripper_kp: float = 5.0
    """Gripper position-loop proportional gain."""

    gripper_kd: float = 0.3
    """Gripper position-loop derivative gain."""

    # ---- arm joint gains in teach mode -----------------------------------
    arm_kp_scale: float = 0.0
    """Scale factor applied to default arm kp in teach mode.
    0.0 = fully compliant (damping only)."""

    arm_kd_scale: float = 0.1
    """Scale factor applied to default arm kd in teach mode.
    0.1 = light damping, easy to push around."""

    # ---- low-pass filter on torque ---------------------------------------
    torque_filter_alpha: float = 0.15
    """Exponential moving average coefficient for fast (signal) filter.
    1.0 = no filtering, 0.0 = fully filtered (frozen)."""

    baseline_alpha: float = 0.005
    """Exponential moving average coefficient for slow baseline tracker.
    Smaller = slower adaptation to DC offset changes.  At 500 Hz,
    0.005 gives a ~0.4 s time constant."""

    # ---- logging ---------------------------------------------------------
    print_interval: int = 3
    """Print state every N control cycles."""

    # ---- control loop ----------------------------------------------------
    loop_dt: float = 0.002
    """Control loop period (s).  Should match controller_dt (2 ms = 500 Hz)."""

    # ------------------------------------------------------------------
    @classmethod
    def from_yaml(cls, path: str) -> "AdmittanceParams":
        """Load parameters from a YAML file.

        Missing keys fall back to defaults.  Extra keys are ignored.
        """
        with open(path, "r") as fh:
            data = yaml.safe_load(fh) or {}
        # Only pass keys that the dataclass accepts
        valid_keys = {f.name for f in cls.__dataclass_fields__.values()}
        filtered = {k: v for k, v in data.items() if k in valid_keys}
        return cls(**filtered)

    def to_yaml(self, path: str) -> None:
        """Save current parameters to a YAML file."""
        data = {f.name: getattr(self, f.name) for f in self.__dataclass_fields__.values()}
        with open(path, "w") as fh:
            yaml.dump(data, fh, default_flow_style=False, sort_keys=True)

    def summary(self) -> str:
        """Return a human-readable parameter summary."""
        lines = [
            "Admittance Parameters:",
            f"  virtual_mass          = {self.virtual_mass:.4f} kg",
            f"  base_damping          = {self.base_damping:.4f} Nm·s/m",
            f"  min_damping           = {self.min_damping:.4f} Nm·s/m",
            f"  damping_decay_alpha   = {self.damping_decay_alpha:.2f} Nm⁻¹",
            f"  assist_ratio          = {self.assist_ratio:.2f}",
            f"  torque_dead_zone      = {self.torque_dead_zone:.4f} Nm",
            f"  coulomb_friction      = {self.coulomb_friction:.4f} Nm",
            f"  contact_torque_thresh = {self.contact_torque_threshold:.2f} Nm",
            f"  contact_damping_mult  = {self.contact_damping_multiplier:.2f}",
            f"  max_gripper_vel       = {self.max_gripper_vel:.3f} m/s",
            f"  gripper_kp            = {self.gripper_kp:.2f}",
            f"  gripper_kd            = {self.gripper_kd:.2f}",
            f"  arm_kp_scale          = {self.arm_kp_scale:.2f}",
            f"  arm_kd_scale          = {self.arm_kd_scale:.2f}",
            f"  torque_filter_alpha   = {self.torque_filter_alpha:.3f}",
            f"  loop_dt               = {self.loop_dt:.4f} s",
        ]
        return "\n".join(lines)


# ===========================================================================
# Admittance controller
# ===========================================================================
class GripperAdmittanceController:
    """Second-order admittance controller for the ARX gripper.

    Reads gripper torque from the SDK, estimates external torque, runs the
    admittance model, and sends a position command to the inner PD loop.
    """

    def __init__(self, params: AdmittanceParams, gripper_width: float):
        self.p = params
        self.gripper_width = gripper_width

        # Admittance state
        self.x_des: float = gripper_width  # start fully open
        self.v_des: float = 0.0

        # Filtered torque
        self.tau_filtered: float = 0.0

        # Slow baseline for high-pass filtering
        self.tau_baseline: float = 0.0

        # PD inner loop torque estimate (for subtracting from measured torque)
        self.tau_pd_estimate: float = 0.0

        # Cycle counter for logging
        self._cycle: int = 0

    # ------------------------------------------------------------------
    # Core admittance step
    # ------------------------------------------------------------------
    def update(
        self,
        tau_measured: float,
        gripper_pos: float,
        gripper_vel: float,
        dt: Optional[float] = None,
    ) -> float:
        """Run one admittance control cycle.

        Args:
            tau_measured: Raw gripper torque from SDK (Nm).
                         This is motor current × torque_constant, which includes
                         BOTH the motor's own PD output AND any external torque.
            gripper_pos:  Current gripper position (m).
            gripper_vel:  Current gripper velocity (m/s).
            dt:           Time step (s).  Uses params.loop_dt if None.

        Returns:
            Desired gripper position x_des (m) to send to the PD inner loop.
        """
        p = self.p
        dt = dt or p.loop_dt

        # ---- 1. Estimate PD inner-loop output torque ----
        # The SDK's PD position loop outputs: τ_PD = kp*(x_des - x) + kd*(v_des - v)
        # This torque is included in tau_measured but is NOT an external force.
        # We must subtract it to isolate the true external torque.
        pos_error = self.x_des - gripper_pos
        self.tau_pd_estimate = p.gripper_kp * pos_error + p.gripper_kd * (0.0 - gripper_vel)

        # ---- 2. External torque estimation ----
        # τ_ext = τ_measured - τ_PD_estimate - μ·sign(v_actual)
        friction_comp = p.coulomb_friction * np.tanh(gripper_vel / 0.01)
        # Negate so that closing force (sensor-positive) maps to negative
        # tau_ext, matching the position convention (closing = decreasing x).
        tau_ext_raw = -(tau_measured - self.tau_pd_estimate - friction_comp)

        # ---- 3. High-pass filter: remove DC baseline, keep transients ----
        # Only update baseline when the system is quiet (no significant
        # velocity or force), so sustained external force doesn't get
        # absorbed into the baseline.
        if abs(gripper_vel) < 0.005 and abs(self.v_des) < 0.005:
            self.tau_baseline += p.baseline_alpha * (tau_ext_raw - self.tau_baseline)
        tau_hp = tau_ext_raw - self.tau_baseline

        # ---- 3b. Low-pass on the high-passed signal to smooth noise ----
        self.tau_filtered += p.torque_filter_alpha * (tau_hp - self.tau_filtered)
        tau_ext = self.tau_filtered

        # ---- 4. Dead zone ----
        tau_ext = self._deadzone(tau_ext, p.torque_dead_zone)

        # ---- 5. Adaptive damping ----
        D_adaptive = p.base_damping * np.exp(-p.damping_decay_alpha * abs(tau_ext)) + p.min_damping

        # ---- 6. Contact detection & damping boost ----
        # Contact: large torque in closing direction while gripper is closing
        if abs(tau_ext) > p.contact_torque_threshold and gripper_vel < -1e-3:
            D_adaptive *= p.contact_damping_multiplier

        # ---- 7. Direction check ----
        # If torque direction opposes motion → likely object reaction, reduce assist
        if abs(gripper_vel) > 1e-3 and np.sign(tau_ext) != np.sign(gripper_vel):
            # Object reaction force: reduce assist to avoid crushing
            tau_ext *= 0.2  # strong attenuation

        # ---- 8. Admittance model (symplectic Euler) ----
        # M * a + D * v = k_assist * tau_ext
        a_des = (p.assist_ratio * tau_ext - D_adaptive * self.v_des) / p.virtual_mass

        # Update velocity first (symplectic)
        self.v_des += a_des * dt

        # Velocity clamp
        self.v_des = np.clip(self.v_des, -p.max_gripper_vel, p.max_gripper_vel)

        # Update position with new velocity
        self.x_des += self.v_des * dt

        # ---- 9. Position limits & boundary velocity handling ----
        if self.x_des <= 0.0:
            self.x_des = 0.0
            self.v_des = max(self.v_des, 0.0)  # only allow opening
        elif self.x_des >= self.gripper_width:
            self.x_des = self.gripper_width
            self.v_des = min(self.v_des, 0.0)  # only allow closing

        self._cycle += 1
        return self.x_des

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    @staticmethod
    def _deadzone(value: float, threshold: float) -> float:
        if value > threshold:
            return value - threshold
        elif value < -threshold:
            return value + threshold
        else:
            return 0.0

    def reset(self, gripper_pos: float) -> None:
        """Reset the admittance state to match a given gripper position."""
        self.x_des = gripper_pos
        self.v_des = 0.0
        self.tau_filtered = 0.0
        self.tau_baseline = 0.0
        self.tau_pd_estimate = 0.0

    def get_debug_dict(self) -> dict:
        """Return internal state for logging / debugging."""
        return {
            "x_des": self.x_des,
            "v_des": self.v_des,
            "tau_filtered": self.tau_filtered,
            "tau_pd_est": self.tau_pd_estimate,
            "cycle": self._cycle,
        }


# ===========================================================================
# Main entry point
# ===========================================================================
@click.command()
@click.argument("model", type=str)
@click.argument("interface", type=str)
@click.option(
    "--params", "-p", "params_path",
    default=None,
    help="Path to admittance_params.yaml.  Uses built-in defaults if omitted.",
)
@click.option(
    "--save-params", "save_path",
    default=None,
    help="Save the effective parameters (defaults + YAML overrides) to this YAML path and exit.",
)
@click.option(
    "--gripper-width", "gripper_width_override",
    default=0.08, type=float,
    help="Override gripper fully-open width (m).  SDK default is 0.088.  "
         "Set this if the physical limit is shorter to avoid stall at startup.",
)
def main(model: str, interface: str, params_path: Optional[str], save_path: Optional[str],
         gripper_width_override: Optional[float]) -> None:
    """Run gripper admittance assist for ARX arm MODEL on CAN INTERFACE.

    Example:
        python gripper_admittance_assist.py X5 can0
        python gripper_admittance_assist.py X5 can0 --params admittance_params.yaml
    """

    # ---- Load parameters --------------------------------------------------
    if params_path:
        params = AdmittanceParams.from_yaml(params_path)
        print(f"Loaded parameters from {params_path}")
    else:
        params = AdmittanceParams()
        print("Using built-in default parameters")

    # Optionally save effective params and exit
    if save_path:
        params.to_yaml(save_path)
        print(f"Parameters saved to {save_path}")
        return

    print(params.summary())

    # ---- Initialise SDK controller ----------------------------------------
    robot_config = arx5.RobotConfigFactory.get_instance().get_config(model)
    controller_config = arx5.ControllerConfigFactory.get_instance().get_config(
        "joint_controller", robot_config.joint_dof
    )
    controller_config.background_send_recv = True
    controller_config.gravity_compensation = True

    controller = arx5.Arx5JointController(robot_config, controller_config, interface)
    dof = robot_config.joint_dof
    gripper_width = robot_config.gripper_width

    # Override gripper width if specified (avoids stall when physical limit < SDK default)
    if gripper_width_override is not None:
        gripper_width = gripper_width_override
        print(f"Gripper width overridden: {gripper_width:.4f} m")
    else:
        print(f"Gripper width (SDK default): {gripper_width:.4f} m")

    # ---- Move to home first -----------------------------------------------
    controller.reset_to_home()
    print("Reset to home complete.")

    # ---- Enter teach mode: damping on arm, admittance on gripper ----------
    controller.set_to_damping()

    # Arm: zero kp, scaled kd (compliant)
    gain = controller.get_gain()
    default_kd = gain.kd().copy()
    gain.kp()[:] = gain.kp() * params.arm_kp_scale
    gain.kd()[:] = default_kd * params.arm_kd_scale

    # Gripper: PD position loop (inner loop for admittance output)
    gain.gripper_kp = params.gripper_kp
    gain.gripper_kd = params.gripper_kd

    controller.set_gain(gain)
    print("Teach mode active: arm compliant, gripper admittance assist ON")

    # ---- Initialise admittance controller ---------------------------------
    # x_des starts at fully-open so the PD loop holds gripper open initially
    admittance = GripperAdmittanceController(params, gripper_width)
    admittance.reset(gripper_width)

    # ---- Main loop --------------------------------------------------------
    dt = params.loop_dt
    print(f"\nControl loop running at {1.0/dt:.0f} Hz.  Press Ctrl-C to exit.\n")

    try:
        while True:
            loop_start = time.monotonic()

            # Read state
            joint_state = controller.get_joint_state()
            gripper_pos = joint_state.gripper_pos
            gripper_vel = joint_state.gripper_vel
            gripper_torque = joint_state.gripper_torque

            # Admittance step
            x_des = admittance.update(
                tau_measured=gripper_torque,
                gripper_pos=gripper_pos,
                gripper_vel=gripper_vel,
                dt=dt,
            )

            # Send position command
            cmd = arx5.JointState(dof)
            cmd.gripper_pos = float(x_des)
            controller.set_joint_cmd(cmd)

            # Periodic print
            if admittance._cycle % params.print_interval == 0:
                dbg = admittance.get_debug_dict()
                print(
                    f"[{admittance._cycle:6d}] "
                    f"pos={gripper_pos:+.4f}  vel={gripper_vel:+.4f}  "
                    f"tau={gripper_torque:+.4f}  |  "
                    f"tau_pd={dbg['tau_pd_est']:+.4f}  tau_filt={dbg['tau_filtered']:+.4f}  |  "
                    f"x_des={dbg['x_des']:+.4f}  v_des={dbg['v_des']:+.4f}"
                )

            # Sleep to maintain loop rate
            elapsed = time.monotonic() - loop_start
            sleep_time = dt - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    except KeyboardInterrupt:
        print("\n\nExiting teach mode.  Resetting to home...")
        controller.reset_to_home()
        print("Reset complete.  Goodbye.")


if __name__ == "__main__":
    main()
