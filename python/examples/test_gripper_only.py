import time

import os
import sys

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.append(ROOT_DIR)
os.chdir(ROOT_DIR)
import arx5_interface as arx5
import click
import numpy as np


@click.command()
@click.argument("model")  # ARX arm model: X5 or L5
@click.argument("interface")  # can bus name (can0 etc.)
@click.option("--cycles", default=10, help="Number of open/close cycles")
@click.option("--interval", default=1.0, help="Seconds to hold each gripper state")
@click.option("--gripper-open", default=0.08, help="Gripper open position (m)")
def main(model: str, interface: str, cycles: int, interval: float, gripper_open: float):

    robot_config = arx5.RobotConfigFactory.get_instance().get_config(model)
    controller_config = arx5.ControllerConfigFactory.get_instance().get_config(
        "joint_controller", robot_config.joint_dof
    )
    controller_config.background_send_recv = True

    arx5_joint_controller = arx5.Arx5JointController(
        robot_config, controller_config, interface
    )

    np.set_printoptions(precision=3, suppress=True)
    arx5_joint_controller.set_log_level(arx5.LogLevel.DEBUG)
    robot_config = arx5_joint_controller.get_robot_config()
    controller_config = arx5_joint_controller.get_controller_config()

    arx5_joint_controller.reset_to_home()

    # Keep arm joints at home (zeros); only toggle the gripper.
    hold_joint_pos = np.zeros(robot_config.joint_dof)
    dt = controller_config.controller_dt
    steps_per_state = max(1, int(round(interval / dt)))

    try:
        for c in range(cycles):
            for gripper_target in (gripper_open, 0.0):  # open, then close
                for _ in range(steps_per_state):
                    cmd = arx5.JointState(robot_config.joint_dof)
                    cmd.pos()[:] = hold_joint_pos
                    cmd.gripper_pos = gripper_target
                    arx5_joint_controller.set_joint_cmd(cmd)
                    time.sleep(dt)
                state = arx5_joint_controller.get_joint_state()
                print(
                    f"cycle {c + 1}/{cycles} target={gripper_target:.3f} "
                    f"actual={state.gripper_pos:.5f}"
                )
    finally:
        arx5_joint_controller.reset_to_home()


main()
