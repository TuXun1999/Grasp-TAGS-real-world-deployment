# Copyright (c) 2022-2025, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""
Just a program to test the functions before adopting them formally
"""

import argparse
import time


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    # Accept the SDK's positional hostname as well as the existing --hostname
    # spelling, without registering two arguments with the same destination.
    parser.add_argument("robot_hostname", nargs="?", help="Robot address; alternatively use --hostname.")
    parser.add_argument("--hostname", help="Robot address (default: 192.168.80.3).")
    parser.add_argument("-v", "--verbose", action="store_true", help="Print debug-level messages.")
    parser.add_argument(
        "--use-relic", action="store_true",
        help="Use ReLIC after grasping. On exit: release, stow, self-right, then power off.",
    )
    parser.add_argument(
        "--steps", type=int, default=100,
        help="Number of backward-command updates. ReLIC runs at 100 Hz (100 steps is about 1 s).",
    )
    return parser


def main(args_cli):
    if args_cli.steps <= 0:
        raise ValueError("--steps must be positive.")
    if args_cli.hostname and args_cli.robot_hostname and args_cli.hostname != args_cli.robot_hostname:
        raise ValueError("Specify the same robot address when using both hostname arguments.")
    args_cli.hostname = args_cli.hostname or args_cli.robot_hostname or "192.168.80.3"
    # # This flag authorizes joint commands, but streaming starts only when the
    # # ReLIC environment is created AFTER the grasp sequence below.
    # args_cli.enable_joint_commands = args_cli.use_relic

    from robot import SPOT, SpotRLEnvPLAY, SpotReLICEnvPLAY
    import numpy as np

    robot = SPOT(args_cli)
    lease = env = None
    power_requested = False
    try:
        lease = robot.lease_alive()
        power_requested = True
        robot.power_on_stand()
        robot.open_gripper()
        joint_positions = np.array(
            [170, -125, 112, 0, 70, 0]
        ) * np.pi/180
        # Keep the existing SDK/MPC approach and grasp sequence in both modes.
        robot.robot.logger.info("Moving to the location to detect the apriltag.")
        pose = robot.get_body_T_AprilTag(
            tag_id = 1, tag_size_m = 0.12, 
            joint_positions = joint_positions
        )
        print("Testing the body_T_AprilTag pose: ")
        print(pose)

        
        robot.close_gripper()  # Includes the existing 0.5-second closing wait.
        robot.robot.logger.info("Powering off... ")

        
    finally:
        robot.shutdown_smooth()


if __name__ == "__main__":
    main(build_parser().parse_args())
