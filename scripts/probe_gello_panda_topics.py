#!/usr/bin/env python3
"""Print a few passive GELLO/Panda samples before running dataset recording."""

from __future__ import annotations

import argparse
import time

from lerobot_robot_gello_panda import GelloPanda, GelloPandaConfig
from lerobot_teleoperator_gello_ros2 import GelloRos2, GelloRos2Config


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--samples", type=int, default=10)
    parser.add_argument("--period-s", type=float, default=0.1)
    parser.add_argument("--robot-id", default="rwh_panda")
    parser.add_argument("--teleop-id", default="gello")
    parser.add_argument("--joint-max-age-s", type=float, default=0.05)
    parser.add_argument("--gripper-max-age-s", type=float, default=0.10)
    parser.add_argument("--max-gripper-width-m", type=float, default=0.08)
    parser.add_argument(
        "--robot-joint-names",
        nargs=7,
        default=None,
        help="Exactly seven robot JointState names. Defaults to fr3_joint1..fr3_joint7.",
    )
    parser.add_argument(
        "--gello-joint-names",
        nargs=7,
        default=None,
        help="Exactly seven GELLO JointState names. Defaults to fr3_joint1..fr3_joint7.",
    )
    parser.add_argument(
        "--gripper-joint-names",
        nargs="+",
        default=None,
        help="Measured gripper JointState names. Defaults to panda_finger_joint1 panda_finger_joint2.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    robot_cfg = GelloPandaConfig(
        id=args.robot_id,
        joint_max_age_s=args.joint_max_age_s,
        gripper_max_age_s=args.gripper_max_age_s,
    )
    teleop_cfg = GelloRos2Config(
        id=args.teleop_id,
        joint_max_age_s=args.joint_max_age_s,
        gripper_max_age_s=args.gripper_max_age_s,
        max_gripper_width_m=args.max_gripper_width_m,
    )

    if args.robot_joint_names:
        robot_cfg.joint_names = args.robot_joint_names
    if args.gello_joint_names:
        teleop_cfg.joint_names = args.gello_joint_names
    if args.gripper_joint_names:
        robot_cfg.gripper_joint_names = args.gripper_joint_names

    robot = GelloPanda(robot_cfg)
    teleop = GelloRos2(teleop_cfg)

    try:
        robot.connect()
        teleop.connect()
        for idx in range(args.samples):
            obs = robot.get_observation()
            action = teleop.get_action()
            print(f"[{idx:03d}] observation={obs}")
            print(f"[{idx:03d}] action={action}")
            time.sleep(args.period_s)
    finally:
        if robot.is_connected:
            robot.disconnect()
        if teleop.is_connected:
            teleop.disconnect()


if __name__ == "__main__":
    main()

