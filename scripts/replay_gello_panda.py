#!/usr/bin/env python3
"""Replay a recorded GELLO/Panda LeRobot episode through the ROS2 topics.

The LeRobot ``gello_panda`` robot adapter is intentionally passive for
recording, so the stock ``lerobot_replay`` path would call a no-op
``send_action``. This script replays the recorded action stream by publishing
either the saved GELLO joint targets or the saved TCP pose target back to ROS2.
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import rclpy
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.utils.constants import ACTION
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Float64MultiArray


DEFAULT_JOINT_NAMES = [f"fr3_joint{idx}" for idx in range(1, 8)]
CURRENT_JOINT_NAME_CANDIDATES = (
    [f"fr3_joint{idx}" for idx in range(1, 8)],
    [f"panda_joint{idx}" for idx in range(1, 8)],
)
OBSERVATION_STATE = "observation.state"


def _str_to_bool(value: str | bool) -> bool:
    if isinstance(value, bool):
        return value
    lowered = value.lower()
    if lowered in {"1", "true", "yes", "on"}:
        return True
    if lowered in {"0", "false", "no", "off"}:
        return False
    raise argparse.ArgumentTypeError(f"invalid boolean value: {value}")


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset.repo_id", dest="repo_id", required=True)
    parser.add_argument("--dataset.root", dest="root", required=True)
    parser.add_argument("--dataset.episode", dest="episode", type=int, default=0)
    parser.add_argument("--dataset.fps", dest="fps", type=float, default=None)
    parser.add_argument("--robot.type", dest="robot_type", default="gello_panda")
    parser.add_argument("--robot.id", dest="robot_id", default="rwh_panda")
    parser.add_argument("--play_sounds", type=_str_to_bool, default=False)
    parser.add_argument("--replay-mode", choices=("joint", "quat"), default="joint")
    parser.add_argument("--replay-source", choices=("action", "state"), default="action")
    parser.add_argument("--gello-joint-states-topic", default="/gello/joint_states")
    parser.add_argument("--cartesian-pose-topic", default="/cartesian_impedance/pose_desired")
    parser.add_argument("--current-joint-states-topic", default="/joint_states")
    parser.add_argument("--gripper-target-topic", default="/gripper/gripper_client/target_gripper_width_percent")
    parser.add_argument("--max-gripper-width-m", type=float, default=0.08)
    parser.add_argument("--max-start-joint-delta", type=float, default=0.8)
    parser.add_argument("--current-joint-timeout-s", type=float, default=3.0)
    parser.add_argument("--start-delay-s", type=float, default=2.0)
    parser.add_argument("--hold-first-frame-s", type=float, default=0.0)
    parser.add_argument("--wait-start-reached", type=_str_to_bool, default=True)
    parser.add_argument("--start-reached-tol", type=float, default=0.08)
    parser.add_argument("--start-reached-timeout-s", type=float, default=45.0)
    parser.add_argument("--start-approach-velocity-rad-s", type=float, default=0.08)
    parser.add_argument("--dry-run", action="store_true")
    return parser.parse_args()


class GelloEpisodeReplayer(Node):
    def __init__(self, joint_topic: str, cartesian_topic: str, gripper_topic: str, current_joint_topic: str):
        super().__init__("lerobot_gello_panda_replay")
        self._joint_pub = self.create_publisher(JointState, joint_topic, 10)
        self._cartesian_pub = self.create_publisher(Float64MultiArray, cartesian_topic, 10)
        self._gripper_pub = self.create_publisher(Float32, gripper_topic, 10)
        self._latest_current_joints: list[float] | None = None
        self.create_subscription(JointState, current_joint_topic, self._current_joint_callback, 10)

    def _current_joint_callback(self, msg: JointState) -> None:
        self._latest_current_joints = _extract_arm_joints(msg)

    def publish_joint_action(self, joints: list[float], gripper_percent: float) -> None:
        joint_msg = JointState()
        joint_msg.header.stamp = self.get_clock().now().to_msg()
        joint_msg.name = DEFAULT_JOINT_NAMES
        joint_msg.position = joints

        self._joint_pub.publish(joint_msg)
        self.publish_gripper(gripper_percent)

    def publish_cartesian_action(self, xyz_quat_xyzw: list[float], gripper_percent: float) -> None:
        pose_msg = Float64MultiArray()
        pose_msg.data = _xyz_quat_xyzw_to_cartesian_msg_data(xyz_quat_xyzw)
        self._cartesian_pub.publish(pose_msg)
        self.publish_gripper(gripper_percent)

    def publish_gripper(self, gripper_percent: float) -> None:
        gripper_msg = Float32()
        gripper_msg.data = float(max(0.0, min(1.0, gripper_percent)))
        self._gripper_pub.publish(gripper_msg)


def _quat_xyzw_to_matrix(quat_xyzw: list[float]) -> list[float]:
    x, y, z, w = quat_xyzw
    norm = (x * x + y * y + z * z + w * w) ** 0.5
    if norm < 1e-9:
        raise ValueError("Quaternion norm is too small")
    x /= norm
    y /= norm
    z /= norm
    w /= norm
    return [
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y - z * w),
        2.0 * (x * z + y * w),
        2.0 * (x * y + z * w),
        1.0 - 2.0 * (x * x + z * z),
        2.0 * (y * z - x * w),
        2.0 * (x * z - y * w),
        2.0 * (y * z + x * w),
        1.0 - 2.0 * (x * x + y * y),
    ]


def _xyz_quat_xyzw_to_cartesian_msg_data(xyz_quat_xyzw: list[float]) -> list[float]:
    if len(xyz_quat_xyzw) != 7:
        raise ValueError(f"Expected xyz+quat action slice with 7 values, got {len(xyz_quat_xyzw)}")
    return xyz_quat_xyzw[:3] + _quat_xyzw_to_matrix(xyz_quat_xyzw[3:])


def _extract_arm_joints(msg: JointState) -> list[float] | None:
    if len(msg.position) < 7:
        return None

    name_to_position = dict(zip(msg.name, msg.position, strict=False))
    for joint_names in CURRENT_JOINT_NAME_CANDIDATES:
        if all(name in name_to_position for name in joint_names):
            return [float(name_to_position[name]) for name in joint_names]

    return [float(value) for value in msg.position[:7]]


def _wait_for_current_joints(
    node: GelloEpisodeReplayer, timeout_s: float
) -> list[float] | None:
    deadline = time.perf_counter() + timeout_s if timeout_s > 0 else None
    while deadline is None or time.perf_counter() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node._latest_current_joints is not None:
            return node._latest_current_joints
    return None


def _check_start_joint_delta(
    node: GelloEpisodeReplayer,
    target_joints: list[float],
    max_start_joint_delta: float,
    timeout_s: float,
) -> None:
    if max_start_joint_delta <= 0:
        return

    current_joints = _wait_for_current_joints(node, timeout_s)
    if current_joints is None:
        raise SystemExit(
            "Could not read current robot joints before replay; refusing to publish. "
            "Set --max-start-joint-delta=0 to skip this guard."
        )

    deltas = [target - current for target, current in zip(target_joints, current_joints, strict=True)]
    max_abs_delta = max(abs(delta) for delta in deltas)
    print(f"Current joints: {[round(value, 4) for value in current_joints]}")
    print(f"Replay start:   {[round(value, 4) for value in target_joints]}")
    print(f"Start deltas:   {[round(value, 4) for value in deltas]} max_abs={max_abs_delta:.4f} rad")
    if max_abs_delta > max_start_joint_delta:
        raise SystemExit(
            f"Start joint delta {max_abs_delta:.4f} rad exceeds guard {max_start_joint_delta:.4f} rad. "
            "Move the robot near the first replay frame, choose another episode/source, or raise "
            "--max-start-joint-delta only if this move is intentional."
        )


def _publish_values(node: GelloEpisodeReplayer, values: list[float], replay_mode: str, max_gripper_width_m: float) -> None:
    gripper_percent = values[7] / max(max_gripper_width_m, 1e-6)
    if replay_mode == "joint":
        node.publish_joint_action(values[:7], gripper_percent)
    else:
        node.publish_cartesian_action(values[8:15], gripper_percent)


def _joint_deltas(target_joints: list[float], current_joints: list[float]) -> list[float]:
    return [target - current for target, current in zip(target_joints, current_joints, strict=True)]


def _wait_until_start_reached(
    node: GelloEpisodeReplayer,
    first_values: list[float],
    replay_mode: str,
    max_gripper_width_m: float,
    period_s: float,
    tol: float,
    timeout_s: float,
    max_velocity_rad_s: float,
) -> None:
    if replay_mode != "joint":
        return

    print(
        f"Moving to first replay frame with max velocity {max_velocity_rad_s:.3f} rad/s; "
        f"waiting until max joint error <= {tol:.3f} rad..."
    )
    deadline = time.perf_counter() + timeout_s
    last_print_t = 0.0
    target_joints = first_values[:7]
    current_joints = _wait_for_current_joints(node, 1.0)
    if current_joints is None:
        raise SystemExit("Could not read current joints before first-frame approach")
    command_joints = list(current_joints)
    last_step_t = time.perf_counter()

    while time.perf_counter() < deadline:
        start_t = time.perf_counter()
        dt = max(0.0, start_t - last_step_t)
        last_step_t = start_t
        if max_velocity_rad_s > 0.0:
            max_step = max_velocity_rad_s * dt
            for idx, target in enumerate(target_joints):
                delta = target - command_joints[idx]
                if abs(delta) <= max_step:
                    command_joints[idx] = target
                else:
                    command_joints[idx] += max_step if delta > 0.0 else -max_step
        else:
            command_joints = list(target_joints)

        command_values = list(first_values)
        command_values[:7] = command_joints
        _publish_values(node, command_values, replay_mode, max_gripper_width_m)
        rclpy.spin_once(node, timeout_sec=0.0)

        current_joints = node._latest_current_joints
        if current_joints is not None:
            deltas = _joint_deltas(target_joints, current_joints)
            max_abs_delta = max(abs(delta) for delta in deltas)
            command_deltas = _joint_deltas(target_joints, command_joints)
            max_command_delta = max(abs(delta) for delta in command_deltas)
            now = time.perf_counter()
            if now - last_print_t >= 1.0:
                print(
                    f"Waiting for first frame: max_error={max_abs_delta:.4f} rad "
                    f"max_cmd_remaining={max_command_delta:.4f} rad "
                    f"deltas={[round(delta, 4) for delta in deltas]}"
                )
                last_print_t = now
            if max_abs_delta <= tol:
                print(f"First replay frame reached: max_error={max_abs_delta:.4f} rad. Starting episode replay.")
                return

        elapsed = time.perf_counter() - start_t
        time.sleep(max(0.0, period_s - elapsed))

    raise SystemExit(f"Timed out waiting for first replay frame after {timeout_s:.1f}s")


def _source_column(replay_source: str) -> str:
    if replay_source == "action":
        return ACTION
    if replay_source == "state":
        return OBSERVATION_STATE
    raise ValueError(f"Unknown replay source: {replay_source}")


def _load_values(
    repo_id: str, root: str | Path, episode: int, replay_source: str
) -> tuple[LeRobotDataset, list[list[float]]]:
    dataset = LeRobotDataset(repo_id, root=root, episodes=[episode], download_videos=False)
    episode_frames = dataset.hf_dataset.filter(lambda row: row["episode_index"] == episode)
    if len(episode_frames) == 0:
        raise SystemExit(f"No frames found for episode {episode}")

    source_column = _source_column(replay_source)
    values_by_frame: list[list[float]] = []
    for row in episode_frames.select_columns(source_column):
        values = row[source_column]
        if len(values) < 8:
            raise SystemExit(f"Expected {source_column} with at least 8 values, got {len(values)}")
        values_by_frame.append([float(value) for value in values])
    return dataset, values_by_frame


def _validate_values(values_by_frame: list[list[float]], replay_mode: str, replay_source: str) -> None:
    required_len = 15 if replay_mode == "quat" else 8
    for idx, values in enumerate(values_by_frame):
        if len(values) < required_len:
            raise SystemExit(
                f"Replay mode {replay_mode!r} with source {replay_source!r} needs length >= {required_len}; "
                f"frame {idx} has {len(values)}"
            )


def main() -> None:
    args = _parse_args()
    dataset, values_by_frame = _load_values(args.repo_id, args.root, args.episode, args.replay_source)
    _validate_values(values_by_frame, args.replay_mode, args.replay_source)
    fps = float(args.fps or dataset.fps)
    period_s = 1.0 / fps

    print(f"Loaded episode {args.episode}: {len(values_by_frame)} frames at {fps:.1f} Hz")
    if args.replay_mode == "joint":
        print(
            f"Replay mode joint/{args.replay_source}: {args.replay_source}[0:7] -> "
            f"{args.gello_joint_states_topic}, {args.replay_source}[7] -> gripper target."
        )
        print("Make sure the live GELLO publisher is stopped, otherwise both publishers will fight.")
    else:
        print(
            f"Replay mode quat/{args.replay_source}: {args.replay_source}[8:15] xyz+quat -> "
            f"{args.cartesian_pose_topic}, {args.replay_source}[7] -> gripper target."
        )
        print("This requires an active cartesian impedance controller; the joint dashboard will ignore it.")

    if args.dry_run:
        first = values_by_frame[0]
        if args.replay_mode == "joint":
            print(f"Dry run first {args.replay_source} joints={first[:7]} gripper_width_m={first[7]:.4f}")
        else:
            print(
                f"Dry run first {args.replay_source} xyz_quat={first[8:15]} "
                f"cartesian_msg={_xyz_quat_xyzw_to_cartesian_msg_data(first[8:15])} "
                f"gripper_width_m={first[7]:.4f}"
            )
        return

    if args.start_delay_s > 0:
        print(f"Starting replay in {args.start_delay_s:.1f}s...")
        time.sleep(args.start_delay_s)

    rclpy.init()
    node = GelloEpisodeReplayer(
        args.gello_joint_states_topic,
        args.cartesian_pose_topic,
        args.gripper_target_topic,
        args.current_joint_states_topic,
    )
    try:
        first_values = values_by_frame[0]
        if args.replay_mode == "joint":
            _check_start_joint_delta(
                node,
                first_values[:7],
                args.max_start_joint_delta,
                args.current_joint_timeout_s,
            )

        if args.wait_start_reached:
            _wait_until_start_reached(
                node,
                first_values,
                args.replay_mode,
                args.max_gripper_width_m,
                period_s,
                args.start_reached_tol,
                args.start_reached_timeout_s,
                args.start_approach_velocity_rad_s,
            )
        elif args.hold_first_frame_s > 0:
            print(f"Holding first replay frame for {args.hold_first_frame_s:.1f}s...")
            hold_end = time.perf_counter() + args.hold_first_frame_s
            while time.perf_counter() < hold_end:
                _publish_values(node, first_values, args.replay_mode, args.max_gripper_width_m)
                rclpy.spin_once(node, timeout_sec=0.0)
                time.sleep(period_s)

        for frame_idx, values in enumerate(values_by_frame):
            start_t = time.perf_counter()
            _publish_values(node, values, args.replay_mode, args.max_gripper_width_m)
            rclpy.spin_once(node, timeout_sec=0.0)

            if frame_idx == 0:
                print("Publishing replay actions...")
            elapsed = time.perf_counter() - start_t
            time.sleep(max(0.0, period_s - elapsed))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print("Replay complete.")


if __name__ == "__main__":
    main()
