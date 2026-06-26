from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Any

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32


@dataclass(frozen=True)
class TimedMessage:
    msg: Any
    received_monotonic_s: float


class RosTopicCache:
    """Threaded ROS2 subscriber cache for passive recording.

    The class only creates subscriptions. It must not publish, call services, or
    send actions; the realtime dashboard owns robot control.
    """

    def __init__(
        self,
        node_name: str,
        joint_state_topics: tuple[str, ...] = (),
        float_topics: tuple[str, ...] = (),
        franka_state_topics: tuple[str, ...] = (),
    ) -> None:
        if not rclpy.ok():
            rclpy.init(args=None)

        self._lock = threading.Lock()
        self._latest: dict[str, TimedMessage] = {}
        self._node = Node(node_name)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._subscriptions = []

        for topic in joint_state_topics:
            self._subscriptions.append(
                self._node.create_subscription(
                    JointState,
                    topic,
                    lambda msg, topic=topic: self._store(topic, msg),
                    10,
                )
            )

        for topic in float_topics:
            self._subscriptions.append(
                self._node.create_subscription(
                    Float32,
                    topic,
                    lambda msg, topic=topic: self._store(topic, msg),
                    10,
                )
            )

        if franka_state_topics:
            try:
                from franka_msgs.msg import FrankaState
            except ImportError as exc:
                raise ImportError(
                    "franka_msgs is required for FrankaState topics. Source "
                    "/workspace/panda_ros2_ws/install/setup.bash before recording."
                ) from exc

        for topic in franka_state_topics:
            self._subscriptions.append(
                self._node.create_subscription(
                    FrankaState,
                    topic,
                    lambda msg, topic=topic: self._store(topic, msg),
                    10,
                )
            )

        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def _store(self, topic: str, msg: Any) -> None:
        with self._lock:
            self._latest[topic] = TimedMessage(msg=msg, received_monotonic_s=time.monotonic())

    def _message_age_s(self, timed: TimedMessage) -> float:
        stamp = getattr(getattr(timed.msg, "header", None), "stamp", None)
        stamp_sec = getattr(stamp, "sec", 0) if stamp is not None else 0
        stamp_nanosec = getattr(stamp, "nanosec", 0) if stamp is not None else 0

        if stamp_sec or stamp_nanosec:
            now_ns = self._node.get_clock().now().nanoseconds
            stamp_ns = int(stamp_sec) * 1_000_000_000 + int(stamp_nanosec)
            age_s = (now_ns - stamp_ns) / 1_000_000_000
            if 0.0 <= age_s < 3600.0:
                return age_s

        return time.monotonic() - timed.received_monotonic_s

    def get_latest(self, topic: str, timeout_s: float, max_age_s: float) -> Any:
        deadline = time.monotonic() + timeout_s
        last_seen: TimedMessage | None = None

        while time.monotonic() < deadline:
            with self._lock:
                last_seen = self._latest.get(topic)

            if last_seen is not None:
                age_s = self._message_age_s(last_seen)
                if age_s <= max_age_s:
                    return last_seen.msg

            time.sleep(0.005)

        if last_seen is None:
            raise TimeoutError(f"No message received on topic '{topic}' within {timeout_s:.3f}s")

        age_s = self._message_age_s(last_seen)
        raise TimeoutError(
            f"Latest message on topic '{topic}' is stale: age={age_s:.3f}s, max_age={max_age_s:.3f}s"
        )

    def close(self) -> None:
        self._executor.shutdown()
        self._thread.join(timeout=1.0)
        for subscription in self._subscriptions:
            self._node.destroy_subscription(subscription)
        self._executor.remove_node(self._node)
        self._node.destroy_node()


def joint_positions_by_name(msg: JointState, joint_names: list[str]) -> list[float]:
    index_by_name = {name: idx for idx, name in enumerate(msg.name)}
    missing = [name for name in joint_names if name not in index_by_name]
    if missing:
        raise KeyError(
            f"JointState missing joints {missing}; available names={list(msg.name)}. "
            "Do not rely on JointState.position order."
        )
    return [float(msg.position[index_by_name[name]]) for name in joint_names]


def gripper_width_by_name(
    msg: JointState, gripper_joint_names: list[str], single_joint_width_scale: float
) -> float:
    index_by_name = {name: idx for idx, name in enumerate(msg.name)}
    present = [name for name in gripper_joint_names if name in index_by_name]
    if not present:
        raise KeyError(
            f"Gripper JointState missing configured joints {gripper_joint_names}; "
            f"available names={list(msg.name)}"
        )

    positions = [float(msg.position[index_by_name[name]]) for name in present]
    if len(positions) == 1:
        return positions[0] * single_joint_width_scale

    return sum(positions)
