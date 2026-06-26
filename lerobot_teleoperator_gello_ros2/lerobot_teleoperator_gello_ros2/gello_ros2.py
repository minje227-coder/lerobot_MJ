from __future__ import annotations

from functools import cached_property
from typing import Any

from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from lerobot_robot_gello_panda.kinematics import ARM_TCP_FEATURE_NAMES, franka_tcp_fk_xyz_quat

from .config_gello_ros2 import GelloRos2Config
from .ros_cache import RosTopicCache, joint_positions_by_name


GELLO_ACTION_FEATURE_NAMES = ARM_TCP_FEATURE_NAMES


class GelloRos2(Teleoperator):
    """LeRobot teleoperator adapter for the existing GELLO ROS2 publisher."""

    config_class = GelloRos2Config
    name = "gello_ros2"

    def __init__(self, config: GelloRos2Config):
        super().__init__(config)
        self.config = config
        self._cache: RosTopicCache | None = None

    @cached_property
    def action_features(self) -> dict[str, type]:
        return {name: float for name in GELLO_ACTION_FEATURE_NAMES}

    @property
    def feedback_features(self) -> dict:
        return {}

    @property
    def is_connected(self) -> bool:
        return self._cache is not None

    @property
    def is_calibrated(self) -> bool:
        return True

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        self._cache = RosTopicCache(
            node_name=f"lerobot_gello_ros2_{self.id or 'teleop'}",
            joint_state_topics=(self.config.gello_joint_states_topic,),
            float_topics=(self.config.gripper_target_topic,),
        )
        self._cache.get_latest(
            self.config.gello_joint_states_topic,
            timeout_s=self.config.connect_timeout_s,
            max_age_s=self.config.joint_max_age_s,
        )
        self._cache.get_latest(
            self.config.gripper_target_topic,
            timeout_s=self.config.connect_timeout_s,
            max_age_s=self.config.gripper_max_age_s,
        )

    def calibrate(self) -> None:
        return None

    def configure(self) -> None:
        return None

    @check_if_not_connected
    def get_action(self) -> dict[str, float]:
        assert self._cache is not None
        joint_msg = self._cache.get_latest(
            self.config.gello_joint_states_topic,
            timeout_s=self.config.read_timeout_s,
            max_age_s=self.config.joint_max_age_s,
        )
        gripper_msg = self._cache.get_latest(
            self.config.gripper_target_topic,
            timeout_s=self.config.read_timeout_s,
            max_age_s=self.config.gripper_max_age_s,
        )

        joints = joint_positions_by_name(joint_msg, self.config.joint_names)
        gripper_width_m = float(gripper_msg.data) * self.config.max_gripper_width_m
        ee_pose = franka_tcp_fk_xyz_quat(joints)
        values = joints + [gripper_width_m] + ee_pose
        return dict(zip(GELLO_ACTION_FEATURE_NAMES, values, strict=True))

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        return None

    @check_if_not_connected
    def disconnect(self) -> None:
        assert self._cache is not None
        self._cache.close()
        self._cache = None
