from __future__ import annotations

from functools import cached_property

from lerobot.robots.robot import Robot
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from .config_gello_panda import GelloPandaConfig
from .ros_cache import RosTopicCache, gripper_width_by_name, joint_positions_by_name


PANDA_FEATURE_NAMES = [f"panda_q{i}" for i in range(7)] + ["gripper_width_m"]
GELLO_ACTION_FEATURE_NAMES = [f"gello_q{i}" for i in range(7)] + ["gello_gripper_width_m"]


class GelloPanda(Robot):
    """Passive LeRobot robot adapter for the existing ROS2 GELLO/Panda dashboard."""

    config_class = GelloPandaConfig
    name = "gello_panda"

    def __init__(self, config: GelloPandaConfig):
        super().__init__(config)
        self.config = config
        self.cameras = {}
        self._cache: RosTopicCache | None = None

    @cached_property
    def observation_features(self) -> dict[str, type]:
        return {name: float for name in PANDA_FEATURE_NAMES}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return {name: float for name in GELLO_ACTION_FEATURE_NAMES}

    @property
    def is_connected(self) -> bool:
        return self._cache is not None

    @property
    def is_calibrated(self) -> bool:
        return True

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        self._cache = RosTopicCache(
            node_name=f"lerobot_gello_panda_{self.id or 'robot'}",
            joint_state_topics=(self.config.joint_states_topic, self.config.gripper_states_topic),
        )
        self._cache.get_latest(
            self.config.joint_states_topic,
            timeout_s=self.config.connect_timeout_s,
            max_age_s=self.config.joint_max_age_s,
        )
        self._cache.get_latest(
            self.config.gripper_states_topic,
            timeout_s=self.config.connect_timeout_s,
            max_age_s=self.config.gripper_max_age_s,
        )

    def calibrate(self) -> None:
        return None

    def configure(self) -> None:
        return None

    @check_if_not_connected
    def get_observation(self) -> dict[str, float]:
        assert self._cache is not None
        joint_msg = self._cache.get_latest(
            self.config.joint_states_topic,
            timeout_s=self.config.read_timeout_s,
            max_age_s=self.config.joint_max_age_s,
        )
        gripper_msg = self._cache.get_latest(
            self.config.gripper_states_topic,
            timeout_s=self.config.read_timeout_s,
            max_age_s=self.config.gripper_max_age_s,
        )

        joints = joint_positions_by_name(joint_msg, self.config.joint_names)
        gripper = gripper_width_by_name(
            gripper_msg,
            self.config.gripper_joint_names,
            self.config.single_gripper_joint_width_scale,
        )
        values = joints + [gripper]
        return dict(zip(PANDA_FEATURE_NAMES, values, strict=True))

    @check_if_not_connected
    def send_action(self, action: dict[str, float]) -> dict[str, float]:
        return action

    @check_if_not_connected
    def disconnect(self) -> None:
        assert self._cache is not None
        self._cache.close()
        self._cache = None
