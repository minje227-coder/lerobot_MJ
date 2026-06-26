from __future__ import annotations

from functools import cached_property
from typing import Any

from lerobot.cameras import make_cameras_from_configs
from lerobot.robots.robot import Robot
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from .config_gello_panda import GelloPandaConfig
from .kinematics import ARM_TCP_FEATURE_NAMES, franka_state_o_t_ee_tcp_xyz_quat, franka_tcp_fk_xyz_quat
from .ros_cache import RosTopicCache, gripper_width_by_name, joint_positions_by_name


PANDA_FEATURE_NAMES = ARM_TCP_FEATURE_NAMES
GELLO_ACTION_FEATURE_NAMES = ARM_TCP_FEATURE_NAMES


class GelloPanda(Robot):
    """Passive LeRobot robot adapter for the existing ROS2 GELLO/Panda dashboard."""

    config_class = GelloPandaConfig
    name = "gello_panda"

    def __init__(self, config: GelloPandaConfig):
        super().__init__(config)
        self.config = config
        self.cameras = make_cameras_from_configs(config.cameras)
        self._cache: RosTopicCache | None = None

    @cached_property
    def observation_features(self) -> dict[str, type | tuple[int, int, int]]:
        camera_features = {
            cam_key: (
                self.config.cameras[cam_key].height,
                self.config.cameras[cam_key].width,
                3,
            )
            for cam_key in self.cameras
        }
        return {**{name: float for name in PANDA_FEATURE_NAMES}, **camera_features}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return {name: float for name in GELLO_ACTION_FEATURE_NAMES}

    @property
    def is_connected(self) -> bool:
        return self._cache is not None and all(cam.is_connected for cam in self.cameras.values())

    @property
    def is_calibrated(self) -> bool:
        return True

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        try:
            self._cache = RosTopicCache(
                node_name=f"lerobot_gello_panda_{self.id or 'robot'}",
                joint_state_topics=(self.config.joint_states_topic, self.config.gripper_states_topic),
                franka_state_topics=(self.config.franka_state_topic,) if self.config.use_franka_state_topic else (),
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
            if self.config.use_franka_state_topic:
                self._cache.get_latest(
                    self.config.franka_state_topic,
                    timeout_s=self.config.connect_timeout_s,
                    max_age_s=self.config.franka_state_max_age_s,
                )
            for cam in self.cameras.values():
                cam.connect()
        except Exception:
            self._disconnect_cameras()
            if self._cache is not None:
                self._cache.close()
                self._cache = None
            raise

    def calibrate(self) -> None:
        return None

    def configure(self) -> None:
        return None

    @check_if_not_connected
    def get_observation(self) -> dict[str, Any]:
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
        if self.config.use_franka_state_topic:
            franka_state_msg = self._cache.get_latest(
                self.config.franka_state_topic,
                timeout_s=self.config.read_timeout_s,
                max_age_s=self.config.franka_state_max_age_s,
            )
            ee_pose = franka_state_o_t_ee_tcp_xyz_quat(franka_state_msg)
        else:
            ee_pose = franka_tcp_fk_xyz_quat(joints)
        values = joints + [gripper] + ee_pose
        observation: dict[str, Any] = dict(zip(PANDA_FEATURE_NAMES, values, strict=True))
        for cam_key, cam in self.cameras.items():
            observation[cam_key] = cam.read_latest(max_age_ms=self.config.camera_max_age_ms)
        return observation

    @check_if_not_connected
    def send_action(self, action: dict[str, float]) -> dict[str, float]:
        return action

    @check_if_not_connected
    def disconnect(self) -> None:
        assert self._cache is not None
        self._disconnect_cameras()
        self._cache.close()
        self._cache = None

    def _disconnect_cameras(self) -> None:
        for cam in self.cameras.values():
            if cam.is_connected:
                cam.disconnect()
