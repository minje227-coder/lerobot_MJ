from dataclasses import dataclass, field

from lerobot.teleoperators.config import TeleoperatorConfig


def _default_joint_names() -> list[str]:
    return [f"fr3_joint{i}" for i in range(1, 8)]


@TeleoperatorConfig.register_subclass("gello_ros2")
@dataclass
class GelloRos2Config(TeleoperatorConfig):
    """GELLO teleoperator that reads the existing ROS2 GELLO publisher."""

    gello_joint_states_topic: str = "/gello/joint_states"
    gripper_target_topic: str = "/gripper/gripper_client/target_gripper_width_percent"
    joint_names: list[str] = field(default_factory=_default_joint_names)
    connect_timeout_s: float = 5.0
    read_timeout_s: float = 0.5
    joint_max_age_s: float = 0.05
    gripper_max_age_s: float = 0.10
    max_gripper_width_m: float = 0.08
