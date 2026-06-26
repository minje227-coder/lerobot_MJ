from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.robots.config import RobotConfig


def _default_joint_names() -> list[str]:
    return [f"panda_joint{i}" for i in range(1, 8)]


def _default_gripper_joint_names() -> list[str]:
    return ["panda_finger_joint1", "panda_finger_joint2"]


@RobotConfig.register_subclass("gello_panda")
@dataclass
class GelloPandaConfig(RobotConfig):
    """Passive Panda/FR3 ROS2 reader used by LeRobot record.

    This robot intentionally does not command hardware. Existing GELLO/ROS2
    dashboard processes remain the only control owner.
    """

    joint_states_topic: str = "/joint_states"
    gripper_states_topic: str = "/joint_states"
    franka_state_topic: str = "/franka_robot_state_broadcaster/robot_state"
    use_franka_state_topic: bool = True
    joint_names: list[str] = field(default_factory=_default_joint_names)
    gripper_joint_names: list[str] = field(default_factory=_default_gripper_joint_names)
    cameras: dict[str, CameraConfig] = field(default_factory=dict)
    connect_timeout_s: float = 5.0
    read_timeout_s: float = 0.5
    joint_max_age_s: float = 0.05
    gripper_max_age_s: float = 0.10
    franka_state_max_age_s: float = 0.05
    camera_max_age_ms: int = 100
    single_gripper_joint_width_scale: float = 2.0
