from __future__ import annotations

import math

import numpy as np
from scipy.spatial.transform import Rotation


EE_POSE_SUFFIXES = ["x", "y", "z", "qx", "qy", "qz", "qw"]
ARM_TCP_FEATURE_NAMES = [f"joint_{idx}" for idx in range(1, 8)] + ["gripper"] + EE_POSE_SUFFIXES


def ee_pose_feature_names(prefix: str) -> list[str]:
    return [f"{prefix}_{suffix}" for suffix in EE_POSE_SUFFIXES]


def matrix_to_xyz_quat(transform: np.ndarray) -> list[float]:
    transform = np.asarray(transform, dtype=np.float64)
    if transform.shape != (4, 4):
        raise ValueError(f"Expected transform shape (4, 4), got {transform.shape}")

    xyz = transform[:3, 3]
    quat_xyzw = Rotation.from_matrix(transform[:3, :3]).as_quat()
    return [float(v) for v in np.concatenate([xyz, quat_xyzw])]


def franka_state_o_t_ee_xyz_quat(franka_state_msg) -> list[float]:
    """Convert libfranka column-major O_T_EE into xyz + quat_xyzw."""

    return matrix_to_xyz_quat(franka_state_o_t_ee_transform(franka_state_msg))


def franka_state_o_t_ee_transform(franka_state_msg) -> np.ndarray:
    """Convert libfranka column-major O_T_EE into a row-major 4x4 transform."""

    o_t_ee = np.asarray(franka_state_msg.o_t_ee, dtype=np.float64)
    if o_t_ee.shape != (16,):
        raise ValueError(f"Expected o_t_ee shape (16,), got {o_t_ee.shape}")

    return o_t_ee.reshape(4, 4, order="F")


def franka_state_o_t_ee_tcp_xyz_quat(franka_state_msg) -> list[float]:
    """Convert libfranka O_T_EE/link8 pose into hand TCP xyz + quat_xyzw."""

    return matrix_to_xyz_quat(franka_state_o_t_ee_transform(franka_state_msg) @ _FRANKA_LINK8_TO_TCP)


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    return Rotation.from_euler("xyz", [roll, pitch, yaw]).as_matrix()


def _origin_transform(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> np.ndarray:
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = _rpy_matrix(*rpy)
    transform[:3, 3] = np.asarray(xyz, dtype=np.float64)
    return transform


def _rotz_transform(theta: float) -> np.ndarray:
    c = math.cos(theta)
    s = math.sin(theta)
    return np.array(
        [
            [c, -s, 0.0, 0.0],
            [s, c, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


# Joint origins from the bundled franka-control FR3v2 URDF. The target frame is
# link8, matching libfranka O_T_EE used by FrankaState.
_FRANKA_LINK8_JOINT_ORIGINS = (
    ((0.0, 0.0, 0.333), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (-math.pi / 2.0, 0.0, 0.0)),
    ((0.0, -0.316, 0.0), (math.pi / 2.0, 0.0, 0.0)),
    ((0.0825, 0.0, 0.0), (math.pi / 2.0, 0.0, 0.0)),
    ((-0.0825, 0.384, 0.0), (-math.pi / 2.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (math.pi / 2.0, 0.0, 0.0)),
    ((0.088, 0.0, 0.0), (math.pi / 2.0, 0.0, 0.0)),
)
_FRANKA_LINK8_FIXED_ORIGIN = ((0.0, 0.0, 0.107), (0.0, 0.0, 0.0))
_FRANKA_LINK8_TO_HAND_ORIGIN = ((0.0, 0.0, 0.0), (0.0, 0.0, -math.pi / 4.0))
_FRANKA_HAND_TO_TCP_ORIGIN = ((0.0, 0.0, 0.1034), (0.0, 0.0, 0.0))
_FRANKA_LINK8_TO_TCP = _origin_transform(*_FRANKA_LINK8_TO_HAND_ORIGIN) @ _origin_transform(
    *_FRANKA_HAND_TO_TCP_ORIGIN
)


def franka_link8_fk_xyz_quat(joints: list[float]) -> list[float]:
    """Compute FR3/Panda link8 pose from 7 arm joints as xyz + quat_xyzw."""

    return matrix_to_xyz_quat(franka_link8_fk_transform(joints))


def franka_link8_fk_transform(joints: list[float]) -> np.ndarray:
    """Compute FR3/Panda base-to-link8 transform from 7 arm joints."""

    if len(joints) != 7:
        raise ValueError(f"Expected 7 joints, got {len(joints)}")

    transform = np.eye(4, dtype=np.float64)
    for joint, (xyz, rpy) in zip(joints, _FRANKA_LINK8_JOINT_ORIGINS, strict=True):
        transform = transform @ _origin_transform(xyz, rpy) @ _rotz_transform(float(joint))
    transform = transform @ _origin_transform(*_FRANKA_LINK8_FIXED_ORIGIN)
    return transform


def franka_tcp_fk_xyz_quat(joints: list[float]) -> list[float]:
    """Compute FR3/Panda hand TCP pose from 7 arm joints as xyz + quat_xyzw."""

    transform = franka_link8_fk_transform(joints) @ _FRANKA_LINK8_TO_TCP
    return matrix_to_xyz_quat(transform)
