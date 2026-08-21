"""Rotation helpers for the ROKAE 7D HIL-SERL action contract.

The official Franka environment interprets action[3:6] as a spatial rotation
vector and composes it by left multiplication::

    R_next = Exp(action[3:6] * scale) @ R_current

ROKAE's ServoL shared-memory boundary uses static-XYZ roll/pitch/yaw in degrees
instead of quaternions.  These helpers preserve the Franka composition while
unwrapping the resulting Euler angles near the current command so an equivalent
179 -> -179 degree representation never becomes a 358 degree command jump.
"""

from __future__ import annotations

import numpy as np


def rpy_xyz_to_matrix(rpy_rad: np.ndarray) -> np.ndarray:
    """Static XYZ RPY to rotation matrix (Rz @ Ry @ Rx)."""
    roll, pitch, yaw = np.asarray(rpy_rad, dtype=np.float64).reshape(3)
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.asarray(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def matrix_to_rpy_xyz(matrix: np.ndarray) -> np.ndarray:
    """Rotation matrix to static XYZ RPY, matching the ROKAE SDK convention."""
    rotation = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
    r00, r10, r20 = rotation[0, 0], rotation[1, 0], rotation[2, 0]
    r01, r11 = rotation[0, 1], rotation[1, 1]
    r21, r22 = rotation[2, 1], rotation[2, 2]
    pitch = np.arctan2(-r20, np.hypot(r00, r10))
    if abs(pitch) > (np.pi / 2.0 - 1e-12):
        yaw = np.arctan2(-r01, r11)
        roll = 0.0
    else:
        roll = np.arctan2(r21, r22)
        yaw = np.arctan2(r10, r00)
    return np.asarray([roll, pitch, yaw], dtype=np.float64)


def rotation_vector_to_matrix(rotation_vector_rad: np.ndarray) -> np.ndarray:
    """Rodrigues exponential map for a three-dimensional rotation vector."""
    vector = np.asarray(rotation_vector_rad, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(vector)):
        raise ValueError("rotation vector contains non-finite values")
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        # First-order behavior matters for small policy actions.
        x, y, z = vector
        skew = np.asarray([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
        return np.eye(3, dtype=np.float64) + skew
    axis = vector / angle
    x, y, z = axis
    skew = np.asarray([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return (
        np.eye(3, dtype=np.float64)
        + np.sin(angle) * skew
        + (1.0 - np.cos(angle)) * (skew @ skew)
    )


def matrix_to_quaternion_wxyz(matrix: np.ndarray) -> np.ndarray:
    """Stable rotation-matrix conversion used by the logarithm map."""
    rotation = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        quaternion = np.asarray(
            [
                0.25 * scale,
                (rotation[2, 1] - rotation[1, 2]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[1, 0] - rotation[0, 1]) / scale,
            ]
        )
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        scale = np.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
        quaternion = np.asarray(
            [
                (rotation[2, 1] - rotation[1, 2]) / scale,
                0.25 * scale,
                (rotation[0, 1] + rotation[1, 0]) / scale,
                (rotation[0, 2] + rotation[2, 0]) / scale,
            ]
        )
    elif rotation[1, 1] > rotation[2, 2]:
        scale = np.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
        quaternion = np.asarray(
            [
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[0, 1] + rotation[1, 0]) / scale,
                0.25 * scale,
                (rotation[1, 2] + rotation[2, 1]) / scale,
            ]
        )
    else:
        scale = np.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
        quaternion = np.asarray(
            [
                (rotation[1, 0] - rotation[0, 1]) / scale,
                (rotation[0, 2] + rotation[2, 0]) / scale,
                (rotation[1, 2] + rotation[2, 1]) / scale,
                0.25 * scale,
            ]
        )
    norm = float(np.linalg.norm(quaternion))
    if not np.all(np.isfinite(quaternion)) or norm < 1e-12:
        raise ValueError("cannot convert invalid rotation matrix to quaternion")
    return quaternion / norm


def quaternion_wxyz_to_matrix(quaternion_wxyz: np.ndarray) -> np.ndarray:
    """Unit wxyz quaternion to a rotation matrix."""
    quaternion = np.asarray(quaternion_wxyz, dtype=np.float64).reshape(4)
    norm = float(np.linalg.norm(quaternion))
    if not np.all(np.isfinite(quaternion)) or norm < 1e-12:
        raise ValueError("invalid wxyz quaternion")
    w, x, y, z = quaternion / norm
    return np.asarray(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def matrix_to_rotation_vector(matrix: np.ndarray) -> np.ndarray:
    """Shortest-arc logarithm map from a rotation matrix."""
    quaternion = matrix_to_quaternion_wxyz(matrix)
    if quaternion[0] < 0.0:
        quaternion *= -1.0
    vector_norm = float(np.linalg.norm(quaternion[1:]))
    if vector_norm < 1e-12:
        return np.zeros(3, dtype=np.float64)
    angle = 2.0 * np.arctan2(vector_norm, float(np.clip(quaternion[0], 0.0, 1.0)))
    return quaternion[1:] * (angle / vector_norm)


def clip_vector_norm(value: np.ndarray, max_norm: float) -> tuple[np.ndarray, bool]:
    """Direction-preserving Euclidean norm clipping."""
    vector = np.asarray(value, dtype=np.float64).reshape(3)
    limit = float(max_norm)
    if not np.all(np.isfinite(vector)):
        raise ValueError("vector contains non-finite values")
    if not np.isfinite(limit) or limit <= 0.0:
        raise ValueError(f"max_norm must be finite and positive, got {max_norm}")
    norm = float(np.linalg.norm(vector))
    if norm <= limit:
        return vector, False
    return vector * (limit / norm), True


def unwrap_degrees_near(reference_deg: np.ndarray, wrapped_deg: np.ndarray) -> np.ndarray:
    """Choose the equivalent per-axis Euler representation nearest a reference."""
    reference = np.asarray(reference_deg, dtype=np.float64).reshape(3)
    wrapped = np.asarray(wrapped_deg, dtype=np.float64).reshape(3)
    return reference + (wrapped - reference + 180.0) % 360.0 - 180.0


def compose_spatial_rotation_delta_rpy_deg(
    current_rpy_deg: np.ndarray,
    rotation_vector_rad: np.ndarray,
) -> np.ndarray:
    """Apply the official Franka spatial rotvec convention at the ROKAE boundary."""
    current = np.asarray(current_rpy_deg, dtype=np.float64).reshape(3)
    current_rotation = rpy_xyz_to_matrix(np.radians(current))
    target_rotation = rotation_vector_to_matrix(rotation_vector_rad) @ current_rotation
    wrapped_target = np.degrees(matrix_to_rpy_xyz(target_rotation))
    return unwrap_degrees_near(current, wrapped_target)


def compose_eef_rotation_delta_rpy_deg(
    current_rpy_deg: np.ndarray,
    rotation_vector_rad: np.ndarray,
) -> np.ndarray:
    """Apply a body/tool-frame rotvec by right multiplication.

    The resulting absolute orientation satisfies
    ``R_target = R_current @ Exp(drot_eef)``.
    """
    current = np.asarray(current_rpy_deg, dtype=np.float64).reshape(3)
    current_rotation = rpy_xyz_to_matrix(np.radians(current))
    target_rotation = current_rotation @ rotation_vector_to_matrix(
        rotation_vector_rad
    )
    wrapped_target = np.degrees(matrix_to_rpy_xyz(target_rotation))
    return unwrap_degrees_near(current, wrapped_target)


def spatial_rotation_delta_from_rpy_deg(
    current_rpy_deg: np.ndarray,
    target_rpy_deg: np.ndarray,
) -> np.ndarray:
    """Return drot where ``R_target = Exp(drot) @ R_current``."""
    current_rotation = rpy_xyz_to_matrix(
        np.radians(np.asarray(current_rpy_deg, dtype=np.float64).reshape(3))
    )
    target_rotation = rpy_xyz_to_matrix(
        np.radians(np.asarray(target_rpy_deg, dtype=np.float64).reshape(3))
    )
    return matrix_to_rotation_vector(target_rotation @ current_rotation.T)


def eef_rotation_delta_from_rpy_deg(
    current_rpy_deg: np.ndarray,
    target_rpy_deg: np.ndarray,
) -> np.ndarray:
    """Return ``drot_eef`` where ``R_target = R_current @ Exp(drot_eef)``."""
    current_rotation = rpy_xyz_to_matrix(
        np.radians(np.asarray(current_rpy_deg, dtype=np.float64).reshape(3))
    )
    target_rotation = rpy_xyz_to_matrix(
        np.radians(np.asarray(target_rpy_deg, dtype=np.float64).reshape(3))
    )
    return matrix_to_rotation_vector(current_rotation.T @ target_rotation)


def spatial_rotation_delta_from_quaternion_wxyz(
    current_wxyz: np.ndarray,
    target_wxyz: np.ndarray,
) -> np.ndarray:
    """Spatial shortest-arc rotvec between two H5 wxyz orientations."""
    current_rotation = quaternion_wxyz_to_matrix(current_wxyz)
    target_rotation = quaternion_wxyz_to_matrix(target_wxyz)
    return matrix_to_rotation_vector(target_rotation @ current_rotation.T)


def eef_rotation_delta_from_quaternion_wxyz(
    current_wxyz: np.ndarray,
    target_wxyz: np.ndarray,
) -> np.ndarray:
    """Body/tool-frame shortest-arc rotvec between H5 wxyz orientations."""
    current_rotation = quaternion_wxyz_to_matrix(current_wxyz)
    target_rotation = quaternion_wxyz_to_matrix(target_wxyz)
    return matrix_to_rotation_vector(current_rotation.T @ target_rotation)


def eef_translation_delta_to_base(
    current_rpy_deg: np.ndarray,
    translation_delta_eef_m: np.ndarray,
) -> np.ndarray:
    """Rotate an EEF translation increment into the robot base frame."""
    current_rotation = rpy_xyz_to_matrix(
        np.radians(np.asarray(current_rpy_deg, dtype=np.float64).reshape(3))
    )
    delta_eef = np.asarray(
        translation_delta_eef_m, dtype=np.float64
    ).reshape(3)
    if not np.all(np.isfinite(delta_eef)):
        raise ValueError("EEF translation delta contains non-finite values")
    return current_rotation @ delta_eef


def base_translation_delta_to_eef(
    current_rpy_deg: np.ndarray,
    translation_delta_base_m: np.ndarray,
) -> np.ndarray:
    """Rotate a robot-base translation increment into the current EEF."""
    current_rotation = rpy_xyz_to_matrix(
        np.radians(np.asarray(current_rpy_deg, dtype=np.float64).reshape(3))
    )
    delta_base = np.asarray(
        translation_delta_base_m, dtype=np.float64
    ).reshape(3)
    if not np.all(np.isfinite(delta_base)):
        raise ValueError("base translation delta contains non-finite values")
    return current_rotation.T @ delta_base


def compose_eef_pose_delta_mm_deg(
    current_pose_mm_deg: np.ndarray,
    translation_delta_eef_m: np.ndarray,
    rotation_delta_eef_rad: np.ndarray,
) -> np.ndarray:
    """Compose one EEF transform onto an absolute ROKAE Cartesian command."""
    current = np.asarray(current_pose_mm_deg, dtype=np.float64).reshape(6)
    if not np.all(np.isfinite(current)):
        raise ValueError("current Cartesian command contains non-finite values")
    target = current.copy()
    target[:3] += (
        eef_translation_delta_to_base(current[3:], translation_delta_eef_m)
        * 1000.0
    )
    target[3:] = compose_eef_rotation_delta_rpy_deg(
        current[3:], rotation_delta_eef_rad
    )
    return target


def eef_pose_delta_from_mm_deg(
    current_pose_mm_deg: np.ndarray,
    target_pose_mm_deg: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Recover the EEF transform between two absolute ROKAE commands."""
    current = np.asarray(current_pose_mm_deg, dtype=np.float64).reshape(6)
    target = np.asarray(target_pose_mm_deg, dtype=np.float64).reshape(6)
    if not np.all(np.isfinite(current)) or not np.all(np.isfinite(target)):
        raise ValueError("Cartesian command contains non-finite values")
    translation_delta_base_m = (target[:3] - current[:3]) / 1000.0
    return (
        base_translation_delta_to_eef(
            current[3:], translation_delta_base_m
        ),
        eef_rotation_delta_from_rpy_deg(current[3:], target[3:]),
    )
