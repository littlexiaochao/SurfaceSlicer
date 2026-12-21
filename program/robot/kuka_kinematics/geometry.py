"""Small SO(3)/SE(3) helpers used by the simulator.

All public pose helpers use:
    R = Rz(yaw) @ Ry(pitch) @ Rx(roll)
with roll/pitch/yaw supplied in degrees at the API boundary.
"""

from __future__ import annotations

import math
from typing import Sequence, Tuple

import numpy as np


Array = np.ndarray


def translation(xyz_m: Sequence[float]) -> Array:
    result = np.eye(4, dtype=float)
    result[:3, 3] = np.asarray(xyz_m, dtype=float)
    return result


def rotation_x(angle_rad: float) -> Array:
    return _rotation_matrix_3(
        [
            [1.0, 0.0, 0.0],
            [0.0, math.cos(angle_rad), -math.sin(angle_rad)],
            [0.0, math.sin(angle_rad), math.cos(angle_rad)],
        ]
    )


def rotation_y(angle_rad: float) -> Array:
    return _rotation_matrix_3(
        [
            [math.cos(angle_rad), 0.0, math.sin(angle_rad)],
            [0.0, 1.0, 0.0],
            [-math.sin(angle_rad), 0.0, math.cos(angle_rad)],
        ]
    )


def rotation_z(angle_rad: float) -> Array:
    return _rotation_matrix_3(
        [
            [math.cos(angle_rad), -math.sin(angle_rad), 0.0],
            [math.sin(angle_rad), math.cos(angle_rad), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )


def _rotation_matrix_3(rotation: Sequence[Sequence[float]]) -> Array:
    result = np.eye(4, dtype=float)
    result[:3, :3] = np.asarray(rotation, dtype=float)
    return result


def rpy_rad_to_matrix(roll: float, pitch: float, yaw: float) -> Array:
    return rotation_z(yaw) @ rotation_y(pitch) @ rotation_x(roll)


def rpy_deg_to_matrix(rpy_deg: Sequence[float]) -> Array:
    roll, pitch, yaw = np.radians(np.asarray(rpy_deg, dtype=float))
    return rpy_rad_to_matrix(float(roll), float(pitch), float(yaw))


def matrix_to_rpy_deg(rotation: Array) -> Tuple[float, float, float]:
    """Convert R = Rz(yaw) Ry(pitch) Rx(roll) to roll/pitch/yaw in degrees."""

    r = np.asarray(rotation, dtype=float)[:3, :3]
    sin_pitch = float(np.clip(-r[2, 0], -1.0, 1.0))
    pitch = math.asin(sin_pitch)
    cos_pitch = math.cos(pitch)

    if abs(cos_pitch) > 1e-9:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    else:
        roll = 0.0
        if sin_pitch > 0.0:
            yaw = -math.atan2(r[0, 1], r[1, 1])
        else:
            yaw = math.atan2(-r[0, 1], r[1, 1])
    return tuple(float(value) for value in np.degrees([roll, pitch, yaw]))


def rotation_about_axis(axis: Sequence[float], angle_rad: float) -> Array:
    axis_array = np.asarray(axis, dtype=float)
    norm = float(np.linalg.norm(axis_array))
    if norm < 1e-12:
        raise ValueError("Joint axis must be non-zero")
    x, y, z = axis_array / norm
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    one_minus_c = 1.0 - c
    rotation = np.array(
        [
            [c + x * x * one_minus_c, x * y * one_minus_c - z * s, x * z * one_minus_c + y * s],
            [y * x * one_minus_c + z * s, c + y * y * one_minus_c, y * z * one_minus_c - x * s],
            [z * x * one_minus_c - y * s, z * y * one_minus_c + x * s, c + z * z * one_minus_c],
        ],
        dtype=float,
    )
    return _rotation_matrix_3(rotation)


def rotation_vector_from_matrix(rotation: Array) -> Array:
    """Axis-angle logarithm of a rotation matrix, in the base frame."""

    r = np.asarray(rotation, dtype=float)[:3, :3]
    cos_angle = float(np.clip((np.trace(r) - 1.0) * 0.5, -1.0, 1.0))
    angle = math.acos(cos_angle)
    skew_vector = np.array(
        [
            r[2, 1] - r[1, 2],
            r[0, 2] - r[2, 0],
            r[1, 0] - r[0, 1],
        ],
        dtype=float,
    )
    if angle < 1e-9:
        return 0.5 * skew_vector
    if math.pi - angle < 1e-6:
        values, vectors = np.linalg.eigh((r + np.eye(3)) * 0.5)
        axis = vectors[:, int(np.argmax(values))]
        if float(np.dot(axis, skew_vector)) < 0.0:
            axis = -axis
        return axis * angle
    return skew_vector * (angle / (2.0 * math.sin(angle)))


def pose_matrix(position_m: Sequence[float], rpy_deg: Sequence[float]) -> Array:
    result = rpy_deg_to_matrix(rpy_deg)
    result[:3, 3] = np.asarray(position_m, dtype=float)
    return result
