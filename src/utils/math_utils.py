"""Numerical helpers for PresisiMed kinematics and safety checks."""

from __future__ import annotations

import math
from typing import Iterable

import numpy as np


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def deg_to_rad(values: Iterable[float]) -> np.ndarray:
    return np.deg2rad(np.asarray(list(values), dtype=float))


def rad_to_deg(values: Iterable[float]) -> np.ndarray:
    return np.rad2deg(np.asarray(list(values), dtype=float))


def translation_matrix(x: float, y: float, z: float) -> np.ndarray:
    transform = np.eye(4)
    transform[:3, 3] = [x, y, z]
    return transform


def rotation_x(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array(
        [[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]],
        dtype=float,
    )


def rotation_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array(
        [[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]],
        dtype=float,
    )


def rotation_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array(
        [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]],
        dtype=float,
    )


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    return rotation_z(yaw) @ rotation_y(pitch) @ rotation_x(roll)


def matrix_to_rpy(transform: np.ndarray) -> np.ndarray:
    rot = transform[:3, :3]
    sy = math.sqrt(rot[0, 0] ** 2 + rot[1, 0] ** 2)
    singular = sy < 1e-8
    if not singular:
        roll = math.atan2(rot[2, 1], rot[2, 2])
        pitch = math.atan2(-rot[2, 0], sy)
        yaw = math.atan2(rot[1, 0], rot[0, 0])
    else:
        roll = math.atan2(-rot[1, 2], rot[1, 1])
        pitch = math.atan2(-rot[2, 0], sy)
        yaw = 0.0
    return np.array([roll, pitch, yaw], dtype=float)


def pose_error(current: np.ndarray, target: np.ndarray, orientation_weight: float = 0.25) -> np.ndarray:
    position_error = target[:3, 3] - current[:3, 3]
    orientation_error = matrix_to_rpy(target) - matrix_to_rpy(current)
    return np.concatenate([position_error, orientation_weight * orientation_error])


def distance_point_to_aabb(point: np.ndarray, minimum: np.ndarray, maximum: np.ndarray) -> float:
    clamped = np.maximum(minimum, np.minimum(point, maximum))
    return float(np.linalg.norm(point - clamped))

