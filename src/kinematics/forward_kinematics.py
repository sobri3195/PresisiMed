"""Forward kinematics for a standard DH 7-axis robot arm."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable

import numpy as np

from src.kinematics.dh_parameters import DHRobot, default_robot
from src.utils.math_utils import matrix_to_rpy


@dataclass(frozen=True)
class ForwardKinematicsResult:
    transforms: list[np.ndarray]
    end_effector: np.ndarray

    @property
    def position(self) -> np.ndarray:
        return self.end_effector[:3, 3]

    @property
    def rpy(self) -> np.ndarray:
        return matrix_to_rpy(self.end_effector)


def dh_transform(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def forward_kinematics(joint_angles: Iterable[float], robot: DHRobot | None = None) -> ForwardKinematicsResult:
    robot = robot or default_robot()
    angles = np.asarray(list(joint_angles), dtype=float)
    if angles.shape != (robot.joint_count,):
        raise ValueError(f"Expected {robot.joint_count} joint angles, got {angles.shape}")

    current = np.eye(4)
    transforms = [current.copy()]
    for angle, joint in zip(angles, robot.joints):
        current = current @ dh_transform(joint.a, joint.alpha, joint.d, angle + joint.theta_offset)
        transforms.append(current.copy())
    return ForwardKinematicsResult(transforms=transforms, end_effector=current)

