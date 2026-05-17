"""Damped least-squares inverse kinematics for simulation and training."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

import numpy as np

from src.kinematics.dh_parameters import DHRobot, default_robot
from src.kinematics.forward_kinematics import forward_kinematics
from src.utils.math_utils import pose_error, rpy_to_matrix, translation_matrix


@dataclass(frozen=True)
class IKResult:
    success: bool
    joint_angles: np.ndarray
    iterations: int
    error_norm: float
    message: str


def target_transform(x: float, y: float, z: float, roll: float, pitch: float, yaw: float) -> np.ndarray:
    return translation_matrix(x, y, z) @ rpy_to_matrix(roll, pitch, yaw)


def numerical_jacobian(angles: np.ndarray, target: np.ndarray, robot: DHRobot, step: float = 1e-5) -> np.ndarray:
    base_error = pose_error(forward_kinematics(angles, robot).end_effector, target)
    jacobian = np.zeros((6, robot.joint_count), dtype=float)
    for index in range(robot.joint_count):
        shifted = angles.copy()
        shifted[index] += step
        shifted_error = pose_error(forward_kinematics(shifted, robot).end_effector, target)
        jacobian[:, index] = (shifted_error - base_error) / step
    return jacobian


def inverse_kinematics(
    target: np.ndarray,
    initial_angles: Iterable[float] | None = None,
    robot: DHRobot | None = None,
    max_iterations: int = 160,
    tolerance: float = 1e-3,
    damping: float = 0.08,
) -> IKResult:
    robot = robot or default_robot()
    angles = robot.clamp(initial_angles if initial_angles is not None else robot.postures.safe_standby)

    last_error_norm = float("inf")
    for iteration in range(1, max_iterations + 1):
        current = forward_kinematics(angles, robot).end_effector
        error = pose_error(current, target)
        error_norm = float(np.linalg.norm(error))
        if error_norm < tolerance:
            return IKResult(True, angles, iteration, error_norm, "IK converged within tolerance")

        jacobian = numerical_jacobian(angles, target, robot)
        lhs = jacobian @ jacobian.T + (damping**2) * np.eye(6)
        # The Jacobian is computed over pose error, so the corrective step must
        # move opposite the current error gradient.
        delta = -jacobian.T @ np.linalg.solve(lhs, error)
        angles = robot.clamp(angles + np.clip(delta, -0.08, 0.08))
        last_error_norm = error_norm

    return IKResult(False, angles, max_iterations, last_error_norm, "IK did not converge within iteration budget")
