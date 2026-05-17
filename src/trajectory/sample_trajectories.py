"""Built-in sample trajectories for training and demonstration."""

from __future__ import annotations

import numpy as np

from src.kinematics.dh_parameters import DHRobot, default_robot


def gentle_tool_arc(robot: DHRobot | None = None) -> tuple[np.ndarray, np.ndarray]:
    robot = robot or default_robot()
    start = robot.postures.safe_standby
    goal = start + np.array([0.20, 0.10, -0.15, 0.25, 0.10, -0.12, 0.18], dtype=float)
    return start, robot.clamp(goal)


def calibration_sweep(robot: DHRobot | None = None) -> tuple[np.ndarray, np.ndarray]:
    robot = robot or default_robot()
    return robot.postures.home, robot.postures.calibration

