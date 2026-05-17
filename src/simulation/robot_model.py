"""Robot model adapter for visualization."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

import numpy as np

from src.kinematics.dh_parameters import DHRobot, default_robot
from src.kinematics.forward_kinematics import forward_kinematics


@dataclass(frozen=True)
class RobotVisualizationState:
    link_points: np.ndarray
    end_effector_position: np.ndarray
    joint_angles: np.ndarray


class RobotModel:
    def __init__(self, robot: DHRobot | None = None) -> None:
        self.robot = robot or default_robot()

    def state(self, joint_angles: Iterable[float]) -> RobotVisualizationState:
        angles = np.asarray(list(joint_angles), dtype=float)
        fk = forward_kinematics(angles, self.robot)
        points = np.array([transform[:3, 3] for transform in fk.transforms], dtype=float)
        return RobotVisualizationState(points, fk.position, angles)

