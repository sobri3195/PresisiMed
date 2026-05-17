"""Safety-aware trajectory planning."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

import numpy as np

from src.kinematics.dh_parameters import DHRobot, default_robot
from src.safety.safety_controller import SafetyController, SafetyDecision, SafetyStatus
from src.trajectory.motion_profile import estimate_peak_velocity, interpolate_joint_space


@dataclass(frozen=True)
class Trajectory:
    points: np.ndarray
    dt: float
    accepted: bool
    messages: list[str]


class TrajectoryPlanner:
    def __init__(self, robot: DHRobot | None = None, safety: SafetyController | None = None) -> None:
        self.robot = robot or default_robot()
        self.safety = safety or SafetyController(self.robot)

    def plan_joint_trajectory(
        self,
        start: Iterable[float],
        goal: Iterable[float],
        duration: float = 4.0,
        steps: int = 100,
    ) -> Trajectory:
        start_arr = np.asarray(list(start), dtype=float)
        goal_arr = np.asarray(list(goal), dtype=float)
        dt = duration / max(steps - 1, 1)
        path = interpolate_joint_space(start_arr, goal_arr, steps=steps)
        messages: list[str] = []

        peak_velocity = estimate_peak_velocity(path, dt)
        max_velocity = np.array([joint.max_velocity for joint in self.robot.joints], dtype=float)
        if bool(np.any(peak_velocity > max_velocity)):
            messages.append("Trajectory exceeds joint velocity limits")
            return Trajectory(path, dt, False, messages)

        for index, point in enumerate(path):
            decision: SafetyDecision = self.safety.validate_joint_command(point, source=f"trajectory_step_{index}")
            if decision.status in {SafetyStatus.LOCKED, SafetyStatus.EMERGENCY_STOP} or not decision.accepted:
                messages.extend([f"Rejected at step {index}: {message}" for message in decision.messages])
                return Trajectory(path[: index + 1], dt, False, messages)
            if decision.status == SafetyStatus.WARNING:
                messages.extend([f"Warning at step {index}: {message}" for message in decision.messages])

        if not messages:
            messages.append("Trajectory accepted")
        return Trajectory(path, dt, True, messages)

