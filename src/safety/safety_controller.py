"""Fail-safe command validation for PresisiMed simulation."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Iterable

import numpy as np

from src.kinematics.dh_parameters import DHRobot, default_robot
from src.kinematics.forward_kinematics import forward_kinematics
from src.safety.audit_logger import AuditLogger
from src.safety.collision_checker import CollisionChecker, CollisionReport


class SafetyStatus(str, Enum):
    SAFE = "SAFE"
    WARNING = "WARNING"
    LOCKED = "LOCKED"
    EMERGENCY_STOP = "EMERGENCY_STOP"


@dataclass(frozen=True)
class SafetyDecision:
    accepted: bool
    status: SafetyStatus
    command: np.ndarray
    messages: list[str]
    collision_report: CollisionReport | None = None


class SafetyController:
    def __init__(
        self,
        robot: DHRobot | None = None,
        collision_checker: CollisionChecker | None = None,
        audit_logger: AuditLogger | None = None,
        workspace_min: Iterable[float] = (-0.8, -0.8, 0.0),
        workspace_max: Iterable[float] = (0.8, 0.8, 1.1),
    ) -> None:
        self.robot = robot or default_robot()
        self.collision_checker = collision_checker or CollisionChecker()
        self.audit_logger = audit_logger or AuditLogger()
        self.workspace_min = np.asarray(list(workspace_min), dtype=float)
        self.workspace_max = np.asarray(list(workspace_max), dtype=float)
        self.status = SafetyStatus.SAFE
        self.deadman_enabled = True
        self.emergency_stop_active = False

    def emergency_stop(self) -> None:
        self.emergency_stop_active = True
        self.status = SafetyStatus.EMERGENCY_STOP
        self.audit_logger.record("emergency_stop", {"status": self.status.value})

    def reset_emergency_stop(self) -> None:
        self.emergency_stop_active = False
        self.status = SafetyStatus.SAFE
        self.audit_logger.record("reset_emergency_stop", {"status": self.status.value})

    def set_deadman(self, enabled: bool) -> None:
        self.deadman_enabled = enabled
        self.audit_logger.record("deadman_switch", {"enabled": enabled})

    def validate_joint_command(self, joint_angles: Iterable[float], source: str = "unknown") -> SafetyDecision:
        command = np.asarray(list(joint_angles), dtype=float)
        messages: list[str] = []

        if self.emergency_stop_active:
            decision = SafetyDecision(False, SafetyStatus.EMERGENCY_STOP, command, ["Emergency stop is active"])
            self._record(source, decision)
            return decision

        if not self.deadman_enabled:
            decision = SafetyDecision(False, SafetyStatus.LOCKED, command, ["Dead-man switch is not engaged"])
            self._record(source, decision)
            return decision

        if command.shape != (self.robot.joint_count,):
            decision = SafetyDecision(False, SafetyStatus.LOCKED, command, [f"Expected {self.robot.joint_count} joints"])
            self._record(source, decision)
            return decision

        below = command < self.robot.lower_limits
        above = command > self.robot.upper_limits
        if bool(np.any(below | above)):
            messages.append("Command exceeds software joint limits")
            decision = SafetyDecision(False, SafetyStatus.LOCKED, self.robot.clamp(command), messages)
            self._record(source, decision)
            return decision

        fk = forward_kinematics(command, self.robot)
        end_position = fk.position
        if bool(np.any(end_position < self.workspace_min) or np.any(end_position > self.workspace_max)):
            messages.append("End-effector is outside configured workspace limits")
            decision = SafetyDecision(False, SafetyStatus.LOCKED, command, messages)
            self._record(source, decision)
            return decision

        link_points = [transform[:3, 3] for transform in fk.transforms]
        collision_report = self.collision_checker.check_points(link_points)
        if collision_report.collision:
            messages.extend(collision_report.messages)
            decision = SafetyDecision(False, SafetyStatus.LOCKED, command, messages, collision_report)
            self._record(source, decision)
            return decision
        if collision_report.warning:
            messages.extend(collision_report.messages)
            decision = SafetyDecision(True, SafetyStatus.WARNING, command, messages, collision_report)
            self.status = SafetyStatus.WARNING
            self._record(source, decision)
            return decision

        decision = SafetyDecision(True, SafetyStatus.SAFE, command, ["Command accepted"], collision_report)
        self.status = SafetyStatus.SAFE
        self._record(source, decision)
        return decision

    def _record(self, source: str, decision: SafetyDecision) -> None:
        self.status = decision.status
        self.audit_logger.record(
            "command_validation",
            {
                "source": source,
                "accepted": decision.accepted,
                "status": decision.status.value,
                "messages": decision.messages,
                "command": decision.command.tolist(),
            },
        )

