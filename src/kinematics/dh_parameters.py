"""Denavit-Hartenberg parameter model for the PresisiMed 7-axis arm."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import numpy as np

from src.utils.config_loader import load_yaml


@dataclass(frozen=True)
class DHJoint:
    name: str
    a: float
    alpha: float
    d: float
    theta_offset: float
    min_angle: float
    max_angle: float
    max_velocity: float
    max_acceleration: float
    max_jerk: float


@dataclass(frozen=True)
class RobotPostures:
    home: np.ndarray
    calibration: np.ndarray
    safe_standby: np.ndarray


@dataclass(frozen=True)
class DHRobot:
    joints: tuple[DHJoint, ...]
    postures: RobotPostures

    @property
    def joint_count(self) -> int:
        return len(self.joints)

    @property
    def lower_limits(self) -> np.ndarray:
        return np.array([joint.min_angle for joint in self.joints], dtype=float)

    @property
    def upper_limits(self) -> np.ndarray:
        return np.array([joint.max_angle for joint in self.joints], dtype=float)

    def clamp(self, joint_angles: Iterable[float]) -> np.ndarray:
        return np.clip(np.asarray(list(joint_angles), dtype=float), self.lower_limits, self.upper_limits)


def default_robot() -> DHRobot:
    joints = (
        DHJoint("J1 base yaw", 0.0, np.pi / 2, 0.180, 0.0, -2.9, 2.9, 0.70, 1.20, 4.0),
        DHJoint("J2 shoulder pitch", 0.0, -np.pi / 2, 0.000, 0.0, -1.8, 1.8, 0.60, 1.00, 3.5),
        DHJoint("J3 shoulder roll", 0.320, np.pi / 2, 0.000, 0.0, -2.4, 2.4, 0.65, 1.10, 3.5),
        DHJoint("J4 elbow pitch", 0.0, -np.pi / 2, 0.300, 0.0, -2.2, 2.2, 0.65, 1.10, 3.5),
        DHJoint("J5 wrist yaw", 0.0, np.pi / 2, 0.000, 0.0, -2.9, 2.9, 0.85, 1.40, 4.5),
        DHJoint("J6 wrist pitch", 0.0, -np.pi / 2, 0.180, 0.0, -2.0, 2.0, 0.85, 1.40, 4.5),
        DHJoint("J7 tool roll", 0.0, 0.0, 0.110, 0.0, -3.1, 3.1, 1.00, 1.60, 5.0),
    )
    return DHRobot(
        joints=joints,
        postures=RobotPostures(
            home=np.zeros(7, dtype=float),
            calibration=np.array([0.0, -0.4, 0.25, -0.7, 0.0, 0.45, 0.0], dtype=float),
            safe_standby=np.array([0.0, -0.65, 0.0, -1.0, 0.0, 0.7, 0.0], dtype=float),
        ),
    )


def load_robot_from_config(path: str | Path) -> DHRobot:
    data = load_yaml(path)
    joints = []
    for item in data["dh_parameters"]:
        limits = item["limits_rad"]
        dynamics = item["dynamics"]
        joints.append(
            DHJoint(
                name=item["name"],
                a=float(item["a"]),
                alpha=float(item["alpha"]),
                d=float(item["d"]),
                theta_offset=float(item.get("theta_offset", 0.0)),
                min_angle=float(limits["min"]),
                max_angle=float(limits["max"]),
                max_velocity=float(dynamics["max_velocity"]),
                max_acceleration=float(dynamics["max_acceleration"]),
                max_jerk=float(dynamics["max_jerk"]),
            )
        )
    postures = data["postures"]
    return DHRobot(
        joints=tuple(joints),
        postures=RobotPostures(
            home=np.asarray(postures["home"], dtype=float),
            calibration=np.asarray(postures["calibration"], dtype=float),
            safe_standby=np.asarray(postures["safe_standby"], dtype=float),
        ),
    )

