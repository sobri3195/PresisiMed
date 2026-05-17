"""Simulated operating environment primitives."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class SimulatedTable:
    center: np.ndarray
    size: np.ndarray


@dataclass(frozen=True)
class SimulatedBody:
    center: np.ndarray
    radius: float
    height: float


@dataclass(frozen=True)
class SimulatedTarget:
    position: np.ndarray


@dataclass(frozen=True)
class SurgicalTrainingEnvironment:
    table: SimulatedTable
    body: SimulatedBody
    target: SimulatedTarget
    safe_zone_radius: float
    forbidden_zone_radius: float


def default_environment() -> SurgicalTrainingEnvironment:
    return SurgicalTrainingEnvironment(
        table=SimulatedTable(center=np.array([0.35, 0.0, 0.0]), size=np.array([0.9, 0.55, 0.06])),
        body=SimulatedBody(center=np.array([0.38, 0.0, 0.12]), radius=0.22, height=0.16),
        target=SimulatedTarget(position=np.array([0.42, 0.05, 0.28])),
        safe_zone_radius=0.30,
        forbidden_zone_radius=0.12,
    )

