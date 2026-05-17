"""Smooth motion profiles for simulated non-clinical robot movement."""

from __future__ import annotations

import numpy as np


def smootherstep(t: np.ndarray) -> np.ndarray:
    clipped = np.clip(t, 0.0, 1.0)
    return clipped**3 * (clipped * (clipped * 6 - 15) + 10)


def interpolate_joint_space(start: np.ndarray, goal: np.ndarray, steps: int = 80) -> np.ndarray:
    if steps < 2:
        raise ValueError("Trajectory requires at least two steps")
    t = np.linspace(0.0, 1.0, steps)
    profile = smootherstep(t)[:, None]
    return start[None, :] + (goal - start)[None, :] * profile


def estimate_peak_velocity(path: np.ndarray, dt: float) -> np.ndarray:
    if len(path) < 2:
        return np.zeros(path.shape[1], dtype=float)
    velocities = np.diff(path, axis=0) / dt
    return np.max(np.abs(velocities), axis=0)

