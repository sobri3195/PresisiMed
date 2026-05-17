"""Matplotlib-based 3D simulation view with a safe fallback."""

from __future__ import annotations

from typing import Iterable

import numpy as np

from src.simulation.environment import SurgicalTrainingEnvironment, default_environment
from src.simulation.robot_model import RobotModel


class MatplotlibSimulator:
    def __init__(self, robot_model: RobotModel | None = None, environment: SurgicalTrainingEnvironment | None = None) -> None:
        self.robot_model = robot_model or RobotModel()
        self.environment = environment or default_environment()
        self.trajectory: np.ndarray | None = None
        self.figure = None
        self.axis = None

    def create_figure(self):
        try:
            from matplotlib.figure import Figure
        except Exception:
            return None
        self.figure = Figure(figsize=(6.5, 5.0), dpi=100)
        self.axis = self.figure.add_subplot(111, projection="3d")
        return self.figure

    def set_trajectory(self, points: np.ndarray | None) -> None:
        self.trajectory = points

    def update(self, joint_angles: Iterable[float], status: str = "SAFE", messages: list[str] | None = None) -> None:
        if self.axis is None:
            return
        state = self.robot_model.state(joint_angles)
        ax = self.axis
        ax.clear()
        ax.set_title(f"PresisiMed 3D Simulation - {status}")
        ax.set_xlim(-0.35, 0.85)
        ax.set_ylim(-0.60, 0.60)
        ax.set_zlim(0.0, 1.05)
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.set_zlabel("Z (m)")

        points = state.link_points
        ax.plot(points[:, 0], points[:, 1], points[:, 2], "-o", color="#22577a", linewidth=3, markersize=5)
        ax.scatter(*state.end_effector_position, color="#d62828", s=50, label="Tool holder")

        env = self.environment
        self._draw_table(ax, env.table.center, env.table.size)
        self._draw_sphere(ax, env.body.center, env.body.radius, "#7bdff2", alpha=0.22)
        self._draw_sphere(ax, env.body.center, env.safe_zone_radius, "#57cc99", alpha=0.08)
        self._draw_sphere(ax, env.body.center, env.forbidden_zone_radius, "#f94144", alpha=0.18)
        ax.scatter(*env.target.position, color="#ffb703", s=60, marker="x", label="Target")

        if self.trajectory is not None and len(self.trajectory) > 1:
            ax.plot(
                self.trajectory[:, 0],
                self.trajectory[:, 1],
                self.trajectory[:, 2],
                "--",
                color="#6a4c93",
                linewidth=1.5,
                label="Trajectory",
            )

        if messages:
            ax.text2D(0.02, 0.02, "\n".join(messages[-3:]), transform=ax.transAxes, color="#9d0208")
        ax.legend(loc="upper right")
        if self.figure is not None:
            self.figure.canvas.draw_idle()

    def _draw_table(self, ax, center: np.ndarray, size: np.ndarray) -> None:
        x, y, z = center
        sx, sy, sz = size / 2.0
        xx = [x - sx, x + sx, x + sx, x - sx, x - sx]
        yy = [y - sy, y - sy, y + sy, y + sy, y - sy]
        ax.plot(xx, yy, [z + sz] * 5, color="#495057", linewidth=2)

    def _draw_sphere(self, ax, center: np.ndarray, radius: float, color: str, alpha: float) -> None:
        u = np.linspace(0, 2 * np.pi, 24)
        v = np.linspace(0, np.pi, 12)
        x = center[0] + radius * np.outer(np.cos(u), np.sin(v))
        y = center[1] + radius * np.outer(np.sin(u), np.sin(v))
        z = center[2] + radius * np.outer(np.ones_like(u), np.cos(v))
        ax.plot_surface(x, y, z, color=color, alpha=alpha, linewidth=0)

