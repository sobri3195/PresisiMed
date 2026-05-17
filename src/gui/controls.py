"""Tkinter control widgets for joints and Cartesian targets."""

from __future__ import annotations

import tkinter as tk
from tkinter import ttk
from typing import Callable

import numpy as np

from src.kinematics.dh_parameters import DHRobot


class JointControls(ttk.LabelFrame):
    def __init__(self, parent, robot: DHRobot, on_change: Callable[[np.ndarray], None]) -> None:
        super().__init__(parent, text="Manual Joint Control", padding=8)
        self.robot = robot
        self.on_change = on_change
        self.vars = [tk.DoubleVar(value=0.0) for _ in robot.joints]
        self.value_labels: list[ttk.Label] = []

        for index, joint in enumerate(robot.joints):
            ttk.Label(self, text=f"J{index + 1}").grid(row=index, column=0, sticky="w")
            slider = ttk.Scale(
                self,
                from_=joint.min_angle,
                to=joint.max_angle,
                variable=self.vars[index],
                command=lambda _value, i=index: self._changed(i),
                length=230,
            )
            slider.grid(row=index, column=1, sticky="ew", padx=4)
            label = ttk.Label(self, width=8)
            label.grid(row=index, column=2, sticky="e")
            self.value_labels.append(label)
        self.columnconfigure(1, weight=1)
        self.set_angles(robot.postures.safe_standby, emit=False)

    def set_angles(self, angles: np.ndarray, emit: bool = True) -> None:
        for var, value in zip(self.vars, angles):
            var.set(float(value))
        self._refresh_labels()
        if emit:
            self.on_change(self.angles())

    def angles(self) -> np.ndarray:
        return np.array([var.get() for var in self.vars], dtype=float)

    def _changed(self, _index: int) -> None:
        self._refresh_labels()
        self.on_change(self.angles())

    def _refresh_labels(self) -> None:
        for label, var in zip(self.value_labels, self.vars):
            label.configure(text=f"{var.get():+.2f}")


class CartesianControls(ttk.LabelFrame):
    def __init__(self, parent, on_solve: Callable[[tuple[float, float, float, float, float, float]], None]) -> None:
        super().__init__(parent, text="Cartesian Control", padding=8)
        self.on_solve = on_solve
        defaults = [0.42, 0.05, 0.32, 0.0, 1.20, 0.0]
        labels = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
        self.vars = [tk.DoubleVar(value=value) for value in defaults]
        for row, (label, var) in enumerate(zip(labels, self.vars)):
            ttk.Label(self, text=label).grid(row=row, column=0, sticky="w")
            ttk.Entry(self, textvariable=var, width=10).grid(row=row, column=1, sticky="ew", padx=4)
        ttk.Button(self, text="Solve IK", command=self._solve).grid(row=len(labels), column=0, columnspan=2, sticky="ew", pady=(6, 0))

    def _solve(self) -> None:
        self.on_solve(tuple(var.get() for var in self.vars))

