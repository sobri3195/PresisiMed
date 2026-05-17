"""Tkinter status panel widgets."""

from __future__ import annotations

import tkinter as tk
from tkinter import ttk


class StatusPanel(ttk.Frame):
    def __init__(self, parent) -> None:
        super().__init__(parent, padding=8)
        self.status_var = tk.StringVar(value="SAFE")
        self.ik_var = tk.StringVar(value="IK: idle")
        self.collision_var = tk.StringVar(value="Collision: clear")
        self.pose_var = tk.StringVar(value="EE: x=0.000 y=0.000 z=0.000")
        self.message_var = tk.StringVar(value="PresisiMed simulation ready")

        ttk.Label(self, text="Safety").grid(row=0, column=0, sticky="w")
        self.status_label = ttk.Label(self, textvariable=self.status_var, font=("Segoe UI", 11, "bold"))
        self.status_label.grid(row=0, column=1, sticky="w")
        ttk.Label(self, textvariable=self.ik_var).grid(row=1, column=0, columnspan=2, sticky="w")
        ttk.Label(self, textvariable=self.collision_var).grid(row=2, column=0, columnspan=2, sticky="w")
        ttk.Label(self, textvariable=self.pose_var).grid(row=3, column=0, columnspan=2, sticky="w")
        ttk.Label(self, textvariable=self.message_var, wraplength=320).grid(row=4, column=0, columnspan=2, sticky="w")

    def update_status(self, status: str, pose: tuple[float, float, float], ik: str, collision: str, message: str) -> None:
        self.status_var.set(status)
        self.ik_var.set(f"IK: {ik}")
        self.collision_var.set(f"Collision: {collision}")
        self.pose_var.set(f"EE: x={pose[0]:.3f} y={pose[1]:.3f} z={pose[2]:.3f}")
        self.message_var.set(message)

