"""PresisiMed desktop GUI."""

from __future__ import annotations

import json
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import numpy as np

from src.gui.controls import CartesianControls, JointControls
from src.gui.status_panel import StatusPanel
from src.kinematics.dh_parameters import load_robot_from_config
from src.kinematics.forward_kinematics import forward_kinematics
from src.kinematics.inverse_kinematics import inverse_kinematics, target_transform
from src.safety.audit_logger import AuditLogger
from src.safety.collision_checker import CollisionChecker, load_zones
from src.safety.safety_controller import SafetyController
from src.simulation.robot_model import RobotModel
from src.simulation.simulator import MatplotlibSimulator
from src.trajectory.sample_trajectories import gentle_tool_arc
from src.trajectory.trajectory_planner import TrajectoryPlanner
from src.utils.config_loader import load_yaml


class PresisiMedApp:
    MODES = (
        "Manual Joint Control",
        "Cartesian Control",
        "Pre-Planned Trajectory Mode",
        "Tremor Filtering Simulation",
        "Remote Teleoperation Simulation",
        "Safety Lock Mode",
        "Calibration Mode",
        "Training Mode",
    )

    def __init__(self, project_root: Path) -> None:
        self.project_root = project_root
        self.robot = load_robot_from_config(project_root / "configs" / "robot_config.yaml")
        safety_config = load_yaml(project_root / "configs" / "safety_zones.yaml")
        spheres, boxes = load_zones(safety_config)
        self.audit_logger = AuditLogger(project_root / "logs" / "audit.log")
        self.safety = SafetyController(
            robot=self.robot,
            collision_checker=CollisionChecker(spheres, boxes),
            audit_logger=self.audit_logger,
            workspace_min=safety_config["workspace"]["min"],
            workspace_max=safety_config["workspace"]["max"],
        )
        self.planner = TrajectoryPlanner(self.robot, self.safety)
        self.current_angles = self.robot.postures.safe_standby.copy()
        self.current_trajectory: np.ndarray | None = None
        self.trajectory_index = 0
        self.trajectory_running = False

        self.root = tk.Tk()
        self.root.title("PresisiMed - 7-Axis Surgical Robotics Simulation Platform")
        self.root.geometry("1180x760")
        self.root.protocol("WM_DELETE_WINDOW", self.root.destroy)

        self.mode_var = tk.StringVar(value=self.MODES[0])
        self.deadman_var = tk.BooleanVar(value=True)
        self.ik_status = "idle"
        self.collision_status = "clear"
        self.last_message = "Simulation only: not for clinical use"

        self._build_ui()
        self._apply_angles(self.current_angles, source="startup")

    def run(self) -> None:
        self.root.mainloop()

    def _build_ui(self) -> None:
        container = ttk.Frame(self.root, padding=8)
        container.pack(fill="both", expand=True)
        left = ttk.Frame(container)
        left.pack(side="left", fill="y")
        center = ttk.Frame(container)
        center.pack(side="left", fill="both", expand=True, padx=8)
        right = ttk.Frame(container)
        right.pack(side="right", fill="y")

        ttk.Label(left, text="PresisiMed", font=("Segoe UI", 18, "bold")).pack(anchor="w")
        ttk.Label(left, text="Non-clinical simulation prototype").pack(anchor="w", pady=(0, 8))
        ttk.Combobox(left, textvariable=self.mode_var, values=self.MODES, state="readonly", width=32).pack(fill="x", pady=(0, 8))

        self.joint_controls = JointControls(left, self.robot, self._apply_angles)
        self.joint_controls.pack(fill="x")
        self.cartesian_controls = CartesianControls(left, self._solve_cartesian)
        self.cartesian_controls.pack(fill="x", pady=(8, 0))

        actions = ttk.LabelFrame(right, text="Safety and Trajectory", padding=8)
        actions.pack(fill="x")
        ttk.Checkbutton(actions, text="Dead-man switch", variable=self.deadman_var, command=self._toggle_deadman).pack(fill="x")
        ttk.Button(actions, text="Emergency Stop", command=self._emergency_stop).pack(fill="x", pady=2)
        ttk.Button(actions, text="Reset E-Stop", command=self._reset_estop).pack(fill="x", pady=2)
        ttk.Button(actions, text="Home Position", command=lambda: self._set_posture(self.robot.postures.home, "home")).pack(fill="x", pady=2)
        ttk.Button(actions, text="Reset Position", command=lambda: self._set_posture(self.robot.postures.safe_standby, "safe_standby")).pack(fill="x", pady=2)
        ttk.Button(actions, text="Calibration", command=lambda: self._set_posture(self.robot.postures.calibration, "calibration")).pack(fill="x", pady=2)
        ttk.Button(actions, text="Save Pose", command=self._save_pose).pack(fill="x", pady=2)
        ttk.Button(actions, text="Load Pose", command=self._load_pose).pack(fill="x", pady=2)
        ttk.Button(actions, text="Run Trajectory", command=self._run_sample_trajectory).pack(fill="x", pady=(10, 2))
        ttk.Button(actions, text="Pause Trajectory", command=self._pause_trajectory).pack(fill="x", pady=2)
        ttk.Button(actions, text="Stop Trajectory", command=self._stop_trajectory).pack(fill="x", pady=2)

        self.status_panel = StatusPanel(right)
        self.status_panel.pack(fill="x", pady=8)

        disclaimer = ttk.Label(
            right,
            text="Disclaimer: PresisiMed is for simulation, education, research, and non-clinical prototyping only.",
            wraplength=310,
            foreground="#7a1f1f",
        )
        disclaimer.pack(fill="x", pady=8)

        self.simulator = MatplotlibSimulator(RobotModel(self.robot))
        figure = self.simulator.create_figure()
        if figure is not None:
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

            self.canvas = FigureCanvasTkAgg(figure, master=center)
            self.canvas.get_tk_widget().pack(fill="both", expand=True)
        else:
            ttk.Label(center, text="Matplotlib unavailable. Install requirements.txt to enable 3D view.").pack(expand=True)

    def _apply_angles(self, angles: np.ndarray, source: str = "joint_slider") -> None:
        decision = self.safety.validate_joint_command(angles, source=source)
        if decision.accepted:
            self.current_angles = decision.command.copy()
            self.joint_controls.set_angles(self.current_angles, emit=False)
            self.collision_status = "warning" if decision.collision_report and decision.collision_report.warning else "clear"
        else:
            self.collision_status = "blocked"
        self.last_message = "; ".join(decision.messages)
        self._refresh_view()

    def _refresh_view(self) -> None:
        fk = forward_kinematics(self.current_angles, self.robot)
        pose = tuple(float(v) for v in fk.position)
        self.status_panel.update_status(
            self.safety.status.value,
            pose,
            self.ik_status,
            self.collision_status,
            self.last_message,
        )
        self.simulator.update(self.current_angles, self.safety.status.value, [self.last_message])

    def _solve_cartesian(self, values: tuple[float, float, float, float, float, float]) -> None:
        target = target_transform(*values)
        result = inverse_kinematics(target, self.current_angles, self.robot)
        self.ik_status = f"{'ok' if result.success else 'failed'} error={result.error_norm:.4f}"
        self._apply_angles(result.joint_angles, source="cartesian_ik")

    def _toggle_deadman(self) -> None:
        self.safety.set_deadman(self.deadman_var.get())
        self._refresh_view()

    def _emergency_stop(self) -> None:
        self.safety.emergency_stop()
        self.trajectory_running = False
        self.last_message = "Emergency stop active. Motion commands are locked."
        self._refresh_view()

    def _reset_estop(self) -> None:
        self.safety.reset_emergency_stop()
        self.last_message = "Emergency stop reset for simulation."
        self._refresh_view()

    def _set_posture(self, posture: np.ndarray, source: str) -> None:
        self._apply_angles(posture, source=source)

    def _save_pose(self) -> None:
        path = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("JSON pose", "*.json")])
        if not path:
            return
        payload = {"joint_angles": self.current_angles.tolist(), "notice": "Non-clinical PresisiMed simulation pose"}
        Path(path).write_text(json.dumps(payload, indent=2), encoding="utf-8")
        self.audit_logger.record("save_pose", {"path": path})

    def _load_pose(self) -> None:
        path = filedialog.askopenfilename(filetypes=[("JSON pose", "*.json")])
        if not path:
            return
        try:
            payload = json.loads(Path(path).read_text(encoding="utf-8"))
            self._apply_angles(np.asarray(payload["joint_angles"], dtype=float), source="load_pose")
        except Exception as exc:
            messagebox.showerror("Load pose failed", str(exc))

    def _run_sample_trajectory(self) -> None:
        start, goal = gentle_tool_arc(self.robot)
        plan = self.planner.plan_joint_trajectory(start, goal, duration=5.0, steps=120)
        self.last_message = "; ".join(plan.messages[-3:])
        if not plan.accepted:
            self._refresh_view()
            return
        self.current_trajectory = plan.points
        cartesian_points = np.array([forward_kinematics(point, self.robot).position for point in plan.points])
        self.simulator.set_trajectory(cartesian_points)
        self.trajectory_index = 0
        self.trajectory_running = True
        self._advance_trajectory()

    def _advance_trajectory(self) -> None:
        if not self.trajectory_running or self.current_trajectory is None:
            return
        if self.trajectory_index >= len(self.current_trajectory):
            self.trajectory_running = False
            self.last_message = "Trajectory complete"
            self._refresh_view()
            return
        self._apply_angles(self.current_trajectory[self.trajectory_index], source="trajectory_runtime")
        self.trajectory_index += 1
        self.root.after(45, self._advance_trajectory)

    def _pause_trajectory(self) -> None:
        self.trajectory_running = False
        self.last_message = "Trajectory paused"
        self._refresh_view()

    def _stop_trajectory(self) -> None:
        self.trajectory_running = False
        self.current_trajectory = None
        self.simulator.set_trajectory(None)
        self.last_message = "Trajectory stopped"
        self._refresh_view()

