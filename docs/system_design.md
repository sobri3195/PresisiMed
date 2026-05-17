# System Design

PresisiMed disusun sebagai aplikasi simulasi desktop Python yang memisahkan kinematika, safety, trajectory, simulasi 3D, GUI, konfigurasi, CAD placeholder, dan dokumentasi.

## Arsitektur

```mermaid
flowchart LR
    GUI["GUI Tkinter"] --> Safety["Safety Controller"]
    GUI --> IK["Inverse Kinematics"]
    IK --> FK["Forward Kinematics"]
    Safety --> Collision["Collision Checker"]
    Safety --> Audit["Audit Log"]
    Trajectory["Trajectory Planner"] --> Safety
    FK --> Simulation["3D Simulation"]
    Config["YAML Config"] --> GUI
    Config --> Safety
    Config --> FK
```

## Modul

- `src/kinematics`: DH parameters, forward kinematics, inverse kinematics.
- `src/safety`: emergency stop, dead-man switch, command validation, collision check, audit log.
- `src/trajectory`: smootherstep joint interpolation dan validation pipeline.
- `src/simulation`: robot visual state, environment simulasi, 3D Matplotlib view.
- `src/gui`: kontrol desktop untuk mode operasi simulasi.

## Mode Operasi

PresisiMed menyediakan Manual Joint Control, Cartesian Control, Pre-Planned Trajectory Mode, Tremor Filtering Simulation, Remote Teleoperation Simulation, Safety Lock Mode, Calibration Mode, dan Training Mode. Pada prototype awal ini mode dipilih dari GUI dan semua motion command tetap melewati safety layer.

