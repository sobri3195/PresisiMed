# Usage Guide

## Install

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

## Run

```powershell
python src/main.py
```

## Workflow

1. Pastikan dead-man switch aktif.
2. Gunakan slider joint untuk Manual Joint Control.
3. Masukkan X, Y, Z, roll, pitch, yaw lalu tekan `Solve IK` untuk Cartesian Control.
4. Tekan `Run Trajectory` untuk sample lintasan edukasi.
5. Gunakan `Emergency Stop` untuk mengunci semua motion command.
6. Gunakan `Reset E-Stop` hanya untuk melanjutkan simulasi.

## Membuat Trajectory Baru

Tambahkan fungsi di `src/trajectory/sample_trajectories.py` yang mengembalikan `(start, goal)`, lalu rencanakan dengan `TrajectoryPlanner.plan_joint_trajectory`.

## Testing

```powershell
pytest
```

