# Safety Protocol

Safety layer PresisiMed bersifat fail-safe untuk simulasi non-klinis.

## Status

- `SAFE`: command valid dan tidak dekat forbidden zone.
- `WARNING`: command diterima tetapi dekat area sensitif.
- `LOCKED`: command ditolak karena batas joint, workspace, collision, atau dead-man switch.
- `EMERGENCY_STOP`: semua command motion ditolak sampai reset simulasi dilakukan.

## Mekanisme

- Emergency stop tersedia di GUI.
- Software joint limits dikonfigurasi di `configs/robot_config.yaml`.
- Workspace limits dikonfigurasi di `configs/safety_zones.yaml`.
- Forbidden zone menggunakan sphere dan box sederhana.
- Collision warning muncul saat link atau end-effector mendekati forbidden zone.
- Dead-man switch harus aktif agar command diterima.
- Audit log disimpan ke `logs/audit.log`.
- Trajectory planner memvalidasi setiap titik lintasan sebelum runtime.

## Prinsip

Default sistem adalah menolak command yang tidak jelas, di luar batas, atau berisiko. Prototype ini tidak menggantikan safety engineering, risk management, atau validasi alat kesehatan.

