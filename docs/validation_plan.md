# Validation Plan

Validation plan ini hanya untuk prototype simulasi non-klinis.

## Software Checks

- Unit test forward kinematics menghasilkan transformasi valid.
- IK target sederhana harus menurunkan error pose.
- Safety controller harus menolak joint di luar limit.
- Emergency stop harus menolak motion command.
- Trajectory planner harus menolak lintasan yang melanggar velocity atau safety zone.

## Simulation Checks

- GUI dapat dibuka tanpa crash.
- Slider joint memperbarui visualisasi dan status pose.
- Cartesian control menampilkan status IK.
- Forbidden zone memicu warning atau locked status.
- Audit log bertambah saat command dikirim.

## Hardware Prototype Checks

Jika sistem dikembangkan menjadi hardware benchtop, perlu validasi tambahan: encoder calibration, torque limit, hard stop mekanik, e-stop hardware, latency measurement, power fault behavior, fixture safety, dan independent safety monitor.

## Non-Clinical Boundary

Tidak ada tahap validation plan ini yang membuktikan kesiapan klinis. Penggunaan klinis membutuhkan proses regulatori dan quality system lengkap.

