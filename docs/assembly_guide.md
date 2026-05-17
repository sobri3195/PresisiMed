# Assembly Guide

Dokumen ini menjelaskan konsep assembly prototype non-klinis PresisiMed. File CAD di `cad/` adalah placeholder geometri sederhana dan belum tervalidasi untuk manufaktur atau penggunaan klinis.

## Struktur Konsep

1. Base plate.
2. Joint 1 rotary base.
3. Shoulder link.
4. Upper arm link.
5. Elbow module.
6. Forearm link.
7. Wrist yaw, pitch, dan roll.
8. Simulated surgical tool holder.

## Komponen Mekanik Rekomendasi

- Motor: BLDC servo atau stepper closed-loop ukuran kecil-menengah untuk prototype benchtop.
- Encoder: absolute magnetic encoder 12-16 bit per joint untuk simulasi hardware.
- Gearbox: harmonic drive atau cycloidal gearbox low-backlash untuk joint presisi.
- Bearing: crossed roller bearing untuk joint utama, angular contact bearing untuk wrist.
- Material prototype: aluminium 6061, PETG/nylon carbon fiber untuk mockup, stainless steel hanya untuk komponen non-kontak demonstrasi.
- Fastener: M3/M4 cap screw dengan thread insert untuk part cetak 3D.

## Bill of Materials Ringkas

| Item | Qty | Catatan |
| --- | ---: | --- |
| Base plate placeholder | 1 | STL/STEP konseptual |
| Link module placeholder | 7 | Panjang disesuaikan DH |
| Servo/actuator prototype | 7 | Non-klinis |
| Encoder prototype | 7 | Simulasi feedback |
| Gearbox low-backlash | 7 | Perlu sizing torsi |
| Bearing set | 7 | Perlu validasi beban |
| End-effector mount | 1 | Tool holder simulasi |
| Controller PC | 1 | Menjalankan PresisiMed |

## Catatan Validasi

Sebelum dibuat fisik, semua part harus melewati analisis beban, toleransi, stiffness, thermal behavior, electrical safety, software safety, dan hazard analysis oleh engineer profesional.

