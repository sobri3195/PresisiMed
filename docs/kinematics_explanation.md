# Kinematics Explanation

PresisiMed memakai model Denavit-Hartenberg standar untuk robot arm 7-axis.

## Forward Kinematics

Setiap joint memiliki parameter `a`, `alpha`, `d`, dan `theta_offset`. Transformasi tiap joint dihitung sebagai matriks DH standar, lalu dikalikan berurutan dari base ke end-effector.

Output forward kinematics:

- Transformasi setiap frame joint.
- Posisi end-effector dalam meter.
- Orientasi end-effector dalam roll, pitch, yaw.

## Inverse Kinematics

IK memakai damped least-squares numerik. Solver membandingkan pose target dengan pose saat ini, menghitung Jacobian numerik, lalu memperbarui joint angle secara bertahap dan tetap meng-clamp hasil ke joint limits.

IK ini untuk simulasi edukasi dan prototype. Untuk sistem fisik, solver harus divalidasi terhadap model mekanik, sensor, backlash, compliance, latency, dan safety interlock hardware.

