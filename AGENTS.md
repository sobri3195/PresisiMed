# AGENTS.md

Panduan agen untuk proyek PresisiMed.

- Jaga semua fitur dalam ranah simulasi, edukasi, riset, dan prototype non-klinis.
- Jangan menambahkan fitur autonomous surgery atau klaim penggunaan langsung pada pasien.
- Setiap command gerakan harus melewati safety layer.
- Pertahankan emergency stop, audit log, joint limits, workspace limits, dan forbidden zone sebagai prioritas.
- Jika menambah modul kontrol, gunakan fail-safe default: command yang tidak valid harus ditolak.
- Dokumentasi harus selalu menyertakan batasan klinis dan kebutuhan validasi profesional.

