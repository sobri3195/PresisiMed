# PresisiMed

**Tagline:** 7-Axis Surgical Robotics Simulation Platform

PresisiMed adalah platform simulasi robot arm 7-axis untuk riset, edukasi, dan pengembangan prototype robotik bedah presisi **non-klinis**. Sistem ini mensimulasikan forward kinematics, inverse kinematics, safety zone, forbidden zone, collision warning, trajectory planning, emergency stop, dan GUI desktop.

## Batasan Klinis

PresisiMed **bukan medical device siap pakai**, bukan sistem autonomous surgery, dan tidak boleh digunakan langsung pada pasien. Penggunaan klinis membutuhkan validasi engineering, uji keselamatan, manajemen risiko, sertifikasi alat kesehatan yang berlaku, serta pengawasan tenaga medis dan engineer profesional.

## Fitur Utama

- Robot arm simulasi 7-axis dengan Denavit-Hartenberg parameters.
- Forward kinematics dan inverse kinematics numerik.
- Limit joint, velocity, acceleration, jerk, workspace, safety zone, dan forbidden zone.
- GUI desktop dengan slider joint, kontrol Cartesian, emergency stop, save/load pose, trajectory run/pause/stop.
- Simulasi 3D berbasis Matplotlib dengan fallback console-safe.
- Audit log semua command keselamatan.
- CAD placeholder STL/STEP untuk prototype non-klinis.
- Dokumentasi teknis, assembly guide, validation plan, dan disclaimer klinis.

## Instalasi

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

## Menjalankan GUI Simulasi

```powershell
python src/main.py
```

## Menjalankan Test

```powershell
pytest
```

## Author

**Lettu Kes dr. Muhammad Sobri Maulana, S.Kom, CEH, OSCP, OSCE**

- GitHub: [github.com/sobri3195](https://github.com/sobri3195)
- Email: [muhammadsobrimaulana31@gmail.com](mailto:muhammadsobrimaulana31@gmail.com)
- Website: [muhammadsobrimaulana.netlify.app](https://muhammadsobrimaulana.netlify.app)
- Website alternatif: [muhammad-sobri-maulana-kvr6a.sevalla.page](https://muhammad-sobri-maulana-kvr6a.sevalla.page/)
- YouTube: [Muhammad Sobri Maulana](https://www.youtube.com/@muhammadsobrimaulana6013)
- Telegram: [winlin_exploit](https://t.me/winlin_exploit)
- TikTok: [@dr.sobri](https://www.tiktok.com/@dr.sobri)
- Grup WhatsApp: [PresisiMed / Komunitas](https://chat.whatsapp.com/B8nwRZOBMo64GjTwdXV8Bl)
- Gumroad: [maulanasobri.gumroad.com](https://maulanasobri.gumroad.com/)
- Toko Online Sobri: [Pegasus Shop](https://pegasus-shop.netlify.app)

## Donasi dan Dukungan

Dukung pengembangan karya edukasi, riset, dan prototype non-klinis:

- Lynk: [lynk.id/muhsobrimaulana](https://lynk.id/muhsobrimaulana)
- Trakteer: [trakteer.id/g9mkave5gauns962u07t](https://trakteer.id/g9mkave5gauns962u07t)
- KaryaKarsa: [karyakarsa.com/muhammadsobrimaulana](https://karyakarsa.com/muhammadsobrimaulana)
- Nyawer: [nyawer.co/MuhammadSobriMaulana](https://nyawer.co/MuhammadSobriMaulana)

## Struktur

Lihat folder `docs/` untuk desain sistem, protokol keselamatan, kinematika, assembly, validasi, dan disclaimer klinis. File CAD di `cad/` adalah placeholder geometri sederhana untuk komunikasi konsep, bukan file manufaktur tervalidasi.
