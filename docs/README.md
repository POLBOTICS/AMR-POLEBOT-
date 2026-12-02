# AMR-POLEBOT — Engineering Documentation Suite

> **Robotics and Automation Laboratory — Department of Mechatronics Engineering**
> **Politeknik Manufaktur Bandung (POLMAN Bandung)**
> Platform: **ROS 2 Jazzy Jalisco** | **Ubuntu 24.04 LTS** (Native & Distrobox/Podman Container) | **AMR Brain v1.0.0**

Dokumentasi ini dirancang agar pengembang inti, operator lapangan, maupun mahasiswa/peneliti baru dapat langsung memahami arsitektur, mengoperasikan robot fisik maupun simulasi Gazebo, mengetahui persis lokasi file yang boleh/perlu dimodifikasi, serta menambahkan paket algoritma baru secara **modular (model Lego)** tanpa risiko merusak sistem inti (**Core AMR Brain**).

---

## Daftar Dokumen

| No | Dokumen | Isi Utama & Audiens |
|---|---|---|
| **01** | [**01_QUICK_START.md**](01_QUICK_START.md) | **Basic How-To:** Instalasi (Ubuntu native & Fedora container), setup hardware (`amr-hw-setup`), auto-discovery perangkat (`amr-scan-hw`), menjalankan `mode:=hardware` vs `mode:=sim`, operasi Web Dashboard, SLAM, Nav2, dan Safety Supervisor. |
| **02** | [**02_ARCHITECTURE_AND_FLOW.md**](02_ARCHITECTURE_AND_FLOW.md) | **System Architecture & Data Flow:** Diagram alir lengkap (Mermaid) dari layer hardware fisik hingga Web 3D Digital Twin, struktur TF2 Tree, kontrak ROS 2 Topic/Service/Action, dan REST API Backend. |
| **03** | [**03_MODIFICATION_MAP.md**](03_MODIFICATION_MAP.md) | **Where to Modify (Developer Map):** Peta lokasi file yang tepat untuk mengubah kinematika roda, posisi LiDAR/URDF, kecepatan Nav2, Behavior Tree, threshold baterai PZEM-017, Safety Supervisor, UI Web, serta batas tegas **Core vs Modular**. |
| **04** | [**04_HOW_TO_MAKE_A_PLUGIN_PACKAGE.md**](04_HOW_TO_MAKE_A_PLUGIN_PACKAGE.md) | **How to Make a Modular Plugin Package ("Lego Guide"):** Panduan langkah demi langkah bagi rekan tim untuk membuat package ROS 2 terpisah (*Motion Control*, *Path Planning*, *Obstacle Avoidance*, *SLAM Method*) dari template `templates/polebot_plugin_template/` dan mendaftarkannya lewat `plugins.d/*.yaml`. |

Dokumen pendukung lainnya di repositori:
- [**README.md**](../README.md) — Ringkasan repositori utama dan daftar kontributor.
- [**packaging/PACKAGING.md**](../packaging/PACKAGING.md) — Panduan deployment & packaging AMR Brain (Native `.sh`, udev rules, Containerfile/Compose).
- [**templates/polebot_plugin_template/README.md**](../templates/polebot_plugin_template/README.md) — Template starter package ROS 2 siap salin.

---

## Permintaan Dokumen Teknis Hardware & DED Lengkap (CAD 3D, Wiring & Riset)

Sesuai kebijakan keterbukaan dan kerahasiaan dokumen internal institusi, **dokumen desain hardware penuh** seperti:
- *Detail Engineering Design (DED)* & analisis spesifikasi perangkat keras lengkap,
- File CAD 3D mekanikal (STEP / SolidWorks / Assembly gambar kerja),
- Skematik wiring kelistrikan & panel kontrol penuh (*electrical schematic & PLC safety wiring*),
- Laporan pengujian & validasi fisik mendalam,

**tidak disimpan atau diunggah secara publik** ke dalam repositori Git ini.

Bagi mahasiswa Tugas Akhir, peneliti internal, atau mitra riset yang memerlukan dokumen teknis lengkap tersebut untuk keperluan penelitian/pengembangan AMR-POLEBOT, silakan mengajukan permintaan resmi ke kontak resmi **Robotics and Automation Laboratory — POLMAN Bandung** berikut (sesuai daftar resmi pada [`README.md`](../README.md)):

### Kontak Resmi Laboratorium

| Nama | Peran & Bidang | Kontak Resmi |
|---|---|---|
| **Ismail Rokhim, S.T., M.T.** | Kepala Lab. Robotika & Otomasi; Project Director & Sistem Mekatronika | [ismail@ae.polman-bandung.ac.id](mailto:ismail@ae.polman-bandung.ac.id) |
| **Andri Wiyono, M.T.** | Dosen Peneliti — Sistem Kendali, Arsitektur Penggerak & Kinematika | [andri_w@polman-bandung.ac.id](mailto:andri_w@polman-bandung.ac.id) |
| **Dr. Eng. Pipit Anggraeni, S.T., M.T., M.Sc.Eng.** | Dosen Peneliti — Instrumentasi & Pengujian Dinamika Robot | [pipit_anggraeni@polman-bandung.ac.id](mailto:pipit_anggraeni@polman-bandung.ac.id) |
| **Dr. Noval Lilansa, Dipl.Ing., M.T.** | Dosen Peneliti — Embedded Systems, Komunikasi CAN Bus & Manajemen Daya | [noval@polman-bandung.ac.id](mailto:noval@polman-bandung.ac.id) |
| **Adhitya Sumardi Sunarya, S.Si., M.Si.** | Dosen Peneliti — Instrumentasi Robotika, Persepsi Sensor & LiDAR Safety | [adhitya@polman-bandung.ac.id](mailto:adhitya@polman-bandung.ac.id) |
| **Siti Rodiah, M.T.** | Dosen Peneliti — Sistem Cerdas, Path Planning & Lokalisasi | GitHub: [@rdhst](https://github.com/rdhst) |
| **Nur Jamiludin Ramadhan, M.T.** | Dosen Peneliti — Integrasi Sensor, Firmware & Sistem Kendali | GitHub: [@nj-ramadhan](https://github.com/nj-ramadhan) |
| **Wahyu Caesarendra, Ph.D.** | Penasihat Ilmiah — Navigasi Otonom & Sistem Cerdas | GitHub: [@WhyAC](https://github.com/WhyAC) |

**Alamat Laboratorium:**
> Robotics and Automation Laboratory, Jurusan Teknik Otomasi Manufaktur dan Mekatronika
> Politeknik Manufaktur Bandung (POLMAN Bandung)
> Jl. Kanayakan No. 21, Dago, Kec. Coblong, Kota Bandung, Jawa Barat 40135

### Template Email / Surat Permintaan Dokumen Riset

Anda dapat menyalin dan menyesuaikan template berikut untuk mempercepat proses permintaan dokumen ke kontak lab di atas:

```text
Subjek: Permintaan Akses Dokumen Teknis AMR-POLEBOT untuk Keperluan Riset/TA — [Nama Anda / NIM]

Yth. Bapak/Ibu [Nama Dosen / Kepala Lab. Robotika & Otomasi POLMAN Bandung],

Dengan hormat,
Saya [Nama Lengkap] ([NIM / Afiliasi Institusi / Program Studi]) saat ini sedang
melakukan penelitian / Tugas Akhir terkait pengembangan AMR-POLEBOT pada topik:
"[Judul / Fokus Riset, mis. Motion Control / Obstacle Avoidance / SLAM / Desain Mekanikal]".

Sehubungan dengan hal tersebut, saya bermaksud mengajukan permohonan akses dokumen
teknis pendukung (hanya bagian desain & rekayasa) untuk keperluan referensi riset:
[ ] Dokumen Detail Engineering Design (DED) — Bagian Spesifikasi Mekanikal & Elektrikal
[ ] Model CAD 3D / Gambar Kerja Assembly Mekanikal
[ ] Diagram Wiring Panel Kontrol, Daya & Safety Circuit
[ ] Data Kalibrasi / Parameter Pengujian Prototipe Fisik

Dokumen tersebut hanya akan digunakan untuk kepentingan akademik/penelitian di bawah
bimbingan laboratorium dan tidak akan didistribusikan ke publik.

Atas perhatian dan izin Bapak/Ibu, saya ucapkan terima kasih.

Hormat saya,
[Nama Lengkap]
[NIM / Program Studi / Institusi]
[Email / Kontak Akademik]
```
