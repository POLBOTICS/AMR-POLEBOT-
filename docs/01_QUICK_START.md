# 01 — Quick Start & Basic How-To Guide

Panduan praktis langkah demi langkah untuk menginstal, memeriksa perangkat keras secara otomatis, dan mengoperasikan **AMR-POLEBOT** baik di **Robot Fisik (`mode:=hardware`)** maupun di **Simulasi Gazebo (`mode:=sim`)**.

---

## 1. Instalasi Lingkungan Kerja

### Opsi A — Native Ubuntu 24.04 LTS + ROS 2 Jazzy (Mini PC Robot / Laptop Ubuntu)
Gunakan skrip installer otomatis yang sudah disediakan di `packaging/`:
```bash
cd AMR-POLEBOT-
./packaging/install.sh
```
Skrip ini secara otomatis memasang dependensi ROS 2 Jazzy + Nav2 + SLAM Toolbox + ROSBridge, aturan `udev` untuk SocketCAN (`can0`) & PZEM-017 (`/dev/pzem017`), serta melakukan `colcon build --symlink-install` pada seluruh 11 paket inti.

### Opsi B — Host Linux Non-Ubuntu (Fedora Workstation + Distrobox GPU Container)
Pada host Fedora (dengan kontainer `amr-polebot-gpu` yang sudah disetup), seluruh perintah sudah tersedia sebagai shortcut global:
- `amr-hw-setup` — Inisialisasi `udev`, `can0` @ 500 kbps, cek Ethernet LiDAR, & tes PZEM-017.
- `amr-scan-hw` — Pemindaian otomatis (auto-discovery) seluruh perangkat keras yang terhubung.
- `amr-hardware` — Menjalankan Web Command Center + PZEM-017 + Hardware Discovery + Safety Supervisor.
- `amr-sim` — Menjalankan Simulasi Gazebo Harmonic + SLAM + RViz2 + Web Command Center.
- `amr-shell` — Masuk ke shell ROS 2 Jazzy di dalam kontainer `amr-polebot-gpu`.

---

## 2. Auto-Discovery Perangkat Keras (Cek Koneksi Robot Fisik)

Sebelum menjalankan robot fisik, jalankan pemindaian perangkat keras otomatis agar Anda langsung mengetahui perangkat mana yang sudah terhubung dan siap pakai:

```bash
# Dari host Fedora:
amr-scan-hw

# Atau dari dalam ROS 2 shell (Ubuntu native / kontainer):
ros2 run polebot_bringup hardware_discovery_node.py --once

# Format JSON (untuk integrasi script/monitoring):
ros2 run polebot_bringup hardware_discovery_node.py --once --json
```

**Apa saja yang dipindai otomatis oleh `hardware_discovery_node.py`?**
1. **Motor Driver (SocketCAN):** Mendeteksi interface `can0`/`can1`, status link (`UP`/`DOWN`), bitrate (`500000` bps), dan respons node CANopen TongYi (Node ID `10` kanan & `11` kiri).
2. **2D LiDAR (Autonics LSC):** Mendeteksi NIC Ethernet aktif (subnet `192.168.0.x`), tes ICMP ping ke `192.168.0.1`, dan tes konektivitas port TCP `8000`.
3. **Battery Monitor (Peacefair PZEM-017):** Mendeteksi port `/dev/pzem017` atau `/dev/ttyUSB*` (CH340 `1a86:7523`), hak akses baca/tulis, serta pembacaan Modbus-RTU (`9600 8N2`, addr `0x01`) untuk Tegangan (V), Arus (A), dan Daya (W).
4. **3D / RGB Camera:** Mendeteksi kamera Intel RealSense D435 (USB `8086:*`) dan perangkat V4L2 (`/dev/video*`).
5. **Low-Level MCU:** Mendeteksi mikrokontroler USB CDC (`/dev/ttyACM*`, mis. Teensy 3.2/4.x) apabila terpasang.

Saat sistem berjalan dalam mode ROS 2, hasil scan juga tersedia secara berkala di:
- **ROS 2 Topic:** `/hardware/status` (`std_msgs/String`, format JSON, setiap 10 detik)
- **ROS 2 Service:** `ros2 service call /hardware/rescan std_srvs/srv/Trigger "{}"`
- **REST API:** `GET http://localhost:5050/api/hardware/devices` (tambahkan `?rescan=1` untuk pindai ulang segera)

> **Catatan:** Jika `can0` masih `DOWN` atau `/dev/pzem017` belum muncul, jalankan `amr-hw-setup` (atau `sudo ip link set can0 up type can bitrate 500000`).

---

## 3. Menjalankan AMR Brain (Satu Perintah Terpadu)

`polebot_bringup` menyediakan satu titik masuk utama: **`polebot_brain.launch.py`**.

### Mode 1: Robot Fisik (`mode:=hardware`)
```bash
ros2 launch polebot_bringup polebot_brain.launch.py mode:=hardware
```
Komponen yang aktif otomatis:
- Web Command Center (`http://localhost:5050`) + Mobile Teleop (`http://localhost:8000`) + ROSBridge (`ws://localhost:9090`)
- Battery Monitor Node PZEM-017 (`/battery_state` & `/battery/telemetry`)
- Hardware Auto-Discovery Node (`/hardware/status`)
- Safety Supervisor Node (`/safety/status`, `/safety/estop`, `/safety/reset`)

*(Opsional: tambahkan `auto_start_motor:=true` jika ingin motor driver TongYi langsung aktif saat boot tanpa klik tombol di dashboard.)*

### Mode 2: Simulasi Gazebo (`mode:=sim`)
```bash
ros2 launch polebot_bringup polebot_brain.launch.py mode:=sim
```
Komponen yang aktif otomatis:
- Gazebo Harmonic Warehouse World + Model Robot POLEBOT + LiDAR 2D virtual
- SLAM Toolbox + RViz2 (`launch_rviz:=false` untuk mode headless)
- Web Command Center dengan `POLEBOT_SIM_MODE=1` (seluruh tombol SLAM/Nav2/Plugin otomatis memakai `use_sim_time:=true`)

---

## 4. Mengoperasikan Web Command Center

Buka browser ke **`http://localhost:5050`** (atau `http://<IP-ROBOT>:5050` dari perangkat lain dalam Wi-Fi/LAN yang sama).

1. **Login Mode:**
   - **Engineer Mode:** Akses penuh (Start Motor, SLAM, Nav2, Zone Editor, Switch Controller/Planner, Telemetry).
   - **Operator Mode (`/user.html`):** Antarmuka disederhanakan untuk eksekusi misi harian & monitoring baterai.
2. **Urutan Operasi Dasar (Mapping / SLAM):**
   - Klik **Start Motor** (mode fisik) → pastikan status motor hijau.
   - Klik **Start SLAM** → gerakkan robot perlahan via joystick (`http://<IP-ROBOT>:8000`) atau keyboard teleop.
   - Setelah peta ruangan terbentuk, masukkan nama peta lalu klik **Save Map**.
3. **Urutan Operasi Dasar (Autonomous Navigation / Nav2):**
   - Matikan SLAM terlebih dahulu (agar tidak berebut transform `map -> odom` dengan AMCL).
   - Pilih file peta (`.yaml`), klik **Load Map & Start Nav2**.
   - Lakukan **2D Pose Estimate** di viewport 3D jika posisi awal robot belum sesuai.
   - Beri target tunggal (**Nav2 Goal**) atau jalur berurutan (**Waypoint Route**).

---

## 5. Safety Supervisor & Emergency Recovery

Node `safety_supervisor_node.py` memantau tegangan baterai dan perintah E-Stop secara terus-menerus:
- **Warning (`WARN_LOW_BATTERY`):** Tegangan `< 46.8 V` (untuk pack 48V VRLA 4×12V). Robot tetap berjalan namun memberi peringatan di `/safety/status`.
- **Critical Cutoff (`CRITICAL_CUTOFF`):** Tegangan `< 45.2 V` selama `≥ 5 detik` berturut-turut → node mengaktifkan latch `/safety/estop = True` dan mempublikasikan `/cmd_vel = 0` untuk menghentikan motor secara aman.
- **Manual E-Stop & Reset via CLI:**
  ```bash
  # Aktifkan E-Stop perangkat lunak:
  ros2 service call /safety/estop_trigger std_srvs/srv/SetBool "{data: true}"

  # Reset E-Stop setelah baterai diisi / situasi aman:
  ros2 service call /safety/reset std_srvs/srv/Trigger "{}"
  ```
- **Darurat Plugin Algoritma:** Jika sedang menguji algoritma baru dan robot berperilaku tidak normal, kembalikan seketika ke **Core Standard OK**:
  ```bash
  ros2 run polebot_bringup plugin_manager.py reset
  # atau via REST API:
  curl -X POST http://localhost:5050/api/plugins/reset
  ```
