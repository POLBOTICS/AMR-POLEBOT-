# AMR-POLEBOT Core Brain (`polebot_bringup` v1.0.0) — Packaging & Deployment Guide

Dokumen ini menjelaskan cara memasang dan menjalankan paket **AMR-POLEBOT Core Brain v1.0.0** di Mini-PC robot (**Ubuntu 24.04 LTS native**) maupun di laptop/workstation Linux lain (**Fedora / Arch / Debian via Podman/Docker**).

---

## 1. Struktur Paket Utama (`polebot_bringup` v1.0.0)

`polebot_bringup` bertindak sebagai **metapackage & entry-point utama** yang mengikat seluruh 10 paket subsistem:
- `tongyi_canopen_driver` — Driver motor BLDC CANopen DS402 (SocketCAN 500 kbps, 50 Hz)
- `lsc_ros2_driver` — Driver Autonics LSC 2D LiDAR (dengan patch fix buffer `temp_len[5]`)
- `polebot_sensors` — Konfigurasi LiDAR, kamera, dan driver baterai **Peacefair PZEM-017** (`/battery_state`, `/battery/telemetry`)
- `polebot_description` — Model URDF/Xacro & mesh CAD 3D `.stl`
- `polebot_slam` — SLAM Toolbox (online async mapping)
- `polebot_navigation` — Nav2 stack, AMCL, Costmap Filters (Keepout/Speed), dan Confined-Space BT
- `polebot_control` & `polebot_research_control` — Controller (DWB / PID S-Curve / SMC) & Planner (NavFn / BFS / A*)
- `polebot_web_interface` — Web Command Center 3D Digital Twin (port `5050`), Operator 2D, Mobile Teleop (`8000`), ROSBridge (`9090`)
- `polebot_simulation` — Simulasi Gazebo Harmonic + RViz2
- **`safety_supervisor_node.py`** — Pengawas baterai kritis (debounce 5 detik → zero `/cmd_vel`) & software E-Stop (`/safety/status`, `/safety/estop`, `/safety/estop_trigger`, `/safety/reset`)

---

## 2. Instalasi Cepat (1 Perintah)

Dari root repositori `AMR-POLEBOT-`:

```bash
# Deteksi otomatis OS (Ubuntu 24.04 -> native; Fedora/lainnya -> Container OCI):
./packaging/install.sh

# Atau pilih eksplisit:
./packaging/install.sh --native      # Ubuntu 24.04 Mini-PC robot
./packaging/install.sh --container   # Build image OCI amr-polebot-brain:1.0.0
./packaging/install.sh --udev-only   # Hanya pasang udev rules PZEM-017 & can0
```

---

## 3. Cara Menjalankan Entry Point Tunggal (`polebot_brain.launch.py`)

### A. Native ROS 2 Jazzy (Ubuntu 24.04 / Distrobox)
```bash
source install/setup.bash

# 1. Mode Hardware Fisik (Web Dashboard + PZEM-017 + Safety Supervisor):
ros2 launch polebot_bringup polebot_brain.launch.py mode:=hardware

# 2. Mode Hardware Auto-Boot (langsung menyalakan motor CAN saat boot):
ros2 launch polebot_bringup polebot_brain.launch.py mode:=hardware auto_start_motor:=true

# 3. Mode Simulasi Penuh (Gazebo Harmonic + SLAM + RViz2 + Web Dashboard):
ros2 launch polebot_bringup polebot_brain.launch.py mode:=sim
```

### B. Container Image (Podman / Docker Compose)
```bash
# Hardware Mode:
podman compose -f packaging/compose.yaml up polebot-hardware

# Simulation Mode (GUI):
xhost +local:
podman compose -f packaging/compose.yaml up polebot-sim
```

---

## 4. Safety Supervisor Services & Topics

| Endpoint | Tipe | Fungsi |
|---|---|---|
| `/safety/status` | `std_msgs/msg/String` (JSON, 2 Hz) | Status `OK`, `WARN_LOW_BATTERY`, `CRITICAL_CUTOFF`, atau `ESTOP` beserta tegangan & SoC |
| `/safety/estop` | `std_msgs/msg/Bool` (2 Hz) | `true` saat E-stop atau cutoff baterai kritis aktif |
| `/safety/estop_trigger` | `std_srvs/srv/SetBool` | Aktifkan (`true`) / lepas (`false`) software E-Stop manual |
| `/safety/reset` | `std_srvs/srv/Trigger` | Reset latch cutoff baterai / E-Stop setelah aman/pengisian daya |

Contoh perintah manual:
```bash
# Aktifkan Software E-Stop:
ros2 service call /safety/estop_trigger std_srvs/srv/SetBool "{data: true}"

# Reset setelah aman:
ros2 service call /safety/reset std_srvs/srv/Trigger "{}"
```
