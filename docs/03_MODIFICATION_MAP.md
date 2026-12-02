# 03 — Where to Modify (Developer Map & Safety Boundaries)

Dokumen ini adalah peta cepat bagi pengembang dan peneliti untuk mengetahui **file mana yang harus disentuh** untuk setiap kebutuhan penyesuaian, sekaligus memisahkan secara tegas antara **Core Protected Zone** (tidak boleh dirusak oleh eksperimen) dan **Modular Extension Zone** (bebas untuk penambahan algoritma baru).

---

## 1. Batas Wilayah Kerja: Core vs Modular ("Lego Boundary")

```mermaid
flowchart LR
    subgraph EXT["MODULAR EXTENSION ZONE (Bebas Tambah / Uji)"]
        E1["src/<your_pkg_name>/\n(Paket ROS 2 baru dari template)"]
        E2["src/polebot_bringup/config/plugins.d/*.yaml\n(File manifest drop-in plugin)"]
        E3["maps/*.yaml & *.pgm\n(Peta ruangan & zona virtual baru)"]
    end

    subgraph TUNE["TUNING & PARAMETER ZONE (Ubah via YAML saja)"]
        T1["tongyi_canopen_params.yaml"]
        T2["nav2_params.yaml"]
        T3["pzem017_params.yaml & safety_supervisor_params.yaml"]
        T4["lsc_lidar_params.yaml & slam_toolbox_params.yaml"]
    end

    subgraph CORE["CORE PROTECTED ZONE (Jangan Ubah untuk Eksperimen)"]
        C1["polebot_brain.launch.py"]
        C2["safety_supervisor_node.py & hardware_discovery_node.py"]
        C3["plugin_manager.py & plugins_registry.yaml"]
        C4["tongyi_canopen_driver/ & lsc_ros2_driver/"]
        C5["web_backend.py & NavDashboard/"]
    end

    EXT -->|"Plug-in via Topic & YAML"| CORE
    TUNE -->|"Parameter Config"| CORE
```

> **Prinsip Utama:** Jika Anda atau rekan tim ingin menguji metode baru (*Motion Control*, *Path Planning*, *Obstacle Avoidance*, atau *SLAM*), **jangan mengubah file di Core Protected Zone**. Buatlah package ROS 2 baru di `src/` lalu daftarkan lewat satu file `.yaml` di `src/polebot_bringup/config/plugins.d/`.

---

## 2. Peta Lokasi Modifikasi Berdasarkan Kebutuhan

| Kebutuhan Modifikasi | File yang Dimodifikasi | Parameter / Bagian Kunci | Perlu `colcon build`? |
|---|---|---|---|
| **Kalibrasi roda & motor TongYi** (diameter roda, jarak roda, gear ratio, Node ID CAN, RPM maks) | `src/polebot_bringup/config/tongyi_canopen_params.yaml` | `wheel_radius`, `wheel_base`, `gear_ratio`, `left_node_id`, `right_node_id`, `max_motor_rpm`, `control_hz` | Tidak (symlink-install) |
| **Bentuk fisik robot, posisi LiDAR, & model 3D STL** | `src/polebot_description/urdf/polebot.urdf.xacro`<br>`src/polebot_description/urdf/polebot_base.xacro`<br>`src/polebot_description/urdf/polebot.gazebo.xacro` | Offset translasi/rotasi `base_link -> laser`, dimensi sasis, sudut scan simulasi | Tidak (symlink-install) |
| **IP, port, atau sudut crop LiDAR Autonics LSC** | `src/polebot_sensors/config/lsc_lidar_params.yaml` | `addr` (`192.168.0.1`), `port` (`8000`), `angle_min`, `angle_max`, `frame_id` (`laser`) | Tidak |
| **Sensor baterai PZEM-017** (port serial, kapasitas shunt, kurva voltase 48V/24V) | `src/polebot_sensors/config/pzem017_params.yaml` | `port` (`/dev/pzem017`), `baudrate` (`9600`), `slave_addr` (`1`), `voltage_full`, `voltage_empty` | Tidak |
| **Ambang proteksi cutoff baterai & E-stop** | `src/polebot_bringup/config/safety_supervisor_params.yaml` | `warn_voltage_v` (`46.8`), `cutoff_voltage_v` (`45.2`), `cutoff_hold_sec` (`5.0`), `enable_battery_cutoff` | Tidak |
| **Kecepatan Nav2, toleransi goal, radius inflasi costmap, parameter AMCL** | `src/polebot_navigation/config/nav2_params.yaml` | `max_vel_x`, `max_vel_theta`, `acc_lim_x`, `xy_goal_tolerance`, `inflation_radius`, `min_particles` / `max_particles` | Tidak |
| **Perilaku pemulihan saat terhalang obstacle (Behavior Tree)** | `src/polebot_navigation/behavior_trees/polebot_obstacle_stop_and_backup.xml` | Urutan `Wait`, `BackUp`, `ClearEntireCostmap`, terminasi goal | Tidak |
| **Parameter SLAM Toolbox** (resolusi peta, loop closure, jarak gerak minimum) | `src/polebot_slam/config/slam_toolbox_params.yaml` | `resolution` (`0.05`), `max_laser_range`, `minimum_travel_distance`, `do_loop_closing` | Tidak |
| **Menambah algoritma eksperimen baru (Lego Plugin)** | Buat paket baru di `src/<nama_paket>/`<br>Tambah manifest di `src/polebot_bringup/config/plugins.d/<metode>.yaml` | `id`, `category`, `package`, `launch_file`, `launch_args` | Ya (`--packages-select <nama_paket>`) |
| **Menambah/mengedit metode bawaan PID S-Curve / SMC / BFS / A\*** | `src/polebot_research_control/polebot_research_control/` | Folder `pid/`, `smc/`, `path_planning/` + `launch/research_control.launch.py` | Tidak (Python symlink) |
| **Tampilan UI Dashboard Engineer / Operator** | `src/polebot_web_interface/www/NavDashboard/` (`index.html`, `app.js`, `workspace.js`, `user.html`, `user.js`, `styles.css`) | Served langsung dari direktori `src/` (cukup refresh browser!) | Tidak |
| **Endpoint REST API Backend** | `src/polebot_web_interface/polebot_web_interface/web_backend.py` | `do_GET`, `do_POST`, integrasi `plugin_manager` & `/hardware/status` | Tidak (Python symlink) |
| **Driver C++ Motor / LiDAR** | `src/tongyi_canopen_driver/`<br>`src/lsc_ros2_driver/` | Kode sumber C++ (`*.cpp`, `*.hpp`) | **Ya** (`colcon build --packages-select <pkg>`) |
| **Aturan udev Linux (CAN0 & PZEM-017)** | `packaging/udev/99-polebot-hardware.rules` | Symlink `/dev/pzem017` & auto-UP `can0` @ 500 kbps | Pasang ke `/etc/udev/rules.d/` |

---

## 3. Daftar 11 Paket ROS 2 di Workspace

| No | Nama Paket | Tipe | Fungsi Utama |
|---|---|---|---|
| 1 | `polebot_bringup` | `ament_cmake` | **Otak & Entrypoint Utama** (`polebot_brain.launch.py`, `safety_supervisor`, `hardware_discovery`, `plugin_manager`) |
| 2 | `polebot_description` | `ament_cmake` | Model URDF/Xacro & mesh 3D STL robot |
| 3 | `polebot_sensors` | `ament_cmake` | Launch & konfigurasi LiDAR Autonics LSC + Baterai PZEM-017 |
| 4 | `polebot_slam` | `ament_cmake` | Konfigurasi & launch SLAM Toolbox 2D |
| 5 | `polebot_navigation` | `ament_cmake` | Konfigurasi Nav2, AMCL, Costmap Filters (Keepout/Speed), Behavior Trees |
| 6 | `polebot_web_interface` | `ament_python` | Web Command Center 3D (`:5050`), REST API, & ROSBridge integration |
| 7 | `polebot_web_teleop` | `ament_python` | Mobile Joystick Teleop ringan (`:8000`) |
| 8 | `polebot_research_control` | `ament_python` | Algoritma riset terisolasi bawaan (PID S-Curve, SMC Alipour, BFS, A\* Euclidean) |
| 9 | `polebot_simulation` | `ament_cmake` | Dunia Gazebo Harmonic Warehouse + Bridge + Sim Launch |
| 10 | `tongyi_canopen_driver` | `ament_cmake` (C++) | Driver SocketCAN CANopen CiA 402 untuk motor TongYi BLDC |
| 11 | `lsc_ros2_driver` | `ament_cmake` (C++) | Driver Ethernet TCP/UDP untuk 2D LiDAR Autonics LSC (sudah dipatch fix `temp_len[5]`) |
