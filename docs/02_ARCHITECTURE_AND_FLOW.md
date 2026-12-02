# 02 — System Architecture & Data Flow Structure

Dokumen ini menjelaskan struktur arsitektur menyeluruh **AMR-POLEBOT**, aliran data antar-layer (*Hardware → Driver → Persepsi/Navigasi → Slot Plugin Modular → Safety → Web UI*), struktur **TF2 Tree**, serta kontrak antarmuka ROS 2 dan REST API.

---

## 1. Arsitektur Tingkat Tinggi & Aliran Data

```mermaid
flowchart TD
    subgraph HW["Layer 1 — Physical Hardware / Gazebo Sim"]
        M["2x TongYi BLDC Motors\n(SocketCAN can0 @ 500kbps\nNode 10 Right / Node 11 Left)"]
        L["Autonics LSC 2D LiDAR\n(Ethernet 192.168.0.1:8000\n270° FoV, 25m Range)"]
        B["Peacefair PZEM-017\n(RS485 Modbus-RTU 9600 8N2\n/dev/pzem017, 48V Pack)"]
        C["Optional: RealSense D435\n& Teensy MCU (/dev/ttyACM*)"]
    end

    subgraph DRV["Layer 2 — Hardware Drivers & Auto-Discovery"]
        TD["tongyi_canopen_driver\n(50 Hz Loop)"]
        LD["lsc_ros2_driver\n(autonics_lsc_lidar)"]
        BD["pzem017_battery_node.py\n(1 Hz Telemetry)"]
        HD["hardware_discovery_node.py\n(Auto-Scan 0.1 Hz)"]
    end

    subgraph CORE["Layer 3 — Core AMR Brain (Protected Baseline)"]
        TF["robot_state_publisher + TF2\n(map -> odom -> base_footprint -> base_link -> laser)"]
        NAV["Nav2 Stack\n(AMCL, Map Server, Costmaps,\nKeepout/Speed Filters, BT Navigator)"]
        SLAM["SLAM Toolbox\n(online_async Mapping)"]
        SAFE["safety_supervisor_node.py\n(Battery Cutoff & Software E-Stop)"]
    end

    subgraph LEGO["Layer 4 — Modular 'Lego' Plugin Slots (plugins.d/*.yaml)"]
        P1["Slot 1: motion_control\n(Native DWB | PID S-Curve | SMC | Custom Pkg)"]
        P2["Slot 2: path_planning\n(NavFn A* | BFS | A* Euclidean | Custom Pkg)"]
        P3["Slot 3: obstacle_avoidance\n(Nav2 Costmap | APF / VFH / CSA Custom Pkg)"]
        P4["Slot 4: slam_method\n(SLAM Toolbox | Cartographer / EKF Custom Pkg)"]
    end

    subgraph UI["Layer 5 — Command Center & Operator Interface"]
        WB["web_backend.py (HTTP :5050)\nREST API + Plugin Manager"]
        RB["rosbridge_websocket (:9090)\nLive ROS 2 Topic Stream"]
        FE["3D Digital Twin Web UI\n(Three.js Engineer & Operator)"]
        TEL["Mobile Teleop Joystick (:8000)"]
    end

    M <--> TD
    L --> LD
    B --> BD
    HW -.-> HD

    TD -->|"/odom, /tf (odom->base_footprint)"| TF
    LD -->|"/scan"| NAV
    LD -->|"/scan"| SLAM
    BD -->|"/battery_state, /battery/telemetry"| SAFE
    BD -->|"/battery/telemetry"| RB
    HD -->|"/hardware/status"| WB

    SLAM -->|"/map, /tf (map->odom)"| TF
    NAV <--> P1
    NAV <--> P2
    NAV <--> P3
    P4 -.->|"/map, map->odom"| TF

    P1 -->|"/cmd_vel"| TD
    P3 -->|"/cmd_vel"| TD
    SAFE -->|"/safety/estop, zero /cmd_vel"| TD
    SAFE -->|"/safety/estop"| P1

    WB <--> LEGO
    WB <--> FE
    RB <--> FE
    TEL -->|"/cmd_vel"| TD
```

---

## 2. Struktur Frame Koordinat (TF2 Tree)

Konsistensi frame koordinat sangat krusial agar LiDAR, Odometry, Costmap, dan 3D Digital Twin selalu presisi:

```mermaid
flowchart LR
    MAP["map\n(Global Fixed Frame)"] -->|"AMCL (Nav Mode)\natau SLAM Toolbox (Mapping)"| ODOM["odom\n(Continuous Drift Frame)"]
    ODOM -->|"tongyi_canopen_driver\natau Gazebo DiffDrive"| BF["base_footprint\n(Ground Projection z=0)"]
    BF -->|"Static TF (URDF)"| BL["base_link\n(Chassis Center)"]
    BL -->|"Static TF (URDF)"| LASER["laser\n(Autonics LSC LiDAR)"]
    BL -->|"Joint State"| WL["left_wheel_link"]
    BL -->|"Joint State"| WR["right_wheel_link"]
```

> **Aturan Penting:** Jangan pernah menjalankan **SLAM Toolbox** dan **AMCL (Nav2)** secara bersamaan, karena keduanya sama-sama mempublikasikan transformasi `map -> odom`. `web_backend.py` sudah otomatis menghentikan salah satunya saat mode dialihkan.

---

## 3. Aliran Kinematika Differential Drive (`base_link` ↔ Motor Roda)

Pada layer penggerak (`tongyi_canopen_driver`), kecepatan linier $v$ (m/s) dan kecepatan sudut $\omega$ (rad/s) dari topik `/cmd_vel` dikonversi menjadi kecepatan roda kiri ($v_L$) dan kanan ($v_R$):

$$v_L = v - \frac{\omega \cdot W}{2}, \qquad v_R = v + \frac{\omega \cdot W}{2}$$

$$\text{RPM}_{\text{motor}} = \frac{v_{\text{roda}}}{2\pi R} \times 60 \times G$$

Dengan parameter terkalibrasi pada prototipe fisik (`tongyi_canopen_params.yaml`):
- $W = 0.5473\text{ m}$ (*wheel base* / jarak antar pusat roda kiri-kanan)
- $R = 0.079\text{ m}$ (*wheel rolling radius*, diameter efektif 158 mm)
- $G = 31.77$ (*gearbox ratio* terukur)

Sebaliknya, umpan balik encoder motor dibaca pada **50 Hz** untuk mengintegrasikan pose $(x, y, \theta)$ menjadi topik `/odom` dan transformasi `odom -> base_footprint`.

---

## 4. Kontrak Antarmuka ROS 2 (Standard Topic & Service Map)

Seluruh package plugin baru **wajib mengikuti kontrak topik standar ini** agar dapat langsung dipasang-lepas (*plug-and-play*) seperti Lego:

| Topik / Service | Tipe Pesan ROS 2 | Producer | Consumer | Keterangan |
|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 / Plugin Controller / Teleop | `tongyi_canopen_driver` / Gazebo | Perintah kecepatan $(v_x, \omega_z)$ |
| `/odom` | `nav_msgs/Odometry` | Motor Driver / Gazebo | AMCL, SLAM, Plugin Controller | Pose & kecepatan berbasis encoder |
| `/scan` | `sensor_msgs/LaserScan` | `lsc_ros2_driver` / Gazebo | SLAM, AMCL, Costmap, Obstacle Plugin | Jarak 2D LiDAR (frame: `laser`) |
| `/map` | `nav_msgs/OccupancyGrid` | `map_server` / SLAM Toolbox | Nav2, Path Planner Plugin, Web UI | Peta grid 2D (resolusi default `0.05 m/sel`) |
| `/plan` | `nav_msgs/Path` | Nav2 Planner Server | Controller Plugin, Web UI | Lintasan global aktif |
| `/planned_path` | `nav_msgs/Path` | Research / Custom Planner | Research / Custom Controller, Web UI | Jalur hasil planner eksternal |
| `/battery_state` | `sensor_msgs/BatteryState` | `pzem017_battery_node` | `safety_supervisor_node`, Web UI | Status standar baterai ROS 2 |
| `/battery/telemetry` | `std_msgs/String` (JSON) | `pzem017_battery_node` | Web Dashboard HUD | Tegangan, arus, daya, energi, persentase |
| `/safety/estop` | `std_msgs/Bool` | `safety_supervisor_node` | **Semua Plugin Controller** | `true` = wajib berhenti total (`0, 0`) |
| `/safety/status` | `std_msgs/String` (JSON) | `safety_supervisor_node` | Web UI / Logger | State: `OK`, `WARN_LOW_BATTERY`, `CRITICAL_CUTOFF`, `MANUAL_ESTOP` |
| `/hardware/status` | `std_msgs/String` (JSON) | `hardware_discovery_node` | `web_backend`, Monitoring | Status deteksi otomatis CAN, LiDAR, PZEM, Camera, MCU |
| `/robot_pose_web` | `geometry_msgs/PoseStamped` | `web_backend` (20 Hz) | Web 3D Viewport | Pose stabil (`map->base_link` fallback `odom`) |

---

## 5. Kontrak REST API Web Backend (`http://localhost:5050`)

| Method | Endpoint | Fungsi |
|---|---|---|
| `GET` | `/api/status` | Status aktif `motor`, `slam`, `nav`, dan flag `sim_mode` |
| `GET` | `/api/hardware/devices` | Hasil auto-discovery hardware (tambahkan `?rescan=1` untuk pindai ulang langsung) |
| `GET` | `/api/plugins` | Katalog seluruh plugin modular di 4 kategori (`plugins_registry.yaml` + `plugins.d/*.yaml`) |
| `POST` | `/api/plugins/activate` | Mengaktifkan plugin: body `{"category": "motion_control", "id": "<plugin_id>"}` |
| `POST` | `/api/plugins/reset` | Menghentikan seluruh plugin eksperimen & kembali ke **Core Standard OK** |
| `GET` | `/api/motion_modes` | Daftar mode motion control & planner legacy (tetap dipertahankan 100% kompatibel) |
| `POST` | `/api/set_motion_mode` | Switching mode motion control/planner langsung dari dashboard |
| `GET` | `/api/maps` | Daftar file peta `.yaml` di direktori `maps/` |
| `POST` | `/api/launch/{motor\|slam\|nav}` | Memulai subsistem terkait |
| `POST` | `/api/kill/{motor\|slam\|nav}` | Menghentikan subsistem terkait secara aman (`SIGINT` ke process group) |
| `POST` | `/api/save_map` | Menyimpan peta hasil SLAM ke `maps/` |
| `POST` | `/api/save_zones` | Menyimpan Keepout & Speed Restriction zones dan reload filter map server |
