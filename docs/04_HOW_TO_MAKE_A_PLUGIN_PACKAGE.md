# 04 — How to Make a Modular Plugin Package ("Lego Guide")

Panduan ini ditujukan bagi rekan tim, mahasiswa Tugas Akhir, dan peneliti yang ingin **membuat paket ROS 2 sendiri** untuk menguji metode baru pada **AMR-POLEBOT** — baik untuk **Motion Control**, **Path Planning**, **Obstacle Avoidance**, maupun **SLAM** — secara terisolasi seperti menyusun balok **Lego**, tanpa perlu mengedit kode inti sistem!

---

## 1. Empat Slot Modular ("Lego Slots") yang Tersedia

| Slot (`category`) | Peran Algoritma | Contoh Metode Riset | Input Standar ROS 2 | Output Standar ROS 2 |
|---|---|---|---|---|
| `motion_control` | Mengubah jalur menjadi perintah kecepatan roda | MPC, LQR, Stanley, Fuzzy-PID, Pure Pursuit, SMC | `/odom`, `/plan` (atau `/planned_path`), `/scan`, `/safety/estop` | `/cmd_vel` (`Twist`) |
| `path_planning` | Menghitung lintasan global dari posisi sekarang ke goal | RRT\*, PRM, Hybrid A\*, Dijkstra, Theta\*, Ant Colony | `/map`, `/goal_pose`, `/odom` | `/planned_path` atau `/plan` (`Path`) |
| `obstacle_avoidance` | Penghindaran rintangan dinamis / reaktif | Artificial Potential Field (APF), VFH+, Dynamic Window, CSA, Velocity Obstacles | `/scan`, `/odom`, `/cmd_vel_nav`, `/safety/estop` | `/cmd_vel` (`Twist`) |
| `slam_method` | Pemetaan & lokalisasi simultan | Cartographer 2D, Hector SLAM, FastSLAM, EKF/UKF Fusion | `/scan`, `/odom`, `/tf` | `/map` (`OccupancyGrid`), TF `map -> odom` |

---

## 2. Langkah demi Langkah Membuat Paket Plugin Baru

Gunakan template resmi yang sudah disiapkan di `templates/polebot_plugin_template/`.

### Langkah 1 — Salin Template ke `src/` & Hapus `COLCON_IGNORE`
Misalkan Anda ingin membuat paket pengendali baru bernama **`polebot_mpc_controller`**:
```bash
cd AMR-POLEBOT-
cp -r templates/polebot_plugin_template src/polebot_mpc_controller
rm src/polebot_mpc_controller/COLCON_IGNORE
```

### Langkah 2 — Ganti Nama Paket di File Template
Ganti nama folder Python di dalamnya:
```bash
mv src/polebot_mpc_controller/polebot_plugin_template \
   src/polebot_mpc_controller/polebot_mpc_controller
mv src/polebot_mpc_controller/resource/polebot_plugin_template \
   src/polebot_mpc_controller/resource/polebot_mpc_controller
```
Lalu ubah string `polebot_plugin_template` → `polebot_mpc_controller` pada 4 file berikut:
1. `src/polebot_mpc_controller/package.xml` (`<name>polebot_mpc_controller</name>`)
2. `src/polebot_mpc_controller/setup.py` (`package_name` & `entry_points`)
3. `src/polebot_mpc_controller/setup.cfg` (`script_dir` & `install_scripts`)
4. `src/polebot_mpc_controller/launch/plugin.launch.py` (`package='polebot_mpc_controller'`)

### Langkah 3 — Tulis Algoritma Anda di `compute_control()`
Buka `src/polebot_mpc_controller/polebot_mpc_controller/template_controller_node.py`.
Struktur node sudah menyediakan seluruh kerangka standar ROS 2:
- Subscribe otomatis ke `/odom`, `/scan`, `/plan`, dan **`/safety/estop`**.
- Pengaman **E-Stop wajib** dan **pembatasan kecepatan (`max_linear_vel`, `max_angular_vel`)** sebelum dikirim ke `/cmd_vel`.
- Anda cukup fokus mengisi algoritma pada method `compute_control(self)`!

> **Wajib untuk Keselamatan Robot Fisik:**
> 1. **Selalu subscribe `/safety/estop` (`std_msgs/Bool`)**. Saat `True`, segera kirim `Twist()` nol (`0, 0`).
> 2. **Selalu clamp output kecepatan**: untuk pengujian awal di robot fisik, jaga `|v| <= 0.15 m/s` dan `|w| <= 0.25 rad/s`.
> 3. **Dukung parameter `use_sim_time`**: pastikan launch file Anda menerima argumen `use_sim_time` agar paket yang sama berjalan identik di Gazebo maupun di robot fisik!

### Langkah 4 — Build Hanya Paket Baru Anda
Anda tidak perlu mem-build ulang seluruh workspace:
```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select polebot_mpc_controller --symlink-install
source install/setup.bash
```

### Langkah 5 — Daftarkan sebagai Drop-In Manifest (Tanpa Edit Kode Inti!)
Salin `plugin_manifest.yaml` ke folder drop-in `src/polebot_bringup/config/plugins.d/`:
```bash
cp src/polebot_mpc_controller/plugin_manifest.yaml \
   src/polebot_bringup/config/plugins.d/mpc_controller.yaml
```
Edit `src/polebot_bringup/config/plugins.d/mpc_controller.yaml`:
```yaml
id: mpc_controller
category: motion_control       # motion_control | path_planning | obstacle_avoidance | slam_method
name: "MPC Trajectory Tracker"
badge: "TA Research 2026"
author: "Nama Anda — POLMAN"
version: "0.1.0"
mode: launch                   # launch | executable
package: polebot_mpc_controller
launch_file: plugin.launch.py
launch_args:
  max_linear_vel: "0.14"
  max_angular_vel: "0.20"
supports_sim_time: true
description: "Model Predictive Controller for differential-drive trajectory tracking."
params:
  horizon_N: "10"
  dt: "0.05 s"
```

### Langkah 6 — Validasi & Jalankan!
Periksa apakah **Plugin Manager** otomatis mengenali paket Anda tanpa warning:
```bash
ros2 run polebot_bringup plugin_manager.py validate
ros2 run polebot_bringup plugin_manager.py list
```
Plugin baru Anda kini otomatis tersedia baik lewat **CLI** maupun **REST API**:
```bash
# Via CLI (otomatis meneruskan use_sim_time:=true jika --sim aktif):
ros2 run polebot_bringup plugin_manager.py activate motion_control mpc_controller --sim

# Via REST API (ketika Web Backend aktif di port 5050):
curl http://localhost:5050/api/plugins
curl -X POST http://localhost:5050/api/plugins/activate \
     -H "Content-Type: application/json" \
     -d '{"category": "motion_control", "id": "mpc_controller"}'
```

---

## 3. Aturan Protokol Pengujian Aman (Simulasi → Fisik)

1. **Tahap 1 — Uji di Gazebo (`mode:=sim`):** Jalankan `ros2 launch polebot_bringup polebot_brain.launch.py mode:=sim`, aktifkan plugin Anda, dan pastikan lintasan, kecepatan `/cmd_vel`, serta perilaku saat obstacle muncul berjalan stabil.
2. **Tahap 2 — Uji Dry-Run di Robot Fisik (Roda Terangkat / Jack-Up):** Jalankan `amr-scan-hw` untuk memastikan CAN & LiDAR sehat, lalu uji respons roda saat diberi goal tanpa beban.
3. **Tahap 3 — Uji Lantai Terbatas:** Siapkan tombol E-Stop fisik atau perintah reset instan:
   ```bash
   ros2 run polebot_bringup plugin_manager.py reset
   ```
4. **Melepas Plugin (Uninstall Bersih):** Cukup hapus file `.yaml` Anda dari `src/polebot_bringup/config/plugins.d/`. Sistem inti **AMR-POLEBOT** langsung kembali bersih 100% seperti semula!

---

## 4. Catatan Khusus untuk Plugin `obstacle_avoidance` & `slam_method`

- **Plugin `obstacle_avoidance`:** Jika plugin Anda memodifikasi perintah kecepatan dari Nav2 sebelum sampai ke motor (seperti *reactive safety layer* APF/VFH), atur remap topik input ke `/cmd_vel_nav` (atau gunakan `twist_mux` / `cmd_vel_safety_gate.py`) dan publikasikan hasil akhirnya ke `/cmd_vel`.
- **Plugin `slam_method`:** Pastikan **SLAM Toolbox bawaan** dan **Nav2 AMCL** dalam keadaan mati sebelum mengaktifkan plugin SLAM kustom Anda, agar tidak terjadi konflik publisher transform `map -> odom` pada TF2.
