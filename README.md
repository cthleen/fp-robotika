# FP Robotika — Autonomous Warehouse Reactive Navigation & SLAM (ROS 2 Jazzy + Gazebo Harmonic)

Simulasi robot quadruped **Unitree B2-W** (ONNX) dan **Unitree Go2** (CHAMP) untuk navigasi otonom, **reactive obstacle avoidance**, dan **live SLAM mapping** di lingkungan gudang kustom bertingkat (*warehouse mezzanine*) menggunakan **ROS 2 Jazzy** dan **Gazebo Harmonic**.

---

<p align="center">
  <img src="docs/preview.gif" alt="Demo" width="1000">
</p>   

## Fitur Utama

- **Custom Warehouse Mezzanine World (`warehouse_mezzanine.sdf`)**: Lingkungan gudang industri dengan marka lantai, rak palet bertingkat, struktur mezzanine lantai 2 beserta tangga dan guardrail, serta 3 rintangan lorong selatan (`aisle_safety_barrier`, `aisle_pallet_crate`, `aisle_drum_cluster`).
- **One-Command Bring-up (`warehouse_bringup.launch.py`)**: Menjalankan Gazebo Harmonic dengan Unitree B2-W (ONNX) secara default, serta opsi Unitree Go2 (CHAMP) dan scout `fallback`. Satu perintah menjalankan reactive controller, patroli, SLAM Toolbox, RViz2, dan Nav2 opsional.
- **Custom Python Nodes**:
  - `reactive_avoider_node`: Finite State Machine penghindar rintangan berbasis 5 sektor LiDAR 2D (`/scan`) dengan mode `CRUISE`, `FOLLOW_AISLE`, `AVOID_LEFT`, `AVOID_RIGHT`, `HOLD_STOP`, dan `EMERGENCY_RECOVERY`, lengkap dengan hysteresis anti-osilasi dan slew-rate limiting.
  - `warehouse_mission_node`: Koordinator patroli antar zona gudang dengan deteksi macet (*stuck recovery*), status telemetri (`/mission_status`), dan visualisasi marker RViz2 (`/mission_markers`).
- **Live Mapping & Optional Nav2**: Integrasi `slam_toolbox` (online async mapping) serta dukungan opsional `nav2_bringup` (`enable_nav2:=true`).
- **Automated QA**: Unit test dan validasi konfigurasi (`pytest`), `ament_flake8`, `ament_pep257`, dan script verifikasi clean build (`scripts/verify_clean_build.sh`).

---

## Arsitektur Node & Kontrak Topik

```mermaid
flowchart LR
    GZ["Gazebo Harmonic\n(Go2 / B2-W / Fallback Scout)"]
    GZ -->|"/scan, /clock"| REACTIVE["reactive_avoider_node"]
    GZ -->|"/odom, /clock"| MISSION["warehouse_mission_node"]
    GZ -->|"/scan, /odom, /tf"| SLAM["slam_toolbox"]
    MISSION -->|"/mission_cmd_vel"| REACTIVE
    REACTIVE -->|"/reactive_state"| MISSION
    REACTIVE -->|"/cmd_vel"| GZ
    MISSION -->|"/mission_markers\n/mission_status"| RVIZ["RViz2"]
    SLAM -->|"/map, TF map->odom"| RVIZ
```

| Topik / TF | Tipe | Producer | Consumer |
| :--- | :--- | :--- | :--- |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo Harmonic / `b2w_sim` (`b2w`) | Semua node (`use_sim_time:=true`) |
| `/scan` | `sensor_msgs/msg/LaserScan` | `pointcloud_to_laserscan` (`go2`) / `ros_gz_bridge` (`b2w`, `fallback`) | `reactive_avoider_node`, `slam_toolbox`, Nav2 |
| `/odom` | `nav_msgs/msg/Odometry` | CHAMP EKF (`go2`) / pose Gazebo (`b2w`) / DiffDrive (`fallback`) | `warehouse_mission_node`, `slam_toolbox`, Nav2 |
| `/imu` / `/imu/data` | `sensor_msgs/msg/Imu` | `gz_bridge` (`fallback`) / `unitree_go2_sim` (`go2`) | CHAMP EKF / Diagnostik |
| `/mission_cmd_vel` | `geometry_msgs/msg/Twist` | `warehouse_mission_node` | `reactive_avoider_node` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `reactive_avoider_node` (atau Nav2) | Go2 CHAMP / `b2w_sim` / Fallback DiffDrive |
| `/reactive_state` | `std_msgs/msg/String` | `reactive_avoider_node` | `warehouse_mission_node`, QA |
| `/mission_status` | `std_msgs/msg/String` | `warehouse_mission_node` | QA / Monitoring |
| `/b2w/stair_status` | `std_msgs/msg/String` | `b2w_sim` | Fase pendakian dan posisi robot di Gazebo |
| `/b2w/mezzanine_state` | `std_msgs/msg/String` | `b2w_sim` | Fase survei mezzanine |
| `/map_ground`, `/map_mezzanine` | `nav_msgs/msg/OccupancyGrid` | SLAM Toolbox atau Nav2 Map Server | Peta terpisah untuk tiap lantai dalam mode survei B2-W |
| `/mission_markers` | `visualization_msgs/msg/MarkerArray` | `warehouse_mission_node` | RViz2 (`warehouse.rviz`) |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `slam_toolbox` | Nav2, RViz2 |
| TF `map → odom → base_link` | `tf2_msgs/msg/TFMessage` | `slam_toolbox` (`map→odom`), Robot (`odom→base_link`) | Semua node |

---

## Struktur Workspace

```text
fp-robotika/
├── dependencies-go2.repos                      # Dependensi eksternal Unitree Go2 (pinned commit)
├── README.md
└── src/
    ├── fp_robotika_b2w/                     # Model, policy ONNX, dan controller Gazebo
    └── fp_robotika/
        ├── config/                         # Parameter bridge, reactive, patrol, SLAM & Nav2
        ├── fp_robotika/                    # Node Python ROS 2
        │   ├── reactive_avoider_node.py
        │   └── warehouse_mission_node.py
        ├── launch/
        │   ├── warehouse_bringup.launch.py # Bring-up utama (1 perintah)
        │   └── slam.launch.py
        ├── maps/                           # Output peta hasil SLAM (.yaml & .pgm)
        ├── models/                         # Model SDF arsitektur & rintangan gudang kustom
        ├── rviz/                           # Preset visualisasi RViz2
        ├── scripts/
        │   └── verify_clean_build.sh       # Verifikasi clean build, test & lint otomatis
        ├── test/
        │   ├── test_reactive_logic.py
        │   ├── test_assets_and_mission.py
        │   └── test_launch_validation.py
        ├── urdf/                           # Fallback robot SDF self-contained
        └── worlds/
            └── warehouse_mezzanine.sdf     # World Gazebo Harmonic kustom
```

---

## Prasyarat & Dependensi

- **OS**: Ubuntu 24.04 LTS (Noble Numbat)
- **ROS 2**: ROS 2 Jazzy Jalisco
- **Simulator**: Gazebo Harmonic (`ros-jazzy-ros-gz`)

Instal paket sistem berikut pada Ubuntu 24.04 dengan ROS 2 Jazzy:

```bash
sudo apt update
sudo apt install -y \
  python3-vcstool \
  python3-colcon-common-extensions \
  python3-numpy \
  python3-yaml \
  ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-joint-trajectory-controller \
  ros-jazzy-ros2controlcli \
  ros-jazzy-pointcloud-to-laserscan \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-map-server \
  ros-jazzy-nav2-amcl \
  ros-jazzy-rviz2
```

---

## Instalasi & Build B2-W (Mesin Bersih)

Paket `src/fp_robotika_b2w` menyertakan model B2-W/Piper, `policy.onnx`,
konfigurasi policy, serta sumber controller Gazebo dari workspace model proyek.
`colcon build` mengompilasi controller dan memasang ONNX Runtime serta OpenUSD
ke virtual environment paket. Koneksi internet diperlukan saat mengunduh
dependensi Python pada build pertama.

Clone repo ini, lalu jalankan langkah berikut dari root repo.

1. Siapkan CMake, compiler C++, Python 3 venv, dan paket pengembangan
   Gazebo Harmonic dari ROS Jazzy.

   ```bash
   sudo apt install build-essential cmake python3-venv ros-jazzy-gz-sim-vendor
   ```

2. Dari root repo ini, instal dependensi ROS dan build paket.

   ```bash
   source /opt/ros/jazzy/setup.bash
   rosdep update
   rosdep install --from-paths src --ignore-src -r -y
   colcon build --packages-up-to fp_robotika --symlink-install
   source install/setup.bash
   ```

3. Verifikasi clean build dan startup pemetaan B2-W tanpa GUI. Jika Nav2
   berasal dari overlay, aktifkan overlay sebelum menjalankan QA.

   ```bash
   bash src/fp_robotika/scripts/verify_clean_build.sh --skip-rosdep
   ```

   Pemeriksaan startup menunggu okupansi `/map_ground`. Untuk memverifikasi
   pendakian dan lokalisasi AMCL, jalankan misi pada bagian **Pemetaan dan
   lokalisasi mezzanine**.

Script QA memakai direktori sementara untuk build, install, dan log. Jika
verifikasi gagal, script menampilkan lokasi log untuk diagnosis.

## Instalasi Go2 Opsional (Mesin Bersih)

1. Clone repositori ini:
   ```bash
   git clone <URL_REPO_FP_ROBOTIKA> fp-robotika
   cd fp-robotika
   ```

2. Import paket base robot Unitree Go2 (`khaledgabr77/unitree_go2_ros2`, commit ter-pin di `dependencies-go2.repos`):
   ```bash
   vcs import src < dependencies-go2.repos
   ```

3. Instal dependensi ROS 2 dan build workspace:
   ```bash
   source /opt/ros/jazzy/setup.bash
   rosdep update
   rosdep install --from-paths src --ignore-src -r -y
   colcon build --symlink-install
   source install/setup.bash
   ```

4. Jalankan verifikasi clean build, unit test, dan linter otomatis:
   ```bash
   bash src/fp_robotika/scripts/verify_clean_build.sh --go2
   # Atau jika seluruh paket apt sudah terpasang (tanpa sudo):
   bash src/fp_robotika/scripts/verify_clean_build.sh --go2 --skip-rosdep
   ```


---

## Cara Menjalankan (Bring-up Satu Perintah)

### 1. Mode Utama — Unitree B2-W dengan Policy ONNX

Dari root repo ini, build paket lalu jalankan simulasi dengan model yang
terpasang.

```zsh
source /opt/ros/jazzy/setup.zsh
colcon build --symlink-install --packages-up-to fp_robotika
source install/setup.zsh
ros2 launch fp_robotika warehouse_bringup.launch.py
```

Gunakan `b2w_workspace:=/path/to/fp` jika ingin memakai workspace B2-W eksternal
yang sudah disiapkan.
`b2w_gui:=false` menjalankan Gazebo tanpa jendela. Sensor LiDAR tetap memakai rendering,
dan `rviz:=false` menonaktifkan jendela RViz. LiDAR Gazebo menerbitkan `/scan`
untuk reactive avoidance dan SLAM. Kecepatan jelajah di lintasan lurus mencapai
0,60 m/s dan turun saat berbelok.

Misi B2-W di gudang berakhir di mezzanine. Setelah mencapai **WP8: Stair Foot**,
robot mengambil posisi di tengah tangga, menaiki 19 anak tangga, lalu berhenti
di dek atas. Pantau fase pendakian selama simulasi dengan
`ros2 topic echo /b2w/stair_status`. Tambahkan `b2w_climb_stairs:=false`
untuk menjalankan rute patroli 12 waypoint di lantai dasar.

Konfigurasi Nav2 bawaan mode B2-W memakai radius robot 0,70 m
dan radius inflasi 0,85 m.

#### Pemetaan dan lokalisasi mezzanine

Mode ini memakai SLAM Toolbox dan Nav2. Jalankan dari root repo setelah build
dan `source install/setup.zsh`.
Jika Nav2 dipasang di overlay terpisah, aktifkan overlay tersebut di terminal
yang sama. Periksa ketersediaan Map Server dengan `ros2 pkg prefix nav2_map_server`.

1. Buat peta kedua lantai.

   ```zsh
   ros2 launch fp_robotika warehouse_bringup.launch.py robot_mode:=b2w b2w_mezzanine:=map
   ```

   B2-W menyimpan peta lantai dasar saat mencapai **Stair Foot**. Pemindaian
   untuk peta dijeda selama pendakian. Di dek atas, robot mengitari mezzanine,
   berhenti, lalu menyimpan peta mezzanine dan pose awal lokalisasi. File
   disimpan di `maps/b2w/` secara default.

2. Jalankan lagi untuk melokalisasi robot dengan peta mezzanine yang tersimpan.

   ```zsh
   ros2 launch fp_robotika warehouse_bringup.launch.py robot_mode:=b2w b2w_mezzanine:=localize
   ```

   Di dek atas, AMCL memakai pose pendaratan dari sesi pemetaan sebagai
   perkiraan awal. Robot menunggu estimasi pose AMCL sebelum memulai rute
   survei. Pantau pose dengan `ros2 topic echo /b2w_mezzanine/amcl_pose`.

`/map` menampilkan lantai aktif di RViz. Gunakan
`ros2 topic echo /b2w/mezzanine_state` untuk memantau fase survei dan
`b2w_maps_dir:=/path/to/maps` untuk memilih folder peta yang sama di kedua mode.

### 2. Unitree Go2 Opsional (CHAMP) + Reactive Patrol + SLAM
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch fp_robotika warehouse_bringup.launch.py robot_mode:=go2
```
> **Catatan startup Go2:** `unitree_go2_launch.py` mengaktifkan `joint_group_effort_controller` pada detik ke-30; `warehouse_bringup.launch.py` otomatis menahan start `reactive_avoider_node` dan `warehouse_mission_node` selama `35.0` detik (`startup_delay_sec`) hingga Go2 berdiri stabil dan `pointcloud_to_laserscan` menerbitkan `/scan`.

### 3. Mode Ringan / Self-Contained (Fallback Robot tanpa CHAMP)
Berguna untuk pengujian cepat custom world, reactive avoidance, 1 lap penuh patroli, dan rekaman peta SLAM:
```bash
ros2 launch fp_robotika warehouse_bringup.launch.py robot_mode:=fallback
```

### 4. Mode Opsional Nav2
- **Online SLAM + Nav2** (matikan reactive agar `/cmd_vel` dikendalikan penuh oleh Nav2):
  ```bash
  ros2 launch fp_robotika warehouse_bringup.launch.py enable_nav2:=true enable_slam:=true enable_reactive:=false enable_mission:=false
  ```
- **Nav2 dengan Peta Tersimpan** (`maps/warehouse_map.yaml`):
  ```bash
  ros2 launch fp_robotika warehouse_bringup.launch.py enable_nav2:=true enable_slam:=false enable_reactive:=false enable_mission:=false
  ```

### 5. Opsi Launch Arguments

| Argument | Default | Keterangan |
| :--- | :--- | :--- |
| `robot_mode` | `b2w` | `go2` (Unitree Go2 CHAMP), `b2w` (Unitree B2-W ONNX), atau `fallback` (built-in scout SDF) |
| `b2w_workspace` | Model dari paket `fp_robotika_b2w` | Lokasi workspace eksternal opsional. Dapat diatur lewat `B2W_WORKSPACE` |
| `b2w_gui` | `true` | Membuka jendela Gazebo dalam mode B2-W |
| `b2w_climb_stairs` | `true` | Mengakhiri misi B2-W di mezzanine jika tangga tersedia dan Nav2 tidak aktif |
| `b2w_mezzanine` | `off` | `map` membuat peta kedua lantai. `localize` memakai peta mezzanine tersimpan untuk AMCL |
| `b2w_maps_dir` | `maps/b2w` | Folder peta lantai dasar, peta mezzanine, dan pose pendaratan |
| `world` | `worlds/warehouse_mezzanine.sdf` | Path file world Gazebo Harmonic `.sdf` |
| `use_sim_time` | `true` | Menggunakan `/clock` simulasi |
| `enable_reactive` | `true` | Menjalankan `reactive_avoider_node` |
| `enable_mission` | `true` | Menjalankan `warehouse_mission_node` |
| `enable_slam` | `true` | Menjalankan `slam_toolbox` online async (otomatis menekan static TF `map→odom` dari `unitree_go2_sim`) |
| `enable_nav2` | `false` | Menjalankan `nav2_bringup` (`navigation_launch.py` saat `enable_slam:=true`, atau `bringup_launch.py` dengan `map`) |
| `nav2_params_file` | `config/nav2_params.yaml` | Path parameter YAML Nav2 |
| `map` | `maps/warehouse_map.yaml` | Path peta hasil SLAM untuk mode Nav2 localization |
| `rviz` | `true` | Membuka RViz2 dengan preset `rviz/warehouse.rviz` |
| `startup_delay_sec` | `''` *(auto: `35.0` go2 / `6.0` b2w / `4.0` fallback)* | Jeda (detik) sebelum menjalankan node reactive & mission |
| `spawn_x` | `0.0` | Koordinat spawn awal X (meter; `0.0` menyelaraskan origin `/odom` dengan `mission_waypoints.yaml`) |
| `spawn_y` | `0.0` | Koordinat spawn awal Y (meter) |
| `command_interface` | `effort` | Interface `ros2_control` Go2 (`effort` atau `position`) |
| `disable_camera` | `true` | Menonaktifkan kamera mono depan Go2 agar hemat CPU |
| `disable_d455` | `true` | Menonaktifkan kamera depth D455 agar ringan di laptop |
| `disable_velodyne_lidar` | `true` | Menonaktifkan Velodyne 3D LiDAR agar ringan di laptop |

### Menyimpan Peta Hasil SLAM
Setelah 1 putaran patroli selesai (`Completed warehouse patrol lap #1`), simpan peta di terminal terpisah:
```bash
ros2 run nav2_map_server map_saver_cli -f src/fp_robotika/maps/warehouse_map
```

---

## Automated Testing & Linting

Jalankan seluruh test suite dan linter ROS 2 secara langsung:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon test --packages-select fp_robotika --return-code-on-test-failure
colcon test-result --verbose
ament_flake8 src/fp_robotika
ament_pep257 src/fp_robotika
```

Cakupan test (`22` test cases):
- `test_reactive_logic.py`: deteksi sektor LiDAR (termasuk `NaN`/`inf` dan filter `min_hit_rank`), `CRUISE`, `HOLD_STOP`, `AVOID_LEFT`, `AVOID_RIGHT`, `FOLLOW_AISLE`, `EMERGENCY_RECOVERY`, serta hysteresis & slew-rate limit `ReactiveSafetyController`.
- `test_assets_and_mission.py`: fungsi matematika misi (`yaw_from_quaternion`, `normalize_angle`, `compute_approach_speed_scale`, `recovery_turn_direction`), validasi XML seluruh `.sdf` & `model.config`, serta validasi sintaks & kontrak seluruh `config/*.yaml`.
- `test_launch_validation.py`: validasi deklarasi launch arguments pada `warehouse_bringup.launch.py` & `slam.launch.py`, default `robot_mode='b2w'`, serta guard error jika `enable_nav2:=true enable_slam:=false` tanpa file peta.
- `test_b2w_deck.py`: handoff setelah mapper siap, rute survei, berhenti di dek, serta pemeriksaan batas dek.

---

## Catatan Performa & Troubleshooting

- **WSL 2 Rendering / RTF Rendah:** Pada WSL 2, sensor `gpu_lidar` melalui `GALLIUM_DRIVER=d3d12` dapat menurunkan RTF hingga ~10%. Menonaktifkan `GALLIUM_DRIVER=d3d12` (render CPU `llvmpipe`) menghasilkan RTF stabil `~0.71–0.78`.
- **Perekaman Video Demo:** Gunakan `rviz:=false` jika laptop terbatas sumber daya, atau rekam split-screen Gazebo + RViz2 dengan percepatan ~1.8×–2× (1 lap penuh ±5 menit waktu nyata → pas di bawah batas 3 menit).
- **Origin `/odom` vs Spawn Pose:** Baik `DiffDrive` (`fallback`) maupun `footprint_to_odom_ekf` (`go2`) memulai `/odom` di `(0, 0, 0)` relatif terhadap posisi spawn. Karena `config/mission_waypoints.yaml` memakai koordinat world relatif terhadap `(0, 0)`, biarkan `spawn_x:=0.0 spawn_y:=0.0` saat menjalankan patroli waypoint standar.

---

## Screenshot & Demo

<p align=center><video src="https://github.com/cthleen/fp-robotika/docs/full_run.mp4" width="720" controls></video></p>

- **Gazebo Harmonic — Custom Warehouse Mezzanine World**: *(tambahkan `docs/images/gazebo_warehouse.png`)*
- **RViz2 — SLAM Mapping, LaserScan & Patrol Markers**: *(tambahkan `docs/images/rviz_slam_patrol.png`)*
- **Video Demo (maks. 3 menit)**: *(tautan video demo)*
