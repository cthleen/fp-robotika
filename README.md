# FP Robotika — Autonomous Warehouse Reactive Navigation & SLAM (ROS 2 Jazzy + Gazebo Harmonic)

Simulasi robot quadruped (**Unitree Go2** berbasis CHAMP controller) untuk navigasi otonom dan **reactive obstacle avoidance** di lingkungan gudang kustom bertingkat (*warehouse mezzanine*) menggunakan **ROS 2 Jazzy** dan **Gazebo Harmonic**.

## Fitur Utama

- **Custom Warehouse Mezzanine World (`warehouse_mezzanine.sdf`)**: Lingkungan gudang industri dengan marka kuning lantai, rak palet bertingkat, struktur mezzanine lantai 2 beserta tangga dan guardrail, serta skenario rintangan lorong.
- **One-Command Bring-up (`warehouse_bringup.launch.py`)**: Menjalankan Gazebo Harmonic, model robot, reactive controller, mission patrol, SLAM Toolbox, dan RViz2 dalam satu perintah.
- **Custom Python Nodes**:
  - `reactive_avoider_node`: Finite State Machine penghindar rintangan berbasis sektor LiDAR 2D (`/scan`) dengan mode `CRUISE`, `FOLLOW_AISLE`, `AVOID_LEFT`, `AVOID_RIGHT`, dan `EMERGENCY_RECOVERY`.
  - `warehouse_mission_node`: Koordinator patroli waypoint antar zona gudang dengan deteksi macet (*stuck recovery*) dan visualisasi marker RViz2 (`/mission_markers`).
- **Live Mapping & Navigation**: Integrasi `slam_toolbox` (online async mapping) serta parameter `Nav2` untuk peta gudang.

## Struktur Workspace

```text
fp-robotika/
├── dependencies.repos                      # Dependensi eksternal Unitree Go2 (CHAMP)
├── README.md
└── src/
    └── fp_robotika/
        ├── config/                         # Parameter bridge, reactive, patrol, SLAM & Nav2
        ├── fp_robotika/                    # Node Python ROS 2
        │   ├── reactive_avoider_node.py
        │   └── warehouse_mission_node.py
        ├── launch/
        │   ├── warehouse_bringup.launch.py # Bring-up utama (1 perintah)
        │   └── slam.launch.py
        ├── maps/                           # Output peta hasil SLAM (.yaml & .pgm)
        ├── models/                         # Model SDF rintangan gudang kustom
        ├── rviz/                           # Preset visualisasi RViz2
        ├── scripts/                        # Script verifikasi clean build
        ├── test/                           # Unit test logika reactive
        ├── urdf/                           # Fallback robot SDF self-contained
        └── worlds/
            └── warehouse_mezzanine.sdf     # World Gazebo Harmonic kustom
```

## Prasyarat & Dependensi

- **OS**: Ubuntu 24.04 LTS (Noble Numbat)
- **ROS 2**: ROS 2 Jazzy Jalisco
- **Simulator**: Gazebo Harmonic (`ros-jazzy-ros-gz`)

Instal paket sistem yang dibutuhkan:

```bash
sudo apt update
sudo apt install -y \
  python3-vcstool \
  python3-colcon-common-extensions \
  ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-rviz2
```

## Instalasi & Build (Mesin Bersih)

1. Clone repositori ini:
   ```bash
   git clone <URL_REPO_FP_ROBOTIKA> fp-robotika
   cd fp-robotika
   ```

2. Import paket base robot Unitree Go2 (`khaledgabr77/unitree_go2_ros2`):
   ```bash
   vcs import src < dependencies.repos
   ```

3. Instal dependensi ROS 2 dan build workspace:
   ```bash
   source /opt/ros/jazzy/setup.bash
   rosdep update
   rosdep install --from-paths src --ignore-src -r -y
   colcon build --symlink-install
   source install/setup.bash
   ```

*(Opsional)* Jalankan verifikasi clean build otomatis:
```bash
bash src/fp_robotika/scripts/verify_clean_build.sh
```

## Cara Menjalankan (Bring-up Satu Perintah)

### 1. Mode Utama — Unitree Go2 (CHAMP) + Reactive Patrol + SLAM
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch fp_robotika warehouse_bringup.launch.py
```

### 2. Mode Ringan / Self-Contained (Fallback Robot tanpa CHAMP)
Berguna untuk pengujian cepat custom world, node reactive, dan SLAM tanpa membangun paket eksternal:
```bash
ros2 launch fp_robotika warehouse_bringup.launch.py robot_mode:=fallback
```

### 3. Opsi Launch Arguments
| Argument | Default | Keterangan |
| :--- | :--- | :--- |
| `robot_mode` | `go2` | `go2` (Unitree Go2 CHAMP) atau `fallback` (built-in scout SDF) |
| `enable_reactive` | `true` | Menjalankan `reactive_avoider_node` |
| `enable_mission` | `true` | Menjalankan `warehouse_mission_node` |
| `enable_slam` | `true` | Menjalankan `slam_toolbox` online async |
| `rviz` | `true` | Membuka RViz2 dengan preset `warehouse.rviz` |
| `disable_d455` | `true` | Menonaktifkan kamera depth D455 agar ringan di laptop |
| `disable_velodyne_lidar` | `true` | Menonaktifkan Velodyne 3D LiDAR agar ringan di laptop |

### Menyimpan Peta Hasil SLAM
```bash
ros2 run nav2_map_server map_saver_cli -f src/fp_robotika/maps/warehouse_map
```

## Screenshot & Demo

> *Tambahkan screenshot simulasi Gazebo Harmonic, peta SLAM di RViz2, dan tautan video demo (maks. 3 menit) pada bagian ini sebelum pengumpulan H-1.*

- **Gazebo Harmonic — Custom Warehouse Mezzanine World**: *(placeholder)*
- **RViz2 — SLAM Mapping, LaserScan & Patrol Markers**: *(placeholder)*
- **Video Demo**: *(tautan video maks. 3 menit)*
