# Catatan Integrasi & Instruksi Tambahan — Dev 5 & Dev 6 (`fp-robotika`)

> Status per **14-12-2026** berdasarkan commit terbaru `main` (`977e103`). Jangan di-commit ke dalam repo `fp-robotika/`.

---

## 1. Status Terbaru Branch `main` (Dev 1–4 Sudah Selesai & Teruji)

Sebelum mulai bekerja, pastikan menarik update terbaru dari `main`:

```bash
git checkout main
git pull origin main
```

Ringkasan kondisi `main` (`977e103`):
- **Dev 1–4 sudah terintegrasi penuh** dan lulus `colcon build`, `colcon test` (3/3), `ament_flake8`, `ament_pep257`, serta validasi 18/18 SDF XML.
- **Tiga model obstacle Dev 2 sudah terpasang di `worlds/warehouse_mezzanine.sdf`** pada lorong selatan (`WP0 → WP1 → WP2`):
  - `aisle_safety_barrier` (`warehouse_barrier`) di `(-3.0, -2.85, yaw=0.45)`
  - `aisle_pallet_crate` (`warehouse_obstacles`) di `(2.2, -3.70)`
  - `aisle_drum_cluster` (`warehouse_drum_cluster`) di `(5.8, -4.05)`
- **`dependencies.repos`** sudah di-pin ke commit `unitree_go2_ros2` yang teruji: `55ff151632a0220bf3ae0c0772392615d86da7a8`.
- **Hasil uji 1 putaran patroli penuh (`robot_mode:=fallback`) + SLAM:**
  - `Completed warehouse patrol lap #1` (11/11 waypoint berurutan, `59.7 m`, `257s` sim time, RTF efektif `~0.71–0.76`).
  - `0` waypoint skipped, `0` mission recovery, `0` emergency recovery, bebas tabrakan.
  - State reactive aktif penuh: `CRUISE`, `FOLLOW_AISLE`, `AVOID_RIGHT` (46 tik), `AVOID_LEFT` (232 tik), `HOLD_STOP`.
  - Peta `/map` terbentuk penuh (`497 × 399`, `0.05 m/sel`, 4.343 occupied / 151.333 free cells).

---

## 2. Instruksi Tambahan untuk Dev 5 (`feat/slam-nav2`)

*Melengkapi [dev5_slam_nav2.md](./dev5_slam_nav2.md). Batas file: `config/slam_params.yaml`, `config/nav2_params.yaml`, `launch/slam.launch.py`, `maps/`, `rviz/warehouse.rviz`.*

1. **Gunakan `robot_mode:=fallback` saat merekam peta SLAM:**
   - Saat ini `robot_mode:=go2` belum menerbitkan `/scan` (masih menunggu integrasi Dev 6), sedangkan `fallback` sudah 100% stabil menyelesaikan 1 lap penuh.
   - Jalankan:
     ```bash
     source /opt/ros/jazzy/setup.bash
     source install/setup.bash
     ros2 launch fp_robotika warehouse_bringup.launch.py robot_mode:=fallback rviz:=true
     ```
2. **Simpan peta setelah 1 putaran patroli penuh selesai (`lap=1`):**
   - Tunggu log `Completed warehouse patrol lap #1` (~5 menit waktu nyata pada RTF ~0.71), lalu simpan di terminal terpisah:
     ```bash
     ros2 run nav2_map_server map_saver_cli -f src/fp_robotika/maps/warehouse_map
     ```
   - Periksa `src/fp_robotika/maps/warehouse_map.pgm`: pastikan perimeter gudang lurus (tidak double-wall), kolom mezzanine & tangga terlihat rapi, serta 3 obstacle baru di lorong selatan (`aisle_safety_barrier`, `aisle_pallet_crate`, `aisle_drum_cluster`) terpetakan jelas.
3. **Periksa konfigurasi `slam_params.yaml` (Ceres thread warning):**
   - Saat loop-closure berjalan di `slam_toolbox`, muncul warning `Specified options.num_threads: 50 exceeds maximum available (8)`. Tidak fatal, tetapi cek apakah parameter solver perlu dirapikan agar peta tetap tajam tanpa stutter.
4. **Pastikan `rviz/warehouse.rviz` bekerja baik di `fallback` maupun `go2`:**
   - Pada `robot_mode:=fallback`, tidak ada topic `/robot_description` sehingga display `RobotModel` tidak tampil (normal). Pastikan `Fixed Frame` default adalah `map`, dan display `Map` (`/map`), `LaserScan` (`/scan`), `TF`, serta `MarkerArray` (`/mission_markers`) langsung muncul rapi tanpa setup manual.
5. **Verifikasi `nav2_params.yaml` & `slam.launch.py`:**
   - Pastikan footprint & `inflation_radius` aman terhadap 3 obstacle baru di lorong selatan (celah > 2.0 m) dan YAML valid di ROS 2 Jazzy.
   - Siapkan screenshot peta 2D (`warehouse_map.pgm`) dan RViz2 live mapping untuk diserahkan ke Dev 6 (`README.md` & slide).

---

## 3. Instruksi Tambahan untuk Dev 6 (`feat/bringup-qa`)

*Melengkapi [dev6_bringup_qa.md](./dev6_bringup_qa.md). Batas file: `launch/warehouse_bringup.launch.py`, `package.xml`, `setup.py`, `setup.cfg`, `test/`, `scripts/verify_clean_build.sh`, `README.md`.*

### A. Perbaikan Wajib di `launch/warehouse_bringup.launch.py`

1. **Tambahkan titik spawn awal di Loading Dock `(-6.0, -2.5)`:**
   - Pada mode `fallback`, node `ros_gz_sim create` saat ini belum mengirim argumen posisi, sehingga robot spawn di `(0, 0)` lalu berjalan mundur ~6 m ke `WP0`:
     ```python
     arguments=['-file', fallback_sdf, '-name', 'warehouse_scout', '-x', '-6.0', '-y', '-2.5'],
     ```
   - Pada mode `go2`, teruskan argumen yang sama ke `unitree_go2_launch.py`:
     ```python
     'world_init_x': '-6.0',
     'world_init_y': '-2.5',
     ```
2. **Integrasi `robot_mode:=go2` (hasil temuan uji live di Gazebo Harmonic):**
   Catatan teknis ini juga sudah diringkas di header `src/fp_robotika/config/gz_bridge.yaml`:
   - **Tidak ada `/scan` (`LaserScan`) dari `unitree_go2_sim`:** `unitree_go2_launch.py` hanya mem-bridge `/unitree_lidar/points` (`sensor_msgs/msg/PointCloud2`). Tanpa konversi, `reactive_avoider_node` tertahan di `WAIT_SCAN` (`/cmd_vel` nol) dan `slam_toolbox` tidak menghasilkan `/map`.
     - *Solusi:* tambahkan node `pointcloud_to_laserscan` saat `robot_mode:=go2` untuk mengonversi `/unitree_lidar/points → /scan` (`target_frame: base_link`, slice ketinggian sekitar `0.15–0.50 m`).
   - **Konflik static TF `map -> odom`:** `unitree_go2_launch.py` menjalankan `static_transform_publisher` `map -> odom`, yang akan bentrok dengan TF dinamis `map -> odom` dari `slam_toolbox` saat `enable_slam:=true`.
   - **Topic IMU berbeda:** `unitree_go2_sim` mem-publish IMU di `/imu/data`, bukan `/imu` (remap jika diperlukan diagnostik).
   - **Startup delay & kestabilan berdiri Go2:** `spawner` `joint_group_effort_controller` di `unitree_go2_launch.py` memiliki `period=30.0` sim-time (~43 detik wall-time pada RTF 0.72). Selama menunggu controller aktif, Go2 sempat turun ke lantai (`z = 0.075 m`).
     - Tambahkan `TimerAction` sebelum menjalankan `reactive_avoider_node` dan `warehouse_mission_node` di mode `go2` agar mission tidak keburu memicu `recovery`/`skip` saat Go2 belum berdiri.
     - Uji perbandingan `command_interface:=position` vs `effort` untuk kestabilan berdiri & berjalan.
3. **Pertimbangkan default `robot_mode` sebelum pengumpulan H-1:**
   - Saat ini default launch adalah `robot_mode:=go2`. Jika sampai H-1 integrasi `/scan` & kestabilan berdiri Go2 belum 100% stabil di 1 lap penuh, ubah default menjadi `fallback` agar satu perintah `ros2 launch fp_robotika warehouse_bringup.launch.py` dijamin langsung berjalan mulus saat dinilai.

### B. Dependensi, Clean Build & Dokumentasi (`package.xml`, `README.md`, `scripts/`)

1. **Lengkapi daftar paket `apt` di `README.md` (dan `<exec_depend>` di `package.xml` jika relevan):**
   - `ros-jazzy-joint-trajectory-controller` — **wajib** untuk `joint_group_effort_controller` Go2, tetapi tidak tercantum di `package.xml` repo upstream sehingga `rosdep install` melewatkannya.
   - `ros-jazzy-ros2controlcli` — dipakai oleh `unitree_go2_launch.py` saat menjalankan `ros2 control list_controllers`.
   - `ros-jazzy-pointcloud-to-laserscan` — wajib jika `robot_mode:=go2` memakai konversi `PointCloud2 → LaserScan`.
2. **Catatan performa WSL 2 di `README.md` (opsional, membantu evaluator):**
   - Di WSL 2, `gpu_lidar` lewat `GALLIUM_DRIVER=d3d12` bisa menjatuhkan RTF hingga ~10%; mematikan `GALLIUM_DRIVER=d3d12` (render CPU `llvmpipe`) menghasilkan RTF stabil `~0.71–0.78`.
   - Untuk merekam video demo yang lebih ringan, gunakan `rviz:=false` atau split-screen dengan percepatan ~1.8×–2× (1 lap penuh ±5 menit wall-time → pas di bawah batas 3 menit).
3. **Verifikasi akhir pasca merge Dev 5 & Dev 6:**
   - Jalankan `bash src/fp_robotika/scripts/verify_clean_build.sh` di lingkungan bersih (`dependencies.repos` sudah di-pin ke commit tetap).
   - Pastikan seluruh test (`colcon test --packages-select fp_robotika`) dan lint (`ament_flake8`, `ament_pep257`) lulus 100%.
   - Lengkapi placeholder screenshot (Gazebo isometrik + RViz2 SLAM & markers) dan tautan video demo maks. 3 menit di `README.md`.
