# Agent Instruction — Dev 5: SLAM Toolbox, Nav2 Stack & RViz2 Visualization

## Konteks Proyek
Kamu adalah **Dev 5** pada proyek ROS 2 Jazzy + Gazebo Harmonic **`fp-robotika`** (Ubuntu 24.04).
Tugasmu mengonfigurasi **SLAM Toolbox (online async mapping)**, menyetel parameter **Nav2** sesuai footprint quadruped Unitree Go2, merekam & menyimpan **peta gudang kustom (`maps/warehouse_map.yaml` + `.pgm`)**, serta menyempurnakan preset visualisasi **RViz2 (`rviz/warehouse.rviz`)**.

## Branch & Batas File (Strict Ownership)
- **Branch Git:** `feat/slam-nav2`
- **File yang BOLEH diubah/dibuat:**
  - `src/fp_robotika/config/slam_params.yaml`
  - `src/fp_robotika/config/nav2_params.yaml`
  - `src/fp_robotika/launch/slam.launch.py`
  - `src/fp_robotika/maps/warehouse_map.yaml` dan `src/fp_robotika/maps/warehouse_map.pgm`
  - `src/fp_robotika/rviz/warehouse.rviz`
- **JANGAN ubah file milik dev lain:** `launch/warehouse_bringup.launch.py`, `fp_robotika/*.py`, `worlds/*`, `models/*`, `config/reactive_params.yaml`, `config/mission_waypoints.yaml`.

## Kontrak Antarmuka
- **Input:** `/scan` (`LaserScan`), `/odom` (`Odometry`), TF `odom -> base_link`, `/clock` (`use_sim_time: true`).
- **Output:** `/map` (`OccupancyGrid`), TF `map -> odom`, serta preset RViz2 yang menampilkan `Map`, `LaserScan`, `TF`, `RobotModel`, dan `/mission_markers`.

---

## Rencana Pengerjaan (Per Plan = Per Commit)

### Plan 1 — Verifikasi & Tuning `slam_params.yaml` dan `slam.launch.py` di ROS 2 Jazzy
**Yang harus dikerjakan:**
1. Checkout branch `feat/slam-nav2` dari `main`.
2. Jalankan simulasi dengan SLAM aktif dan periksa apakah `slam_toolbox` membentuk peta `/map` dan mem-publish TF `map -> odom` tanpa error transform atau *message filter queue full*:
   ```bash
   colcon build --symlink-install --packages-select fp_robotika
   source install/setup.bash
   ros2 launch fp_robotika warehouse_bringup.launch.py enable_slam:=true rviz:=true
   ```
3. Tuning parameter di `src/fp_robotika/config/slam_params.yaml`:
   - Pastikan `max_laser_range` sesuai jangkauan LiDAR aktual (mis. `10.0`–`12.0 m`).
   - Tuning `minimum_travel_distance`, `minimum_travel_heading`, dan `map_update_interval` agar peta gudang tajam (dinding lurus, kolom mezzanine & rak terlihat tegas, tidak double-wall saat robot berbelok).
4. Pastikan `src/fp_robotika/launch/slam.launch.py` mendukung argumen `use_sim_time` dan `slam_params_file` (serta opsional mode `mapping` vs `localization`).

**Aturan Commit Plan 1:**
```bash
git add src/fp_robotika/config/slam_params.yaml src/fp_robotika/launch/slam.launch.py
git commit -m "feat(slam): tune slam_toolbox online async parameters for warehouse map"
```

---

### Plan 2 — Rekam & Simpan Peta Gudang Kustom (`maps/warehouse_map`)
**Yang harus dikerjakan:**
1. Jalankan simulasi dan biarkan robot berkeliling seluruh lorong gudang (baik lewat mode patroli otomatis maupun teleop `teleop_twist_keyboard` dengan `enable_reactive:=false enable_mission:=false`) sampai seluruh perimeter gudang, kolom mezzanine, rak, dan area obstacle terpetakan penuh dan bersih.
2. Simpan peta ke folder `src/fp_robotika/maps/`:
   ```bash
   ros2 run nav2_map_server map_saver_cli -f src/fp_robotika/maps/warehouse_map
   ```
3. Buka `src/fp_robotika/maps/warehouse_map.pgm` untuk memeriksa kualitas visual peta secara langsung (dinding tidak miring/terpotong, area bebas berwarna putih bersih, obstacle hitam tegas). Jika masih blur, ulangi mapping dengan kecepatan pelan (`0.3 m/s`).
4. Validasi `warehouse_map.yaml` (pastikan `image: warehouse_map.pgm`, `resolution: 0.05`).

**Aturan Commit Plan 2:**
```bash
git add src/fp_robotika/maps/warehouse_map.yaml src/fp_robotika/maps/warehouse_map.pgm
git commit -m "feat(maps): save generated SLAM occupancy map of warehouse mezzanine"
```

---

### Plan 3 — Sempurnakan `nav2_params.yaml` untuk Footprint Unitree Go2 di ROS 2 Jazzy
**Yang harus dikerjakan:**
1. Tinjau `src/fp_robotika/config/nav2_params.yaml` dan lengkapi bagian yang dibutuhkan `nav2_bringup` pada **ROS 2 Jazzy** (termasuk `amcl`, `map_server`, `behavior_server`, `velocity_smoother`, `collision_monitor` jika diaktifkan oleh bringup default Jazzy).
2. Pastikan dimensi footprint (`footprint: "[[0.36, 0.20], [0.36, -0.20], [-0.36, -0.20], [-0.36, 0.20]]"` atau `robot_radius: 0.40`) dan `inflation_radius` (`0.50–0.55 m`) cukup aman melewati lorong gudang tanpa membuat lorong terlihat tertutup di costmap.
3. Uji jalankan Nav2 dengan peta yang sudah disimpan (jika ingin mendukung mode Nav2 Goal di RViz2):
   ```bash
   ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true params_file:=src/fp_robotika/config/nav2_params.yaml
   ```
4. Validasi syntax YAML `nav2_params.yaml`.

**Aturan Commit Plan 3:**
```bash
git add src/fp_robotika/config/nav2_params.yaml
git commit -m "feat(nav2): complete ROS 2 Jazzy Nav2 parameters for Go2 warehouse footprint"
```

---

### Plan 4 — Poles Preset Visualisasi `rviz/warehouse.rviz`
**Yang harus dikerjakan:**
1. Buka RViz2 dengan preset `src/fp_robotika/rviz/warehouse.rviz` saat simulasi berjalan.
2. Tambahkan/rapikan display berikut agar tampilan demo sangat informatif:
   - `Grid`
   - `TF` (axes kecil, rapi)
   - `RobotModel` (`/robot_description`)
   - `Map` (`/map`)
   - `LaserScan` (`/scan`, warna merah terang, size `0.06`)
   - `MarkerArray` (`/mission_markers` dari Dev 4)
   - `Path` (`/plan`, jika Nav2 aktif)
3. Atur sudut kamera default (`Orbit` view) agar langsung menyorot keseluruhan layout gudang dari atas serong, lalu simpan ulang ke `src/fp_robotika/rviz/warehouse.rviz`.

**Aturan Commit Plan 4:**
```bash
git add src/fp_robotika/rviz/warehouse.rviz
git commit -m "feat(rviz): configure warehouse visualization preset with map, scan, and markers"
```

---

## Checklist Sebelum Push & Open Pull Request
- [ ] Peta `maps/warehouse_map.yaml` & `maps/warehouse_map.pgm` bersih dan akurat mencerminkan layout gudang.
- [ ] `slam_toolbox` berjalan mulus tanpa error TF di ROS 2 Jazzy.
- [ ] `rviz/warehouse.rviz` langsung menampilkan peta, LiDAR scan, dan patrol markers tanpa perlu tambah display manual.
- [ ] Push branch `feat/slam-nav2` dan buka PR ke `main`.
- [ ] Siapkan screenshot peta SLAM 2D (`warehouse_map.pgm` & RViz2 live mapping) untuk `README.md` dan slide.
