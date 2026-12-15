# Autonomous Racing Final Project — Track 1 (`Track1_F1Tenth`)

- **Student:** NEBIR (Nevir Nafiz Molla)
- **Course:** Autonomous Vehicle (01분반) — Final Project
- **Assigned Track:** Group 1 — `Track1_F1Tenth.fbx`
- **Simulator & Stack:** AutoDRIVE Simulator (F1TENTH, Unity `2022.3.52f1` custom Track 1 build) + ROS 2 Humble

---

## Repository Structure

```text
final_project/
├── mapping/            # SLAM Toolbox launch file, parameters & TF bridge
├── maps/               # Occupancy grid maps (Track1_Exact.pgm/.yaml, Track1_Map.pgm/.yaml)
├── path_planning/      # Wall-clearance Dijkstra global path planner
├── path_smoothing/     # PCHIP spline path smoother
├── waypoints/          # Raw Dijkstra (raw_path.csv) and smoothed PCHIP (smoothed_path.csv) paths
├── controller/         # Individual Pure Pursuit + PID lap controller (nebir_lap_controller.py)
├── scripts/            # Latched path player, test/rosbag runner, video renderer & visualizer
├── videos/             # Recorded lap-timing & planning/smoothing videos
├── docs/               # Trajectory comparison & verification plots
├── rosbags/            # Recorded ROS 2 bags (Test 1, Test 2 & Two-Car Race)
└── rosbags_csv/        # Exported CSV telemetry from rosbags (ips, imu, steering, throttle)
```

---

## 1. Mapping

- **Code:** [`mapping/mapping.launch.py`](mapping/mapping.launch.py), [`mapping/slam_toolbox_params.yaml`](mapping/slam_toolbox_params.yaml), [`mapping/tf_bridge.py`](mapping/tf_bridge.py), [`maps/rasterize_track1_fbx.py`](maps/rasterize_track1_fbx.py)
- **Outputs:** [`maps/Track1_Map.pgm`](maps/Track1_Map.pgm) / [`.yaml`](maps/Track1_Map.yaml) (SLAM) and [`maps/Track1_Exact.pgm`](maps/Track1_Exact.pgm) / [`.yaml`](maps/Track1_Exact.yaml) (exact wall rasterization at `0.05 m/pixel`).
- **Explanation:**
  - `tf_bridge.py` bridges AutoDRIVE's `/autodrive/f1tenth_1/ips` (position) and `/autodrive/f1tenth_1/imu` (orientation) into the ROS 2 `odom -> base_link` transform while `slam_toolbox` (`async_slam_toolbox_node`) fuses `/autodrive/f1tenth_1/lidar` scans into a 2D occupancy grid.
  - To guarantee zero scan-matching drift on Track 1's tight hairpins, we also rasterized the exact `Barreras_Collider` mesh from `Track1_F1Tenth.fbx` at `0.05 m/cell` into `Track1_Exact.pgm` / `.yaml` (aligned in ROS coordinates: `ros_x = unity_z`, `ros_y = -unity_x`).

---

## 2. Global Path Planning — Dijkstra

- **Code:** [`path_planning/dijkstra_planner.py`](path_planning/dijkstra_planner.py)
- **Output:** [`waypoints/raw_path.csv`](waypoints/raw_path.csv)
- **Explanation:**
  - Loads `maps/Track1_Exact.yaml` and computes the **Euclidean Distance Transform (EDT)** `dist_m` to the nearest wall in meters.
  - Inflates obstacles by `min_clearance = 0.45 m` (vehicle half-width `~0.15 m` + `0.30 m` safety margin) so the planned path is guaranteed collision-free.
  - Runs **8-connected Dijkstra's algorithm** with a centerline wall-clearance cost penalty `0.8 / (dist_m^2 + 0.04)` and a virtual start-line gate across `Linea_Meta` `(4.22, 2.42)` to force a complete 360° closed-loop path around Track 1.

---

## 3. Path Smoothing — PCHIP

- **Code:** [`path_smoothing/pchip_smoother.py`](path_smoothing/pchip_smoother.py)
- **Output:** [`waypoints/smoothed_path.csv`](waypoints/smoothed_path.csv) (399 unique closed-loop waypoints, `0.116 m` average spacing)
- **Explanation:**
  - Downsamples the grid-staircase Dijkstra path (`downsample_step = 8`) to remove pixel-level jaggedness while preserving corner geometry.
  - Parameterizes the path by cumulative arc length `s` and applies **Piecewise Cubic Hermite Interpolating Polynomial (`scipy.interpolate.PchipInterpolator`)** to produce a `C1`-continuous, overshoot-free racing line.
  - Unlike cubic splines, PCHIP preserves monotonicity and never overshoots into track walls on sharp hairpins.

![Track 1 Trajectory Comparison](docs/trajectory_comparison.png)

---

## 4. Individual Trajectory Tracking Controller — Pure Pursuit + PID

- **Code:** [`controller/nebir_lap_controller.py`](controller/nebir_lap_controller.py), [`scripts/path_player.py`](scripts/path_player.py)
- **Explanation:**
  - **Latched Path Delivery:** `path_player.py` publishes `/planned_path` once with `TRANSIENT_LOCAL` QoS; `nebir_lap_controller.py` subscribes to it and tracks progress using a **forward-only sliding search window** (`search_window = 40`).
  - **Lateral Control (Adaptive Pure Pursuit):** Computes look-ahead distance linearly scaled with vehicle speed (`lookahead ∈ [lookahead_min, lookahead_max]`), interpolates the exact look-ahead goal point on the PCHIP path, transforms it into the vehicle frame, and computes Ackermann steering `δ = atan(L * 2 * y_local / l_d^2)`. Includes a gentle LiDAR side-clearance guard (`< 0.28 m`).
  - **Longitudinal Control (Curvature-Preview + PI Speed Control):** Previews upcoming path curvature over `~1.8 m` ahead to compute a curvature-aware target speed `v_target = base_speed / (1 + 0.85 * κ_eff)`, then tracks `v_target` via feedforward + PI throttle control with 50 Hz kinematic dead-reckoning between IPS updates.
  - **Automatic Lap Timing:** Detects final-to-first waypoint index wraps (`398 -> 0`) after crossing the start/finish line, logs each lap time and the fastest lap time, and brakes cleanly to a stop upon reaching `target_laps`.

### Controller Profiles

| Profile | Target Speed (`m/s`) | Look-Ahead (`m`) | Max Throttle | Purpose |
| :--- | :---: | :---: | :---: | :--- |
| **`stability`** | `1.40 – 2.60` | `0.90 – 1.55` | `0.110` | Test 1: 10 collision-free laps |
| **`fast`** | `1.70 – 3.60` | `1.05 – 1.85` | `0.160` | Test 2: Fastest lap optimization |

---

## 5. Official Test Results & Videos

### Test 1 — 10 Laps Without Collision (`stability` profile)
- **Video:** [`videos/test1_10_laps_stability.webm`](videos/test1_10_laps_stability.webm)
- **Rosbag:** `rosbags/stability_20261213_190322`
- **Collisions:** **0** (all 10 laps completed cleanly within `0.340 s` spread)
- **Fastest Lap (Test 1):** **`42.580 s`** (Lap 1)

| Lap | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Time (s)** | **42.580** | 42.920 | 42.880 | 42.760 | 42.820 | 42.760 | 42.600 | 42.640 | 42.600 | 42.820 |

### Test 2 — Fastest Lap (`fast` profile)
- **Video:** [`videos/test2_fastest_lap.webm`](videos/test2_fastest_lap.webm)
- **Rosbag:** `rosbags/fast_20261213_185711`
- **Collisions:** **0**
- **Fastest Lap (Test 2):** **`32.120 s`** (Lap 1)

| Lap | 1 | 2 | 3 |
| :---: | :---: | :---: | :---: |
| **Time (s)** | **32.120** | 32.400 | 32.160 |

### Bonus — One-Simulator Two-Car Race & Collision-Free Overtaking (10 Solo + 10 Race Laps)
- **Code:** [`bridge/two_car_bridge.py`](bridge/two_car_bridge.py), [`controller/two_car_race_controller.py`](controller/two_car_race_controller.py), [`scripts/runtrack1_race.sh`](scripts/runtrack1_race.sh)
- **Video:** [`videos/two_car_overtaking_10laps.webm`](videos/two_car_overtaking_10laps.webm)
- **Summary Data:** [`docs/two_car_race_summary.json`](docs/two_car_race_summary.json)
- **Rosbag:** `rosbags/two_car_race_20261213_211836`
- **Phase 1 (Solo, 10 laps):** Car 1 completed 10 laps alone (Fastest: **`35.080 s`**).
- **Phase 2 & 3 (Two-Car Race, 10 laps each inside ONE `Track1_TwoCar_Sim`):** Car 1 (Best: **`28.240 s`**) and Car 2 (Best: **`26.100 s`**) raced 10 laps side by side with **8 clean overtakes**:

| # | Lap | Overtaking Car | Overtaken Car | Overtaking Speed (`m/s`) | Overtaken Speed (`m/s`) | Min Clearance (`m`) |
| :-: | :-: | :---: | :---: | :---: | :---: | :---: |
| 1 | 1 | Car 2 | Car 1 | 0.76 | 0.80 | 0.27 |
| 2 | 2 | Car 1 | Car 2 | 1.56 | 1.14 | 0.44 |
| 3 | 3 | Car 2 | Car 1 | 1.42 | 0.97 | 0.27 |
| 4 | 4 | Car 1 | Car 2 | 2.18 | 1.64 | 0.47 |
| 5 | 5 | Car 2 | Car 1 | 1.37 | 0.79 | 0.26 |
| 6 | 8 | Car 1 | Car 2 | 0.86 | 0.81 | 0.30 |
| 7 | 9 | Car 2 | Car 1 | 1.67 | 1.02 | 0.28 |
| 8 | 10 | Car 1 | Car 2 | 2.53 | 1.65 | 0.48 |

- **Run Two-Car Demo (1 command):** `runtrack1_race` (or `./scripts/runtrack1_race.sh 10 10`)

---

## 6. How to Run

Open a terminal (`Ctrl + Alt + T`) and copy-paste the command you want to run:

**Test 1 — Single car, 10 collision-free laps (`stability` profile):**
```bash
runtrack1
```

**Test 2 — Single car, Fastest lap (`fast` profile):**
```bash
runtrack1 fast
```

**Bonus — 1-car 10 solo laps followed by 2-car 10-lap overtaking race (inside one simulator):**
```bash
runtrack1_race
```


---

## 7. Average Speed & Velocity Summary (`Track1_F1Tenth` = `46.23 m`)

| Test / Car | Lap Time | Average Speed (`m/s`) | Average Speed (`km/h`) | Net Closed-Lap Velocity |
| :--- | :---: | :---: | :---: | :---: |
| **Test 1 — Solo (`stability`, 10-lap avg)** | `42.74 s` | `1.08 m/s` | `3.89 km/h` | `0.00 m/s` (closed loop) |
| **Test 2 — Solo (`fast`, best lap)** | `32.12 s` | `1.44 m/s` | `5.18 km/h` | `0.00 m/s` (closed loop) |
| **Two-Car Race — Car 1 (best lap)** | `28.24 s` | `1.64 m/s` | `5.89 km/h` | `0.00 m/s` (closed loop) |
| **Two-Car Race — Car 2 (best lap)** | `26.10 s` | `1.77 m/s` | `6.38 km/h` | `0.00 m/s` (closed loop) |


---

## 8. YouTube Demo Video

- **Full Project Video:** https://youtu.be/PiRFI_mhBcQ
