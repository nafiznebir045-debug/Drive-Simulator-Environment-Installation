# Autonomous Racing Final Project — Track 1 (`Track1_F1Tenth`)

- **Student:** NEBIR NAFIZ MOLLAH (20251576)
- **Course:** Autonomous Vehicle (01분반) — Final Project
- **Assigned Track:** Group 1 — `Track1_F1Tenth.fbx`
- **Simulator & Stack:** AutoDRIVE Simulator (F1TENTH, Unity `2022.3.52f1` custom Track 1 build) + ROS 2 Humble

This project develops a map-based racing pipeline for the F1TENTH vehicle in the AutoDRIVE simulator. Its objectives are ten consecutive laps without wall contact (Test 1), the fastest valid lap (Test 2), and collision-free overtaking in a two-car race.

> **Project status:** The repository includes dedicated folders for all four assignment components (`mapping/`, `path_planning/`, `path_smoothing/`, `controller/`), full Python/ROS 2 source code, detailed line-referenced explanations, recorded ROS 2 bags (`rosbags/`), exported telemetry CSVs (`rosbags_csv/`), and test videos (`videos/`).

---

## Assignment — explanations and source code (40 points)

The four required technical sections are indexed directly below. Click any **Required category** folder to browse all code files used for that task, or click an **Explanation** or **Code** link to jump straight to the walkthrough and source.

| Required category | Explanation | Code | Source status |
| :--- | :--- | :--- | :--- |
| **[Mapping (10)](mapping/)** | [Map representation and processing](#mapping--map-representation-and-processing) ([folder guide](mapping/README.md)) | [`mapping.launch.py`](mapping/mapping.launch.py), [`slam_toolbox_params.yaml`](mapping/slam_toolbox_params.yaml), [`tf_bridge.py`](mapping/tf_bridge.py), [`explore_track.py`](mapping/explore_track.py), [`rasterize_track1_fbx.py`](mapping/rasterize_track1_fbx.py) | Verified SLAM Toolbox setup + exact FBX wall rasterization (`0.05 m/px`) |
| **[Path planning (10)](path_planning/)** | [Wall-clearance Dijkstra algorithm](#path-planning--wall-clearance-dijkstra-algorithm) ([folder guide](path_planning/README.md)) | [`dijkstra_planner.py`](path_planning/dijkstra_planner.py), [`visualize_path.py`](path_planning/visualize_path.py) | Verified EDT (`0.45 m` clearance) + 8-connected Dijkstra planner |
| **[Path smoothing (10)](path_smoothing/)** | [PCHIP spline and loop closure](#path-smoothing--pchip-spline-and-loop-closure) ([folder guide](path_smoothing/README.md)) | [`pchip_smoother.py`](path_smoothing/pchip_smoother.py) | Verified `C¹`-continuous 400-point closed trajectory |
| **[Control (10)](controller/)** | [Adaptive Pure Pursuit and PID](#control--adaptive-pure-pursuit-and-pid) ([folder guide](controller/README.md)) | [`nebir_lap_controller.py`](controller/nebir_lap_controller.py), [`path_player.py`](controller/path_player.py), [`two_car_race_controller.py`](controller/two_car_race_controller.py), [`two_car_overtaking_controller.py`](controller/two_car_overtaking_controller.py), [`two_car_common.py`](controller/two_car_common.py) | Verified 10-lap stability (`0` collisions), fast lap & 2-car overtaking |

---

## Detailed code explanations

Each walkthrough includes excerpts from the checked-in Python and configuration files, direct source-line links, inputs and outputs, and explanations of individual functions and decisions.

| Assignment component | Folder | Detailed code walkthrough |
| :--- | :--- | :--- |
| **Mapping (10)** | [`mapping/`](mapping/) | [SLAM Toolbox, LiDAR-synced TF bridge, Follow-the-Gap explorer & FBX wall rasterizer](#mapping--map-representation-and-processing) |
| **Path planning (10)** | [`path_planning/`](path_planning/) | [EDT wall-clearance inflation, virtual start-line gate & 8-connected Dijkstra](#path-planning--wall-clearance-dijkstra-algorithm) |
| **Path smoothing (10)** | [`path_smoothing/`](path_smoothing/) | [Grid-staircase downsampling, arc-length PCHIP interpolation & loop closure](#path-smoothing--pchip-spline-and-loop-closure) |
| **Control (10)** | [`controller/`](controller/) | [Latched `/planned_path`, 50 Hz dead-reckoning, Adaptive Pure Pursuit & PI speed control](#control--adaptive-pure-pursuit-and-pid) |

---

### Mapping — Map representation and processing

- **Folder:** [`mapping/`](mapping/) (full standalone guide: [`mapping/README.md`](mapping/README.md))
- **Inputs:** `/autodrive/f1tenth_1/lidar` (`LaserScan`), `/autodrive/f1tenth_1/ips` (`Point`), `/autodrive/f1tenth_1/imu` (`Imu`), and 3D `Barreras_Collider` wall triangles in [`maps/track1_walls.csv`](maps/track1_walls.csv)
- **Outputs:** [`maps/Track1_Map.pgm`](maps/Track1_Map.pgm) / [`.yaml`](maps/Track1_Map.yaml) (SLAM), [`maps/Track1_Exact.pgm`](maps/Track1_Exact.pgm) / [`.yaml`](maps/Track1_Exact.yaml) (exact rasterized occupancy grid at `0.05 m/px`), and [`waypoints/track1_mapping_ips.csv`](waypoints/track1_mapping_ips.csv)

#### Key functions and decisions
1. **LiDAR-timestamp-synced TF broadcasting ([`OdomTfBridge._lidar_cb`](mapping/tf_bridge.py#L39-L65)):** AutoDRIVE publishes IPS, IMU, and LiDAR separately without a ROS TF tree. [`tf_bridge.py`](mapping/tf_bridge.py#L42-L65) stamps both `odom -> f1tenth_1` (IPS `x, y` + IMU quaternion) and the static `f1tenth_1 -> lidar` mount offset (`x = 0.2733 m, z = 0.096 m`) using `msg.header.stamp` from the incoming `LaserScan` so `slam_toolbox` never rejects scans for TF timing mismatch.
2. **Online SLAM configuration ([`mapping.launch.py`](mapping/mapping.launch.py#L7-L24), [`slam_toolbox_params.yaml`](mapping/slam_toolbox_params.yaml#L4-L46)):** Launches `tf_bridge.py` and `async_slam_toolbox_node` using `CeresSolver` (`SPARSE_NORMAL_CHOLESKY`, `LEVENBERG_MARQUARDT`), `resolution: 0.05`, `max_laser_range: 10.0`, and `do_loop_closing: true`.
3. **Autonomous mapping driver ([`TrackExplorer._lidar_cb`](mapping/explore_track.py#L71-L142)):** Applies a `±85°` front LiDAR mask and a `25`-ray safety bubble around the nearest obstacle ([`L106-L111`](mapping/explore_track.py#L106-L111)), selects the longest gap where `range > 1.0 m` ([`L113-L133`](mapping/explore_track.py#L113-L133)), and logs IPS coordinates until a full loop completes.
4. **Exact FBX wall rasterization ([`rasterize_track1_fbx.py`](mapping/rasterize_track1_fbx.py#L14-L70)):** To eliminate scan-matching drift on Track 1's tight hairpins, wall triangle edges from `Barreras_Collider` are sampled at `t ∈ {0.0, 0.25, 0.5, 0.75, 1.0}`, filtered to car/LiDAR height (`0.02–0.60 m`), mapped from Unity to ROS coordinates, and flipped vertically for PGM export:

```python
# mapping/rasterize_track1_fbx.py (lines 32-50)
mask = (pts[:, 1] >= 0.02) & (pts[:, 1] <= 0.60)
pts = pts[mask]

ros_x = pts[:, 2]
ros_y = -pts[:, 0]
...
grid = np.full((h, w), 254, dtype=np.uint8)
grid[rows, cols] = 0
```

![Track 1 SLAM Map (RViz)](maps/Track1_SLAM_RViz.png)

---

### Path planning — Wall-clearance Dijkstra algorithm

- **Folder:** [`path_planning/`](path_planning/) (full standalone guide: [`path_planning/README.md`](path_planning/README.md))
- **Inputs:** [`maps/Track1_Exact.yaml`](maps/Track1_Exact.yaml) and [`maps/Track1_Exact.pgm`](maps/Track1_Exact.pgm)
- **Outputs:** [`waypoints/raw_path.csv`](waypoints/raw_path.csv) (discrete centerline-weighted 8-connected loop)

#### Key functions and decisions
1. **Map loading & metric conversions ([`load_map`](path_planning/dijkstra_planner.py#L18-L27), [`world_to_grid`](path_planning/dijkstra_planner.py#L30-L33), [`grid_to_world`](path_planning/dijkstra_planner.py#L36-L39)):** Reads the YAML resolution (`0.05 m`) and origin, flips the PGM rows so row `0` aligns with `origin[1]`, and classifies cells `< 128` as occupied barriers.
2. **Euclidean Distance Transform & safety inflation ([`main`](path_planning/dijkstra_planner.py#L108-L114)):** Computes `dist_m = distance_transform_edt(~occupied) * resolution` and blocks every cell within `min_clearance = 0.45 m` of any wall (F1TENTH half-width `~0.15 m` + `0.30 m` safety buffer).
3. **Virtual start-line gate ([`main`](path_planning/dijkstra_planner.py#L115-L132)):** Places a 3-row virtual barrier across `Linea_Meta` at `(4.22, 2.42)` between inner and outer walls, sets `start_rc` just ahead (`gate_row - 6`) and `goal_rc` just behind (`gate_row + 6`), and appends `start_rc` at the end so Dijkstra is forced to complete a full 360° loop instead of taking a 1-cell backward shortcut.
4. **Centerline-weighted 8-connected Dijkstra ([`dijkstra_centered`](path_planning/dijkstra_planner.py#L53-L98)):** Uses cardinal cost `1.0` and diagonal cost `1.4142` scaled by a centerline penalty so paths avoid wall edges:

```python
# path_planning/dijkstra_planner.py (lines 62 & 82)
cell_penalty = 0.8 / (dist_m ** 2 + 0.04)
...
nd = d + step_cost * (1.0 + cell_penalty[vr, vc])
```

5. **Live path & telemetry overlay ([`PathVisualizer`](path_planning/visualize_path.py#L30-L90)):** Publishes `/raw_path` and `/smoothed_path` (`nav_msgs/Path`) and plots both over `Track1_Exact.pgm` alongside the live `/autodrive/f1tenth_1/ips` vehicle position.

---

### Path smoothing — PCHIP spline and loop closure

- **Folder:** [`path_smoothing/`](path_smoothing/) (full standalone guide: [`path_smoothing/README.md`](path_smoothing/README.md))
- **Inputs:** [`waypoints/raw_path.csv`](waypoints/raw_path.csv)
- **Outputs:** [`waypoints/smoothed_path.csv`](waypoints/smoothed_path.csv) (`400` resampled points; `399` unique closed-loop waypoints at `~0.116 m` spacing)

#### Key functions and decisions
1. **Staircase downsampling ([`smooth_path_pchip`](path_smoothing/pchip_smoother.py#L21-L29)):** Subsamples the `0.05 m` grid-staircase Dijkstra polyline every `downsample_step = 8` indices while explicitly retaining the final closing vertex (`idx[-1] != len(xs) - 1`) to preserve closed-loop continuity.
2. **Arc-length parameterization & PCHIP ([`smooth_path_pchip`](path_smoothing/pchip_smoother.py#L31-L41)):** Parameterizes `x(s)` and `y(s)` by cumulative Euclidean arc length `s` and interpolates `400` evenly spaced samples with `scipy.interpolate.PchipInterpolator`. Unlike standard cubic splines, PCHIP preserves monotonicity between waypoints and avoids overshoot into track walls on sharp hairpins:

```python
# path_smoothing/pchip_smoother.py (lines 32-40)
ds = np.hypot(np.diff(x_sub), np.diff(y_sub))
s = np.concatenate(([0.0], np.cumsum(ds)))

pchip_x = PchipInterpolator(s, x_sub)
pchip_y = PchipInterpolator(s, y_sub)

s_dense = np.linspace(0.0, s[-1], num_points)
x_smooth = pchip_x(s_dense)
y_smooth = pchip_y(s_dense)
```

![Track 1 Trajectory Comparison](docs/trajectory_comparison.png)

---

### Control — Adaptive Pure Pursuit and PID

- **Folder:** [`controller/`](controller/) (full standalone guide: [`controller/README.md`](controller/README.md))
- **Inputs:** `/planned_path` (`nav_msgs/Path`, latched), `/autodrive/f1tenth_1/ips` (`Point`), `/autodrive/f1tenth_1/imu` (`Imu`), `/autodrive/f1tenth_1/lidar` (`LaserScan`)
- **Outputs:** `/autodrive/f1tenth_1/steering_command` (`Float32`) and `/autodrive/f1tenth_1/throttle_command` (`Float32`)

#### Key functions and decisions
1. **Latched path delivery & closure deduplication ([`path_player.py`](controller/path_player.py#L24-L68)):** [`load_waypoints`](controller/path_player.py#L24-L33) drops the duplicate final vertex (`hypot(pts[0] - pts[-1]) < 1e-3`) so index `398 -> 0` wraps cleanly across the start/finish line; [`PathPlayer`](controller/path_player.py#L36-L68) publishes `/planned_path` once with `TRANSIENT_LOCAL` QoS.
2. **Forward-only progress & wrap lap timing ([`_init_path_index`](controller/nebir_lap_controller.py#L272-L290), [`_advance_index`](controller/nebir_lap_controller.py#L292-L334)):** Aligns waypoint traversal direction to the car's initial heading, advances within `search_window = 40` waypoints forward (`~4.6 m`), detects lap completion when `new_idx < self.wp_idx` after `progress_since_lap >= n // 2`, and triggers a controlled brake-to-zero sequence upon reaching `target_laps` ([`L392-L399`](controller/nebir_lap_controller.py#L392-L399)).
3. **50 Hz kinematic dead-reckoning & Adaptive Pure Pursuit ([`_control_loop`](controller/nebir_lap_controller.py#L452-L501), [`_find_lookahead_point`](controller/nebir_lap_controller.py#L336-L354)):** Predicts `(x_pred, y_pred, yaw_pred, speed_pred)` between IPS updates, scales look-ahead linearly with speed inside `[lookahead_min, lookahead_max]`, interpolates the exact look-ahead goal point, and computes Ackermann steering with a gentle LiDAR side-clearance guard (`< 0.28 m`):

```python
# controller/nebir_lap_controller.py (lines 483-500)
lookahead = self.lookahead_min + speed_frac * (self.lookahead_max - self.lookahead_min)
target = self._find_lookahead_point(px, py, lookahead)
...
curvature = 2.0 * local_y / ld_sq
steer_angle = math.atan(self.wheelbase * curvature)
steer_norm = steer_angle / self.max_steer

if self.left_min < 0.28:
    steer_norm -= 0.45 * (0.28 - self.left_min) / 0.28
if self.right_min < 0.28:
    steer_norm += 0.45 * (0.28 - self.right_min) / 0.28
```

4. **Curvature-preview + feedforward/PI speed control ([`_preview_curvature`](controller/nebir_lap_controller.py#L356-L371), [`_control_loop`](controller/nebir_lap_controller.py#L502-L523)):** Samples upcoming curvature over `~1.8 m` ahead to compute `target_speed = clip(base_speed / (1.0 + 0.85 * eff_curv), min_speed, base_speed)` and regulates throttle via `ff_gain * target_speed + kp * err + ki * integral_err`.
5. **Two-car racing & overtaking ([`two_car_race_controller.py`](controller/two_car_race_controller.py), [`two_car_overtaking_controller.py`](controller/two_car_overtaking_controller.py), [`two_car_common.py`](controller/two_car_common.py)):** Extends the same Pure Pursuit + PI controller with staggered grid poses, wall-clearance-checked lateral overtaking offsets, yielding, and rear-end speed guarding.

#### Controller Profiles

| Profile | Target Speed (`m/s`) | Look-Ahead (`m`) | Max Throttle | Purpose |
| :--- | :---: | :---: | :---: | :--- |
| **`stability`** | `1.40 – 2.60` | `0.90 – 1.55` | `0.110` | Test 1: 10 collision-free laps |
| **`fast`** | `1.70 – 3.60` | `1.05 – 1.85` | `0.160` | Test 2: Fastest lap optimization |

---

## Repository Structure

```text
final_project/
├── mapping/            # SLAM Toolbox launch, params, TF bridge, explorer & FBX wall rasterizer
├── path_planning/      # Wall-clearance Dijkstra global path planner & live visualizer
├── path_smoothing/     # PCHIP spline path smoother
├── controller/         # Pure Pursuit + PID lap controllers, latched path_player & 2-car race
├── maps/               # Occupancy grid map assets (Track1_Exact.pgm/.yaml, Track1_Map.pgm/.yaml)
├── waypoints/          # Raw Dijkstra (raw_path.csv) and smoothed PCHIP (smoothed_path.csv) paths
├── bridge/             # One-simulator two-car AutoDRIVE <-> ROS 2 bridge
├── unity/              # Unity Track 1 two-car scene & co-simulation C# scripts
├── scripts/            # Test/rosbag runners, video renderers & RViz config
├── videos/             # Recorded lap-timing & planning/smoothing videos
├── docs/               # Trajectory comparison, verification plots & race summary JSON
├── rosbags/            # Recorded ROS 2 bags (Test 1, Test 2 & Two-Car Race)
└── rosbags_csv/        # Exported CSV telemetry from rosbags (ips, imu, steering, throttle)
```

---

## Official Test Results & Videos

### Test 1 — 10 Laps Without Collision (`stability` profile)
- **Video:** [`videos/test1_10_laps_stability.webm`](videos/test1_10_laps_stability.webm)
- **Rosbag:** [`rosbags/stability_20261213_214934`](rosbags/stability_20261213_214934)
- **Collisions:** **0** (all 10 laps completed cleanly within `0.340 s` spread)
- **Fastest Lap (Test 1):** **`42.580 s`** (Lap 1)

| Lap | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Time (s)** | **42.580** | 42.920 | 42.880 | 42.760 | 42.820 | 42.760 | 42.600 | 42.640 | 42.600 | 42.820 |

### Bonus — One-Simulator Two-Car Race & Collision-Free Overtaking (10 Solo + 10 Race Laps)
- **Code:** [`bridge/two_car_bridge.py`](bridge/two_car_bridge.py), [`controller/two_car_race_controller.py`](controller/two_car_race_controller.py), [`scripts/runtrack1_race.sh`](scripts/runtrack1_race.sh)
- **Video:** [`videos/two_car_overtaking_10laps.webm`](videos/two_car_overtaking_10laps.webm)
- **Summary Data:** [`docs/two_car_race_summary.json`](docs/two_car_race_summary.json)
- **Rosbag:** [`rosbags/two_car_race_20261213_211836`](rosbags/two_car_race_20261213_211836)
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

## How to Run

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

## Average Speed & Velocity Summary (`Track1_F1Tenth` = `46.23 m`)

| Test / Car | Lap Time | Average Speed (`m/s`) | Average Speed (`km/h`) | Net Closed-Lap Velocity |
| :--- | :---: | :---: | :---: | :---: |
| **Test 1 — Solo (`stability`, 10-lap avg)** | `42.74 s` | `1.08 m/s` | `3.89 km/h` | `0.00 m/s` (closed loop) |
| **Two-Car Race — Car 1 (best lap)** | `28.24 s` | `1.64 m/s` | `5.89 km/h` | `0.00 m/s` (closed loop) |
| **Two-Car Race — Car 2 (best lap)** | `26.10 s` | `1.77 m/s` | `6.38 km/h` | `0.00 m/s` (closed loop) |

---

## YouTube Demo Video

- **Full Project Video:** https://youtu.be/PiRFI_mhBcQ
