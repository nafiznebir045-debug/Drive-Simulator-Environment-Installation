# Control — Adaptive Pure Pursuit, PID Speed Control & Two-Car Racing

This folder contains all trajectory delivery, single-car lap control, and two-car overtaking control source files for **Track 1 (`Track1_F1Tenth`)**.

## Files in This Folder

| File | Role | Key Inputs / Outputs |
| :--- | :--- | :--- |
| [`nebir_lap_controller.py`](nebir_lap_controller.py) | Individual Pure Pursuit + curvature-preview PI lap controller (`stability` / `fast` profiles) | Subscribes `/planned_path`, `/ips`, `/imu`, `/lidar` -> publishes `/steering_command`, `/throttle_command` |
| [`path_player.py`](path_player.py) | Latched (`TRANSIENT_LOCAL`) `/planned_path` publisher with duplicate-closure stripping | Reads [`../waypoints/smoothed_path.csv`](../waypoints/smoothed_path.csv) -> publishes `/planned_path` |
| [`two_car_common.py`](two_car_common.py) | Shared ROS coordinate, path tangent/normal, and staggered F1 grid pose helpers | Used by `two_car_bridge.py` & `two_car_race_controller.py` |
| [`two_car_race_controller.py`](two_car_race_controller.py) | One-simulator two-car race & lateral-offset overtaking controller (`solo` + `race` phases) | Controls `f1tenth_1` & `f1tenth_2` -> saves [`../docs/two_car_race_summary.json`](../docs/two_car_race_summary.json) |
| [`two_car_overtaking_controller.py`](two_car_overtaking_controller.py) | Dual-simulator two-car overtaking controller (ports `4567` & `4568`) | Controls `f1tenth_1` & `f1tenth_2` simultaneously |

---

## Walkthrough & Key Design Decisions

### 1. Latched Path Delivery & Clean Wrap ([`path_player.py`](path_player.py#L24-L68))
- [`load_waypoints`](path_player.py#L24-L33) loads `waypoints/smoothed_path.csv` and removes the duplicate closing vertex if `hypot(pts[0] - pts[-1]) < 1e-3` m so index `(N-1) -> 0` forms a single continuous wrap across the start/finish line.
- [`PathPlayer`](path_player.py#L36-L68) publishes `/planned_path` once using `DurabilityPolicy.TRANSIENT_LOCAL` + `ReliabilityPolicy.RELIABLE`, computing forward heading quaternions for each waypoint.

### 2. Controller Profiles & Parameters ([`nebir_lap_controller.py`](nebir_lap_controller.py#L64-L91))
- **`stability` (Test 1 — 10 collision-free laps):** `base_speed = 2.60 m/s`, `min_speed = 1.40 m/s`, `lookahead = 0.90–1.55 m`, `max_throttle = 0.110`, `ff_gain = 0.022`, `kp = 0.032`, `ki = 0.010` ([`L74-L83`](nebir_lap_controller.py#L74-L83)).
- **`fast` (Test 2 — Fastest lap):** `base_speed = 3.60 m/s`, `min_speed = 1.70 m/s`, `lookahead = 1.05–1.85 m`, `max_throttle = 0.160`, `ff_gain = 0.024`, `kp = 0.038`, `ki = 0.012` ([`L64-L73`](nebir_lap_controller.py#L64-L73)).
- **Vehicle geometry:** `wheelbase = 0.324 m`, `max_steer = 0.5236 rad`, `search_window = 40` waypoints ([`L86-L91`](nebir_lap_controller.py#L86-L91)).

### 3. Forward-Only Progress & Lap Timing ([`_init_path_index`](nebir_lap_controller.py#L272-L290), [`_advance_index`](nebir_lap_controller.py#L292-L334))
- [`_init_path_index`](nebir_lap_controller.py#L272-L290) verifies on startup that waypoint order matches the vehicle's forward heading and reverses the internal array if needed while keeping index `0` anchored at the start/finish line.
- [`_advance_index`](nebir_lap_controller.py#L292-L305) restricts search to the next `search_window = 40` waypoints (`~4.6 m`), preventing false backward jumps on tight hairpins.
- [`_on_index_wrap`](nebir_lap_controller.py#L307-L334) triggers whenever `new_idx < self.wp_idx`; ignores wraps occurring in the first half-lap (`progress_since_lap < n // 2`) to synchronize start-line crossing, records lap times on full laps, and initiates a smooth stop (`stopping_until`) when `lap_count >= target_laps`.

### 4. 50 Hz Kinematic Dead-Reckoning & Adaptive Pure Pursuit ([`_control_loop`](nebir_lap_controller.py#L452-L501))
- Between IPS updates, [`_control_loop`](nebir_lap_controller.py#L452-L472) predicts speed, yaw, and `(x_pred, y_pred)` at 50 Hz using the bicycle kinematic model so steering reacts without sensor-lag oscillation.
- Scales look-ahead distance linearly with predicted speed within `[lookahead_min, lookahead_max]` ([`L481-L484`](nebir_lap_controller.py#L481-L484)), interpolates the exact look-ahead point in [`_find_lookahead_point`](nebir_lap_controller.py#L336-L354), transforms it into the vehicle frame, and computes Ackermann steering:
  ```python
  curvature = 2.0 * local_y / ld_sq
  steer_angle = math.atan(self.wheelbase * curvature)
  ```
- Adds a gentle LiDAR side-clearance guard when `left_min < 0.28 m` or `right_min < 0.28 m` ([`L497-L500`](nebir_lap_controller.py#L497-L500)), plus stuck-detection auto-reverse ([`L425-L450`](nebir_lap_controller.py#L425-L450)).

### 5. Curvature-Preview & Feedforward + PI Speed Control ([`_preview_curvature`](nebir_lap_controller.py#L356-L371), [`_control_loop`](nebir_lap_controller.py#L502-L523))
- [`_preview_curvature`](nebir_lap_controller.py#L356-L371) evaluates upcoming path curvature across offsets `(0, 3, 6, 9, 12)` (`~1.8 m` ahead).
- Computes `target_speed = clip(base_speed / (1.0 + 0.85 * eff_curv), min_speed, base_speed)` with a front-LiDAR slowdown below `0.65 m`, then drives throttle via `ff_gain * target_speed + kp * err + ki * integral_err` ([`L505-L523`](nebir_lap_controller.py#L505-L523)).
