# Mapping — Map Representation & Processing

This folder contains all source files used to build the 2D occupancy grid map of **Track 1 (`Track1_F1Tenth`)** in ROS 2 Humble and AutoDRIVE.

## Files in This Folder

| File | Role | Key Inputs / Outputs |
| :--- | :--- | :--- |
| [`mapping.launch.py`](mapping.launch.py) | ROS 2 launch file bringing up TF broadcast + `async_slam_toolbox_node` | Launches `tf_bridge.py` and `slam_toolbox` |
| [`slam_toolbox_params.yaml`](slam_toolbox_params.yaml) | `slam_toolbox` CeresSolver, scan-matching, and loop-closure configuration | Subscribes `/autodrive/f1tenth_1/lidar` -> outputs `0.05 m` occupancy grid |
| [`tf_bridge.py`](tf_bridge.py) | Publishes `odom -> f1tenth_1` and `f1tenth_1 -> lidar` TF frames synced to LiDAR timestamps | Subscribes `/ips`, `/imu`, `/lidar` -> broadcasts `/tf` |
| [`explore_track.py`](explore_track.py) | Autonomous Follow-the-Gap explorer to drive a full mapping lap and log IPS points | Subscribes `/lidar`, `/ips` -> outputs [`../waypoints/track1_mapping_ips.csv`](../waypoints/track1_mapping_ips.csv) |
| [`rasterize_track1_fbx.py`](rasterize_track1_fbx.py) | Rasterizes exact 3D `Barreras_Collider` wall triangles from `Track1_F1Tenth.fbx` | Reads [`../maps/track1_walls.csv`](../maps/track1_walls.csv) -> outputs [`../maps/Track1_Exact.pgm`](../maps/Track1_Exact.pgm) & [`.yaml`](../maps/Track1_Exact.yaml) |

---

## Walkthrough & Key Design Decisions

### 1. Coordinate Frames & LiDAR-Synced TF ([`tf_bridge.py`](tf_bridge.py#L11-L65))
- `OdomTfBridge` subscribes to `/autodrive/f1tenth_1/ips` (`geometry_msgs/Point`), `/autodrive/f1tenth_1/imu` (`sensor_msgs/Imu`), and `/autodrive/f1tenth_1/lidar` (`sensor_msgs/LaserScan`) ([`L24-L26`](tf_bridge.py#L24-L26)).
- Whenever a LiDAR scan arrives ([`_lidar_cb`](tf_bridge.py#L39-L65)), it stamps both transforms with `msg.header.stamp` so `slam_toolbox` never drops scans due to TF extrapolation:
  - `odom -> f1tenth_1`: IPS `(x, y, 0)` + IMU quaternion `(qx, qy, qz, qw)` ([`L44-L54`](tf_bridge.py#L44-L54))
  - `f1tenth_1 -> lidar`: sensor mount offset `(0.2733, 0.0, 0.096)` m ([`L56-L63`](tf_bridge.py#L56-L63))

### 2. Online SLAM Toolbox Configuration ([`mapping.launch.py`](mapping.launch.py#L7-L24), [`slam_toolbox_params.yaml`](slam_toolbox_params.yaml#L1-L46))
- [`generate_launch_description`](mapping.launch.py#L7-L24) starts `tf_bridge.py` via `ExecuteProcess` alongside `slam_toolbox/async_slam_toolbox_node`.
- [`slam_toolbox_params.yaml`](slam_toolbox_params.yaml#L4-L46) configures `CeresSolver` (`SPARSE_NORMAL_CHOLESKY`, `LEVENBERG_MARQUARDT`), `resolution: 0.05` m, `max_laser_range: 10.0` m, scan-matching (`minimum_travel_distance: 0.1`, `minimum_travel_heading: 0.1`), and loop closure (`do_loop_closing: true`).

### 3. Autonomous Track Exploration ([`explore_track.py`](explore_track.py#L16-L161))
- [`TrackExplorer._lidar_cb`](explore_track.py#L71-L142) filters `±85°` front LiDAR rays, masks a `bubble_radius = 25` index safety bubble around the nearest obstacle ([`L106-L111`](explore_track.py#L106-L111)), finds the widest contiguous gap (`proc > 1.0` m, [`L113-L128`](explore_track.py#L113-L128)), and blends the gap midpoint with its deepest ray (`0.5 * mid_idx + 0.5 * max_idx`, [`L130-L133`](explore_track.py#L130-L133)).
- [`_ips_cb`](explore_track.py#L36-L64) triggers a brief reverse recovery if progress stalls (`moved < 0.15` m in 2 s) and stops automatically once the car leaves the start (`d > 5.0` m) and returns (`d < 2.0` m after 18 s).

### 4. Exact Wall Rasterization ([`rasterize_track1_fbx.py`](rasterize_track1_fbx.py#L14-L70))
- To eliminate scan-matching drift on tight hairpins, [`main()`](rasterize_track1_fbx.py#L14-L70) loads 3D wall triangle vertices from `maps/track1_walls.csv`, samples along every triangle edge (`t in (0.0, 0.25, 0.5, 0.75, 1.0)`, [`L25-L30`](rasterize_track1_fbx.py#L25-L30)), filters points to car/LiDAR height (`0.02 m` to `0.60 m`, [`L32-L33`](rasterize_track1_fbx.py#L32-L33)), and applies the Unity-to-ROS transform:
  ```python
  ros_x = pts[:, 2]
  ros_y = -pts[:, 0]
  ```
- Writes a `0.05 m/pixel` trinary occupancy grid (`254` free, `0` occupied, vertically flipped for PGM) to [`../maps/Track1_Exact.pgm`](../maps/Track1_Exact.pgm) and [`../maps/Track1_Exact.yaml`](../maps/Track1_Exact.yaml) ([`L38-L66`](rasterize_track1_fbx.py#L38-L66)).

![Track 1 SLAM Map (RViz)](../maps/Track1_SLAM_RViz.png)
