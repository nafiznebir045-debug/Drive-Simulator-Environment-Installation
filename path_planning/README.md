# Path Planning — Wall-Clearance Dijkstra Algorithm

This folder contains the global path planning and path visualization code for **Track 1 (`Track1_F1Tenth`)**.

## Files in This Folder

| File | Role | Key Inputs / Outputs |
| :--- | :--- | :--- |
| [`dijkstra_planner.py`](dijkstra_planner.py) | Wall-clearance 8-connected Dijkstra global path planner with virtual start-line gate | Reads [`../maps/Track1_Exact.yaml`](../maps/Track1_Exact.yaml) -> outputs [`../waypoints/raw_path.csv`](../waypoints/raw_path.csv) |
| [`visualize_path.py`](visualize_path.py) | Publishes `/raw_path` & `/smoothed_path` and displays a live map + IPS overlay | Reads `Track1_Exact.yaml`, `raw_path.csv`, `smoothed_path.csv` & `/autodrive/f1tenth_1/ips` |

---

## Walkthrough & Key Design Decisions

### 1. Map Loading & Coordinate Conversion ([`dijkstra_planner.py`](dijkstra_planner.py#L18-L50))
- [`load_map`](dijkstra_planner.py#L18-L27) parses the YAML metadata (`resolution`, `origin`, `image`), loads the PGM image flipped along the Y axis so row `0` corresponds to `origin[1]`, and marks cells with intensity `< 128` as occupied walls.
- [`world_to_grid`](dijkstra_planner.py#L30-L33) and [`grid_to_world`](dijkstra_planner.py#L36-L39) convert between ROS map coordinates `(x, y)` in meters and `(row, col)` grid indices.
- [`snap_to_free`](dijkstra_planner.py#L42-L50) guarantees valid start/goal cells by snapping to the nearest unblocked cell if a point falls inside the clearance inflation zone.

### 2. Euclidean Distance Transform & Clearance Inflation ([`main`](dijkstra_planner.py#L101-L114))
- Computes the exact metric distance from every free cell to the nearest wall using `scipy.ndimage.distance_transform_edt(~occupied) * resolution` ([`L109`](dijkstra_planner.py#L109)).
- Marks any cell closer than `min_clearance = 0.45 m` (F1TENTH half-width `~0.15 m` + `0.30 m` safety margin) as `blocked` ([`L112-L113`](dijkstra_planner.py#L112-L113)), ensuring the raw path cannot clip walls.

### 3. Virtual Start-Line Gate for Full-Loop Planning ([`main`](dijkstra_planner.py#L115-L132))
- On a closed circuit, running Dijkstra directly between adjacent points around the start line would take a 1-step shortcut backward instead of traversing the track.
- To enforce a full 360° lap, [`main`](dijkstra_planner.py#L116-L127) scans horizontally across `Linea_Meta` at `(4.22, 2.42)` between the inner and outer walls and blocks a 3-row strip (`blocked_gated`).
- Start is placed just ahead of the gate (`gate_row - 6`) and goal just behind it (`gate_row + 6`), forcing Dijkstra all the way around Track 1 before appending `start_rc` to close the loop ([`L131`](dijkstra_planner.py#L131)).

### 4. Centerline-Weighted 8-Connected Dijkstra ([`dijkstra_centered`](dijkstra_planner.py#L53-L98))
- Expands 8 neighbors (cardinal cost `1.0`, diagonal cost `1.4142`, [`L56-L59`](dijkstra_planner.py#L56-L59)) using a min-heap priority queue (`heapq`).
- Each step multiplies distance by a centerline preference penalty:
  ```python
  cell_penalty = 0.8 / (dist_m ** 2 + 0.04)
  nd = d + step_cost * (1.0 + cell_penalty[vr, vc])
  ```
  ([`L62`](dijkstra_planner.py#L62), [`L82`](dijkstra_planner.py#L82)), which strongly penalizes hugging walls while still allowing smooth apexes on corners.

### 5. Live Path & Vehicle Overlay ([`visualize_path.py`](visualize_path.py#L30-L90))
- [`PathVisualizer`](visualize_path.py#L30-L90) publishes both `/raw_path` and `/smoothed_path` (`nav_msgs/Path`) at 1 Hz and plots the occupancy map, Dijkstra raw path, PCHIP smoothed path, and live `/autodrive/f1tenth_1/ips` vehicle marker.
