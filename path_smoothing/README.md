# Path Smoothing — PCHIP Spline & Loop Closure

This folder contains the path smoothing code that converts the discrete grid-staircase Dijkstra path into a smooth, `C¹`-continuous closed-loop racing trajectory.

## Files in This Folder

| File | Role | Key Inputs / Outputs |
| :--- | :--- | :--- |
| [`pchip_smoother.py`](pchip_smoother.py) | Downsamples raw grid waypoints and fits arc-length PCHIP splines | Reads [`../waypoints/raw_path.csv`](../waypoints/raw_path.csv) -> outputs [`../waypoints/smoothed_path.csv`](../waypoints/smoothed_path.csv) |

---

## Walkthrough & Key Design Decisions

### 1. Waypoint Loading ([`load_waypoints`](pchip_smoother.py#L10-L18))
- Reads the `(x, y)` coordinates produced by [`dijkstra_planner.py`](../path_planning/dijkstra_planner.py) from `waypoints/raw_path.csv` into NumPy arrays.

### 2. Grid-Staircase Downsampling ([`smooth_path_pchip`](pchip_smoother.py#L21-L29))
- Raw 8-connected grid paths contain pixel-step jaggedness at `0.05 m` intervals.
- [`smooth_path_pchip`](pchip_smoother.py#L24-L29) subsamples every `downsample_step = 8` waypoints while explicitly preserving the final closing waypoint (`idx[-1] != len(xs) - 1`) so the closed-loop endpoint `(N-1) -> 0` remains exact.

### 3. Arc-Length Parameterization & PCHIP Interpolation ([`smooth_path_pchip`](pchip_smoother.py#L31-L41))
- Computes cumulative Euclidean arc length `s` along the downsampled polyline ([`L32-L33`](pchip_smoother.py#L32-L33)):
  ```python
  ds = np.hypot(np.diff(x_sub), np.diff(y_sub))
  s = np.concatenate(([0.0], np.cumsum(ds)))
  ```
- Fits independent **Piecewise Cubic Hermite Interpolating Polynomials** (`scipy.interpolate.PchipInterpolator`) for `x(s)` and `y(s)` and resamples uniformly across `num_points = 400` points ([`L35-L40`](pchip_smoother.py#L35-L40)).
- **Why PCHIP instead of standard cubic splines:** PCHIP preserves monotonicity between control points, preventing Runge-style overshoot near tight 180° hairpins that could otherwise push the trajectory toward track barriers.
- **Output:** Writes `400` rows (`399` unique closed-loop points + closing point at `~0.116 m` spacing) to [`../waypoints/smoothed_path.csv`](../waypoints/smoothed_path.csv) ([`L44-L58`](pchip_smoother.py#L44-L58)).

![Track 1 Trajectory Comparison](../docs/trajectory_comparison.png)
