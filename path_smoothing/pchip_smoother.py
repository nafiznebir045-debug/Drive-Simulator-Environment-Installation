#!/usr/bin/env python3
"""Path Smoother using PCHIP (Piecewise Cubic Hermite Interpolating Polynomial)."""

import csv
import os
import numpy as np
from scipy.interpolate import PchipInterpolator


def load_waypoints(csv_path: str):
    """Load (x, y) waypoints from CSV."""
    xs, ys = [], []
    with open(csv_path, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            xs.append(float(row['x']))
            ys.append(float(row['y']))
    return np.array(xs), np.array(ys)


def smooth_path_pchip(xs: np.ndarray, ys: np.ndarray, num_points: int = 400, downsample_step: int = 8):
    """Downsample raw grid path and apply PCHIP spline interpolation."""
    # Downsample to remove grid-staircase artifacts while preserving corners
    idx = np.arange(0, len(xs), downsample_step)
    if idx[-1] != len(xs) - 1:
        idx = np.append(idx, len(xs) - 1)

    x_sub = xs[idx]
    y_sub = ys[idx]

    # Cumulative arc-length parameterization
    ds = np.hypot(np.diff(x_sub), np.diff(y_sub))
    s = np.concatenate(([0.0], np.cumsum(ds)))

    pchip_x = PchipInterpolator(s, x_sub)
    pchip_y = PchipInterpolator(s, y_sub)

    s_dense = np.linspace(0.0, s[-1], num_points)
    x_smooth = pchip_x(s_dense)
    y_smooth = pchip_y(s_dense)
    return x_smooth, y_smooth


def main():
    base_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    in_csv = os.path.join(base_dir, 'waypoints', 'raw_path.csv')
    out_csv = os.path.join(base_dir, 'waypoints', 'smoothed_path.csv')

    xs, ys = load_waypoints(in_csv)
    x_smooth, y_smooth = smooth_path_pchip(xs, ys, num_points=400, downsample_step=8)

    with open(out_csv, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['x', 'y'])
        for x, y in zip(x_smooth, y_smooth):
            writer.writerow([f'{x:.4f}', f'{y:.4f}'])

    print(f'PCHIP smoothed path generated: {len(x_smooth)} waypoints -> {out_csv}')


if __name__ == '__main__':
    main()
