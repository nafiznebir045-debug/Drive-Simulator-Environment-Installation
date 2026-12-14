#!/usr/bin/env python3
"""
Rasterizes exact 3D wall triangles (Barreras_Collider) from Track1_F1Tenth.fbx
into a ROS 2 occupancy grid map (Track1_Exact.pgm / Track1_Exact.yaml).
Unity -> ROS mapping: ros_x = unity_z, ros_y = -unity_x
"""

import os
import yaml
import numpy as np
from PIL import Image


def main():
    base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    csv_path = os.path.join(base, 'maps', 'track1_walls.csv')
    pgm_path = os.path.join(base, 'maps', 'Track1_Exact.pgm')
    yaml_path = os.path.join(base, 'maps', 'Track1_Exact.yaml')

    data = np.loadtxt(csv_path, delimiter=',')
    v0 = data[:, 0:3]
    v1 = data[:, 3:6]
    v2 = data[:, 6:9]
    # Sample along triangle edges so walls are 100% solid with no vertex gaps
    samples = []
    for t in (0.0, 0.25, 0.5, 0.75, 1.0):
        samples.append(v0 + t * (v1 - v0))
        samples.append(v1 + t * (v2 - v1))
        samples.append(v2 + t * (v0 - v2))
    pts = np.vstack(samples)
    # Filter points near LiDAR / car height (0.02m to 0.60m)
    mask = (pts[:, 1] >= 0.02) & (pts[:, 1] <= 0.60)
    pts = pts[mask]

    ros_x = pts[:, 2]
    ros_y = -pts[:, 0]

    res = 0.05
    pad = 1.0
    x_min, x_max = float(ros_x.min() - pad), float(ros_x.max() + pad)
    y_min, y_max = float(ros_y.min() - pad), float(ros_y.max() + pad)

    w = int(np.ceil((x_max - x_min) / res)) + 1
    h = int(np.ceil((y_max - y_min) / res)) + 1

    # 254 = free, 0 = occupied
    grid = np.full((h, w), 254, dtype=np.uint8)
    cols = np.clip(np.round((ros_x - x_min) / res).astype(int), 0, w - 1)
    rows = np.clip(np.round((ros_y - y_min) / res).astype(int), 0, h - 1)
    grid[rows, cols] = 0

    # Flip vertically for PGM (row 0 at top = y_max)
    img = Image.fromarray(np.flipud(grid), mode='L')
    img.save(pgm_path)

    meta = {
        'image': 'Track1_Exact.pgm',
        'mode': 'trinary',
        'resolution': res,
        'origin': [round(x_min, 3), round(y_min, 3), 0],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.25,
    }
    with open(yaml_path, 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False)

    print(f'Rasterized Track1_Exact: {w}x{h} @ {res} m/pix, origin=({x_min:.2f}, {y_min:.2f})')
    # Also print Linea_Meta ROS coordinates: Unity (-2.42, 0.10, 4.22) -> ROS (4.22, +2.42)
    print(f'Linea_Meta in ROS map coords: (4.22, 2.42)')


if __name__ == '__main__':
    main()
