#!/usr/bin/env python3
"""
Shared helpers for the ONE-simulator, TWO-car Track 1 demo
(two_car_bridge.py + two_car_race_controller.py).

Coordinate conventions (ROS map frame):  ros_x = unity_z,  ros_y = -unity_x
Grid slots: both cars start side by side just behind the start/finish line,
Car 1 on the left (+) and Car 2 on the right (-) of the PCHIP centerline.
"""

import csv
import math
import os
import numpy as np

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WAYPOINT_CSV = os.path.join(BASE_DIR, 'waypoints', 'smoothed_path.csv')

GRID_INDEX_BEHIND = 4       # grid row = this many waypoints before the start/finish waypoint
GRID_LATERAL = 0.25         # +/- lateral offset of each car from the centerline [m]
GROUND_Z = 0.08             # spawn height of the vehicle root [m]
PARK_Z = 8.0                # Car 2 is parked this high above its grid slot during the solo phase [m]


def load_waypoints(csv_path: str = WAYPOINT_CSV) -> np.ndarray:
    pts = []
    with open(csv_path, 'r') as f:
        for row in csv.DictReader(f):
            pts.append([float(row['x']), float(row['y'])])
    pts = np.asarray(pts, dtype=np.float64)
    if len(pts) > 2 and math.hypot(*(pts[0] - pts[-1])) < 1e-3:
        pts = pts[:-1]
    return pts


def path_tangents_normals(pts: np.ndarray):
    """Unit tangents and LEFT unit normals (-ty, tx) of the closed path."""
    n = len(pts)
    nxt = np.roll(pts, -1, axis=0)
    prv = np.roll(pts, 1, axis=0)
    tang = nxt - prv
    norm = np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
    tang = tang / norm
    normals = np.stack([-tang[:, 1], tang[:, 0]], axis=1)
    return tang, normals


def grid_pose(car_id: int, parked: bool = False, pts: np.ndarray = None):
    """Return [x, y, z, yaw] (ROS frame) of the staggered F1 grid slot for car 1 (P1 left) / car 2 (P2 right)."""
    if pts is None:
        pts = load_waypoints()
    n = len(pts)
    behind = GRID_INDEX_BEHIND if car_id == 1 else (GRID_INDEX_BEHIND + 9)
    g = (n - behind) % n
    tang, normals = path_tangents_normals(pts)
    side = 1.0 if car_id == 1 else -1.0
    p = pts[g] + side * 0.28 * normals[g]
    yaw = math.atan2(tang[g][1], tang[g][0])
    z = PARK_Z if parked else GROUND_Z
    return [float(p[0]), float(p[1]), float(z), float(yaw)]
