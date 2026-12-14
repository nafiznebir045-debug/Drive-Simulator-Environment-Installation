#!/usr/bin/env python3
"""
Wall-Clearance Dijkstra Global Path Planner on Exact Track 1 Geometry.
Uses Euclidean Distance Transform (EDT) so the path stays centered in the lane
with a guaranteed minimum wall clearance, and uses a virtual start-line gate
to force a full 360-degree closed-loop path.
"""

import csv
import heapq
import os
import yaml
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt


def load_map(yaml_path: str):
    with open(yaml_path, 'r') as f:
        meta = yaml.safe_load(f)
    pgm_path = os.path.join(os.path.dirname(yaml_path), meta['image'])
    img = np.array(Image.open(pgm_path).convert('L'))
    grid = np.flipud(img)
    resolution = float(meta['resolution'])
    origin = meta['origin']
    occupied = grid < 128
    return occupied, resolution, origin


def world_to_grid(x: float, y: float, resolution: float, origin: list):
    col = int(round((x - origin[0]) / resolution))
    row = int(round((y - origin[1]) / resolution))
    return row, col


def grid_to_world(row: int, col: int, resolution: float, origin: list):
    x = origin[0] + col * resolution
    y = origin[1] + row * resolution
    return x, y


def snap_to_free(blocked: np.ndarray, rc: tuple) -> tuple:
    rows, cols = blocked.shape
    r = max(0, min(rows - 1, rc[0]))
    c = max(0, min(cols - 1, rc[1]))
    if not blocked[r, c]:
        return (r, c)
    free_r, free_c = np.where(~blocked)
    idx = np.argmin((free_r - r)**2 + (free_c - c)**2)
    return (int(free_r[idx]), int(free_c[idx]))


def dijkstra_centered(blocked: np.ndarray, dist_m: np.ndarray, start: tuple, goal: tuple):
    """8-connected Dijkstra with wall-clearance cost penalty."""
    rows, cols = blocked.shape
    neighbors = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142),
    ]

    # Precompute per-cell penalty: strongly prefer staying near track centerline
    cell_penalty = 0.8 / (dist_m ** 2 + 0.04)

    dist = {start: 0.0}
    parent = {}
    pq = [(0.0, start)]
    visited = set()

    while pq:
        d, u = heapq.heappop(pq)
        if u in visited:
            continue
        visited.add(u)
        if u == goal:
            break

        ur, uc = u
        for dr, dc, step_cost in neighbors:
            vr, vc = ur + dr, uc + dc
            if 0 <= vr < rows and 0 <= vc < cols and not blocked[vr, vc]:
                v = (vr, vc)
                nd = d + step_cost * (1.0 + cell_penalty[vr, vc])
                if nd < dist.get(v, float('inf')):
                    dist[v] = nd
                    parent[v] = u
                    heapq.heappush(pq, (nd, v))

    if goal not in parent and goal != start:
        raise RuntimeError(f'No collision-free path found from {start} to {goal}!')

    path = []
    curr = goal
    while curr != start:
        path.append(curr)
        curr = parent[curr]
    path.append(start)
    path.reverse()
    return path


def main():
    base_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    map_yaml = os.path.join(base_dir, 'maps', 'Track1_Exact.yaml')
    out_csv = os.path.join(base_dir, 'waypoints', 'raw_path.csv')

    occupied, resolution, origin = load_map(map_yaml)

    # Distance to nearest wall in meters
    dist_m = distance_transform_edt(~occupied) * resolution

    # Require >= 0.45m clearance from walls (F1TENTH half-width ~0.15m + 0.30m safety margin)
    min_clearance = 0.45
    blocked = dist_m < min_clearance

    # Linea_Meta in ROS map coords is (4.22, 2.42), spanning horizontally along X (cols)
    gate_row, gate_col = world_to_grid(4.22, 2.42, resolution, origin)
    blocked_gated = blocked.copy()
    c_right = gate_col
    while c_right < blocked.shape[1] - 1 and not occupied[gate_row, c_right]:
        c_right += 1
    c_left = gate_col
    while c_left > 0 and not occupied[gate_row, c_left]:
        c_left -= 1
    blocked_gated[max(0, gate_row - 1):min(blocked.shape[0], gate_row + 2), c_left:c_right + 1] = True

    start_rc = snap_to_free(blocked_gated, (gate_row - 6, gate_col))
    goal_rc = snap_to_free(blocked_gated, (gate_row + 6, gate_col))

    path_rc = dijkstra_centered(blocked_gated, dist_m, start_rc, goal_rc)
    # Close the loop smoothly back to start
    path_rc.append(start_rc)

    path_xy = [grid_to_world(r, c, resolution, origin) for r, c in path_rc]

    os.makedirs(os.path.dirname(out_csv), exist_ok=True)
    with open(out_csv, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['x', 'y'])
        for x, y in path_xy:
            writer.writerow([f'{x:.4f}', f'{y:.4f}'])

    print(f'Wall-clearance Dijkstra full-loop path: {len(path_xy)} waypoints -> {out_csv}')


if __name__ == '__main__':
    main()
