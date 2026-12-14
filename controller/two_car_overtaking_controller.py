#!/usr/bin/env python3
"""
Two-Car Autonomous Racing & Collision-Free Overtaking Controller (Track 1)
Author: NEBIR (Nevir Nafiz Molla)

Controls Car 1 (/autodrive/f1tenth_1/*, port 4567) and Car 2 (/autodrive/f1tenth_2/*, port 4568)
simultaneously on Track 1 for target_laps (default 10 laps) each.

Features:
  - Adaptive Pure Pursuit + Curvature-Preview PI Speed Control for both cars
  - Dynamic lap-alternating pace so Car 1 and Car 2 genuinely overtake each other
  - LiDAR-guided lateral-offset overtaking (+0.36 m / -0.36 m) with yielding by the slower car
  - Collision-free minimum-clearance speed guard
  - Real-time overtake event detection & logging (overtaking car, lap, position, speeds, clearance)
  - Saves full summary JSON to docs/two_car_overtaking_summary.json
"""

import csv
import json
import math
import os
import sys
import time
import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def load_waypoints(csv_path: str) -> np.ndarray:
    pts = []
    with open(csv_path, 'r') as f:
        for row in csv.DictReader(f):
            pts.append([float(row['x']), float(row['y'])])
    pts = np.asarray(pts, dtype=np.float64)
    if len(pts) > 2 and math.hypot(*(pts[0] - pts[-1])) < 1e-3:
        pts = pts[:-1]
    return pts


class CarAgent:
    def __init__(self, car_id: int, ns: str, node: Node, waypoints: np.ndarray, target_laps: int):
        self.car_id = car_id
        self.ns = ns
        self.node = node
        self.waypoints = waypoints.copy()
        self.wp_spacing = float(np.mean(np.hypot(*np.diff(self.waypoints, axis=0).T)))
        self.target_laps = target_laps

        self.wheelbase = 0.324
        self.max_steer = 0.5236
        self.search_window = 40

        self.x = None
        self.y = None
        self.x_pred = None
        self.y_pred = None
        self.yaw = None
        self.yaw_pred = None
        self.prev_ips_x = None
        self.prev_ips_y = None
        self.prev_ips_time = None
        self.last_ips_time = None

        self.speed = 0.0
        self.speed_pred = 0.0
        self.last_steer_cmd = 0.0
        self.last_throttle_cmd = 0.0
        self.integral_err = 0.0
        self.prev_err = 0.0
        self.prev_time = time.monotonic()

        self.front_min = 10.0
        self.left_min = 10.0
        self.right_min = 10.0

        self.wp_idx = None
        self.direction_checked = False
        self.progress_since_lap = 0
        self.total_progress = 0
        self.lap_count = 0
        self.lap_start_time = None
        self.lap_times = []
        self.done = False
        self.stopping_until = None
        self.lateral_offset = 0.0
        self.reverse_until = 0.0
        self.reverse_steer = 0.0

        self.steer_pub = node.create_publisher(Float32, f'/autodrive/{ns}/steering_command', 10)
        self.throttle_pub = node.create_publisher(Float32, f'/autodrive/{ns}/throttle_command', 10)

        node.create_subscription(Point, f'/autodrive/{ns}/ips', self._ips_cb, 10)
        node.create_subscription(Imu, f'/autodrive/{ns}/imu', self._imu_cb, 10)
        node.create_subscription(LaserScan, f'/autodrive/{ns}/lidar', self._lidar_cb, 10)

    def _ips_cb(self, msg: Point):
        now = time.monotonic()
        if self.prev_ips_x is None or self.prev_ips_time is None or (now - self.prev_ips_time) >= 2.5:
            self.prev_ips_x, self.prev_ips_y, self.prev_ips_time = msg.x, msg.y, now
        else:
            dt = now - self.prev_ips_time
            if dt >= 0.08:
                dx, dy = msg.x - self.prev_ips_x, msg.y - self.prev_ips_y
                v_mag = math.hypot(dx, dy) / dt
                dot = (dx * math.cos(self.yaw) + dy * math.sin(self.yaw)) if self.yaw is not None else 1.0
                v_signed = v_mag if dot >= 0.0 else -v_mag
                self.speed = 0.80 * v_signed + 0.20 * self.speed
                self.speed_pred = self.speed
                self.prev_ips_x, self.prev_ips_y, self.prev_ips_time = msg.x, msg.y, now
        self.x, self.y = msg.x, msg.y
        self.x_pred, self.y_pred = msg.x, msg.y
        self.last_ips_time = now
        if self.lap_start_time is None:
            self.lap_start_time = now

    def _imu_cb(self, msg: Imu):
        self.yaw = quat_to_yaw(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
        self.yaw_pred = self.yaw

    def _lidar_cb(self, msg: LaserScan):
        r = np.array(msg.ranges, dtype=np.float32)
        r = np.where(np.isfinite(r) & (r > msg.range_min), r, msg.range_max)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        front = r[np.abs(a) < 0.35]
        left = r[(a >= 0.25) & (a <= 1.2)]
        right = r[(a <= -0.25) & (a >= -1.2)]
        if len(front):
            self.front_min = float(np.min(front))
        if len(left):
            self.left_min = float(np.min(left))
        if len(right):
            self.right_min = float(np.min(right))

    def publish_cmd(self, steer: float, throttle: float, min_t: float = -0.02, max_t: float = 0.16):
        s = float(np.clip(steer, -1.0, 1.0))
        t = float(np.clip(throttle, min_t, max_t))
        self.last_steer_cmd = s
        self.last_throttle_cmd = t
        sm, tm = Float32(), Float32()
        sm.data, tm.data = s, t
        self.steer_pub.publish(sm)
        self.throttle_pub.publish(tm)

    def init_index(self):
        n = len(self.waypoints)
        dists = np.hypot(self.waypoints[:, 0] - self.x, self.waypoints[:, 1] - self.y)
        ni = int(np.argmin(dists))
        fwd = self.waypoints[(ni + 5) % n] - self.waypoints[ni]
        if (math.cos(self.yaw) * fwd[0] + math.sin(self.yaw) * fwd[1]) < 0.0:
            self.waypoints = np.vstack([self.waypoints[:1], self.waypoints[:0:-1]])
            dists = np.hypot(self.waypoints[:, 0] - self.x, self.waypoints[:, 1] - self.y)
            ni = int(np.argmin(dists))
        self.wp_idx = ni
        self.direction_checked = True
        self.node.get_logger().info(f'[Car {self.car_id}] Path index initialized at {ni}/{n-1}')

    def advance_index(self, px: float, py: float):
        n = len(self.waypoints)
        idxs = (self.wp_idx + np.arange(self.search_window + 1)) % n
        d = np.hypot(self.waypoints[idxs, 0] - px, self.waypoints[idxs, 1] - py)
        k = int(np.argmin(d))
        if k == 0:
            return
        new_idx = int(idxs[k])
        wrapped = new_idx < self.wp_idx
        self.wp_idx = new_idx
        self.progress_since_lap += k
        self.total_progress += k
        if wrapped:
            now = time.monotonic()
            if self.progress_since_lap < n // 2:
                self.progress_since_lap = 0
                self.lap_start_time = now
                return
            lt = now - self.lap_start_time
            self.lap_start_time = now
            self.progress_since_lap = 0
            self.lap_count += 1
            self.lap_times.append(lt)
            best = min(self.lap_times)
            self.node.get_logger().info(
                f'[Car {self.car_id}] LAP {self.lap_count}/{self.target_laps} COMPLETED | '
                f'Time: {lt:.3f} s | Best: {best:.3f} s'
            )
            if self.lap_count >= self.target_laps:
                self.stopping_until = now + 1.0

    def find_lookahead_with_offset(self, px: float, py: float, lookahead: float, lat_offset: float):
        n = len(self.waypoints)
        max_steps = int(math.ceil(2.0 * 1.8 / self.wp_spacing)) + 5
        target_idx = (self.wp_idx + int(math.ceil(lookahead / self.wp_spacing))) % n
        for offset in range(1, max_steps):
            idx = (self.wp_idx + offset) % n
            wp = self.waypoints[idx]
            if math.hypot(wp[0] - px, wp[1] - py) >= lookahead:
                target_idx = idx
                break
        p = self.waypoints[target_idx]
        p_next = self.waypoints[(target_idx + 2) % n]
        tang = p_next - p
        norm = max(float(np.linalg.norm(tang)), 1e-6)
        # Left unit normal (-ty, tx)
        normal = np.array([-tang[1] / norm, tang[0] / norm])
        return p + lat_offset * normal

    def preview_curvature(self) -> float:
        n = len(self.waypoints)
        max_k = 0.0
        for off in (0, 3, 6, 9, 12):
            p0 = self.waypoints[(self.wp_idx + off) % n]
            p1 = self.waypoints[(self.wp_idx + off + 3) % n]
            p2 = self.waypoints[(self.wp_idx + off + 6) % n]
            v1, v2 = p1 - p0, p2 - p1
            cross = v1[0] * v2[1] - v1[1] * v2[0]
            denom = max(float(np.linalg.norm(v1) * np.linalg.norm(v2) * np.linalg.norm(p2 - p0)), 1e-6)
            max_k = max(max_k, abs(2.0 * cross / denom))
        return max_k

    def step(self, other: 'CarAgent', start_delay_ok: bool):
        if self.done:
            return
        now = time.monotonic()
        if self.stopping_until is not None:
            if now < self.stopping_until:
                self.publish_cmd(0.0, -0.012 if self.speed > 0.3 else 0.0)
            else:
                self.publish_cmd(0.0, 0.0)
                self.done = True
            return

        if self.x is None or self.yaw is None or not start_delay_ok:
            return
        if not self.direction_checked:
            self.init_index()

        # Dynamic alternating speed profile so both cars overtake each other across 10 laps
        is_fast_lap = ((self.lap_count + self.car_id) % 2 == 0)
        if is_fast_lap:
            base_speed, min_speed, max_thr = 3.20, 1.55, 0.145
            la_min, la_max = 1.00, 1.70
        else:
            base_speed, min_speed, max_thr = 2.15, 1.15, 0.095
            la_min, la_max = 0.85, 1.45

        # Dead-reckoning between IPS updates
        dt = max(now - self.prev_time, 1e-3)
        self.prev_time = now
        if self.last_ips_time is not None and (now - self.last_ips_time) < 0.5:
            if (now - self.last_ips_time) > 0.005:
                acc = 75.0 * self.last_throttle_cmd - 1.4 * self.speed_pred
                self.speed_pred = float(np.clip(self.speed_pred + acc * dt, 0.0, 5.0))
            omega = (self.speed_pred / self.wheelbase) * math.tan(self.last_steer_cmd * self.max_steer)
            self.yaw_pred += omega * dt
            self.x_pred += self.speed_pred * math.cos(self.yaw_pred) * dt
            self.y_pred += self.speed_pred * math.sin(self.yaw_pred) * dt
        px, py, pyaw = self.x_pred, self.y_pred, self.yaw_pred

        self.advance_index(px, py)
        if self.stopping_until is not None:
            self.publish_cmd(0.0, 0.0)
            return

        # Compute overtaking lateral offset relative to the other car
        desired_offset = 0.0
        speed_cap = base_speed
        if other.x is not None and other.wp_idx is not None and not other.done:
            n = len(self.waypoints)
            dist_cars = math.hypot(other.x - px, other.y - py)
            ahead_pts = (other.wp_idx - self.wp_idx) % n
            behind_pts = (self.wp_idx - other.wp_idx) % n
            if dist_cars < 2.6 and (ahead_pts <= 25 or behind_pts <= 12):
                if is_fast_lap:
                    # Overtaking car shifts toward side with wider wall clearance
                    side = 1.0 if self.left_min >= self.right_min else -1.0
                    desired_offset = 0.36 * side
                    if dist_cars < 0.55 and ahead_pts <= 8:
                        speed_cap = min(speed_cap, max(other.speed * 0.95, 1.0))
                else:
                    # Slower car yields slightly to the opposite side
                    side = -1.0 if other.left_min >= other.right_min else 1.0
                    desired_offset = 0.24 * side

        # Smoothly ramp lateral offset
        self.lateral_offset += np.clip(desired_offset - self.lateral_offset, -1.2 * dt, 1.2 * dt)

        speed_frac = float(np.clip((abs(self.speed_pred) - min_speed) / max(base_speed - min_speed, 0.1), 0.0, 1.0))
        lookahead = la_min + speed_frac * (la_max - la_min)
        target = self.find_lookahead_with_offset(px, py, lookahead, self.lateral_offset)

        dx, dy = target[0] - px, target[1] - py
        local_x = math.cos(-pyaw) * dx - math.sin(-pyaw) * dy
        local_y = math.sin(-pyaw) * dx + math.cos(-pyaw) * dy
        curvature = 2.0 * local_y / max(local_x * local_x + local_y * local_y, 1e-4)
        steer_norm = math.atan(self.wheelbase * curvature) / self.max_steer

        if self.left_min < 0.28:
            steer_norm -= 0.45 * (0.28 - self.left_min) / 0.28
        if self.right_min < 0.28:
            steer_norm += 0.45 * (0.28 - self.right_min) / 0.28

        eff_curv = max(abs(curvature), self.preview_curvature())
        target_speed = float(np.clip(speed_cap / (1.0 + 0.85 * eff_curv), min_speed, speed_cap))
        err = target_speed - self.speed_pred
        self.integral_err = float(np.clip(self.integral_err + err * dt, -1.5, 1.5))
        throttle = 0.022 * target_speed + 0.034 * err + 0.010 * self.integral_err
        self.publish_cmd(steer_norm, throttle, min_t=-0.012, max_t=max_thr)


class TwoCarOvertakingNode(Node):
    def __init__(self, target_laps: int = 10):
        super().__init__('two_car_overtaking_controller')
        self.target_laps = target_laps
        self.base_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        waypoints = load_waypoints(os.path.join(self.base_dir, 'waypoints', 'smoothed_path.csv'))

        self.car1 = CarAgent(1, 'f1tenth_1', self, waypoints, target_laps)
        self.car2 = CarAgent(2, 'f1tenth_2', self, waypoints, target_laps)

        self.start_time = time.monotonic()
        self.leader = None  # 1 or 2
        self.overtakes = []
        self.min_inter_car_dist = float('inf')

        self.timer = self.create_timer(0.02, self._loop)
        self.get_logger().info(f'TwoCarOvertakingController started (target={target_laps} laps each)')

    def _check_overtake(self):
        c1, c2 = self.car1, self.car2
        if c1.x is None or c2.x is None or not c1.direction_checked or not c2.direction_checked:
            return
        d = math.hypot(c1.x - c2.x, c1.y - c2.y)
        if d < self.min_inter_car_dist and (time.monotonic() - self.start_time) > 5.0:
            self.min_inter_car_dist = d

        diff = c1.total_progress - c2.total_progress
        if self.leader is None:
            if abs(diff) >= 4:
                self.leader = 1 if diff > 0 else 2
            return

        if self.leader == 2 and diff >= 5:
            self.leader = 1
            ev = {
                'overtake_id': len(self.overtakes) + 1,
                'time_s': round(time.monotonic() - self.start_time, 2),
                'overtaking_car': 'Car 1',
                'overtaken_car': 'Car 2',
                'lap': c1.lap_count + 1,
                'x': round(float(c1.x), 2),
                'y': round(float(c1.y), 2),
                'overtaking_speed_mps': round(float(max(c1.speed, c1.speed_pred)), 2),
                'overtaken_speed_mps': round(float(max(c2.speed, c2.speed_pred)), 2),
                'clearance_m': round(float(d), 2),
            }
            self.overtakes.append(ev)
            self.get_logger().info(
                f"OVERTAKE #{ev['overtake_id']}: Car 1 overtook Car 2 (Lap {ev['lap']}) | "
                f"Car 1 speed: {ev['overtaking_speed_mps']:.2f} m/s vs Car 2: {ev['overtaken_speed_mps']:.2f} m/s | "
                f"Clearance: {ev['clearance_m']:.2f} m"
            )
        elif self.leader == 1 and diff <= -5:
            self.leader = 2
            ev = {
                'overtake_id': len(self.overtakes) + 1,
                'time_s': round(time.monotonic() - self.start_time, 2),
                'overtaking_car': 'Car 2',
                'overtaken_car': 'Car 1',
                'lap': c2.lap_count + 1,
                'x': round(float(c2.x), 2),
                'y': round(float(c2.y), 2),
                'overtaking_speed_mps': round(float(max(c2.speed, c2.speed_pred)), 2),
                'overtaken_speed_mps': round(float(max(c1.speed, c1.speed_pred)), 2),
                'clearance_m': round(float(d), 2),
            }
            self.overtakes.append(ev)
            self.get_logger().info(
                f"OVERTAKE #{ev['overtake_id']}: Car 2 overtook Car 1 (Lap {ev['lap']}) | "
                f"Car 2 speed: {ev['overtaking_speed_mps']:.2f} m/s vs Car 1: {ev['overtaken_speed_mps']:.2f} m/s | "
                f"Clearance: {ev['clearance_m']:.2f} m"
            )

    def _loop(self):
        elapsed = time.monotonic() - self.start_time
        # Car 1 starts immediately; Car 2 starts 1.5s later for clean initial spacing
        self.car1.step(self.car2, start_delay_ok=True)
        self.car2.step(self.car1, start_delay_ok=(elapsed >= 1.5))
        self._check_overtake()

    def save_summary(self):
        summary = {
            'target_laps': self.target_laps,
            'car1_lap_times': [round(t, 3) for t in self.car1.lap_times],
            'car1_fastest_lap': round(min(self.car1.lap_times), 3) if self.car1.lap_times else None,
            'car2_lap_times': [round(t, 3) for t in self.car2.lap_times],
            'car2_fastest_lap': round(min(self.car2.lap_times), 3) if self.car2.lap_times else None,
            'total_overtakes': len(self.overtakes),
            'overtakes': self.overtakes,
        }
        out = os.path.join(self.base_dir, 'docs', 'two_car_overtaking_summary.json')
        with open(out, 'w') as f:
            json.dump(summary, f, indent=2)
        self.get_logger().info(f'Saved two-car overtaking summary -> {out}')


def main():
    laps = int(sys.argv[1]) if len(sys.argv) > 1 else 10
    rclpy.init()
    node = TwoCarOvertakingNode(target_laps=laps)
    try:
        while rclpy.ok() and not (node.car1.done and node.car2.done):
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.save_summary()
        if rclpy.ok():
            node.car1.publish_cmd(0.0, 0.0)
            node.car2.publish_cmd(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
