#!/usr/bin/env python3
"""Reactive Follow-the-Gap + Wall-Centering driver to map full Track 1."""

import csv
import math
import os
import time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class TrackExplorer(Node):
    def __init__(self):
        super().__init__('track_explorer')
        self.steer_pub = self.create_publisher(Float32, '/autodrive/f1tenth_1/steering_command', 10)
        self.throttle_pub = self.create_publisher(Float32, '/autodrive/f1tenth_1/throttle_command', 10)
        self.create_subscription(LaserScan, '/autodrive/f1tenth_1/lidar', self._lidar_cb, 10)
        self.create_subscription(Point, '/autodrive/f1tenth_1/ips', self._ips_cb, 10)

        self.start_x = None
        self.start_y = None
        self.left_start = False
        self.start_time = time.time()
        self.done = False
        self.ips_log = []
        self.reverse_until = 0.0
        self.reverse_steer = 0.0

        self.last_check_time = time.time()
        self.last_check_pos = None

    def _ips_cb(self, msg: Point):
        if self.done:
            return
        now = time.time()
        if not self.ips_log or math.hypot(msg.x - self.ips_log[-1][0], msg.y - self.ips_log[-1][1]) > 0.25:
            self.ips_log.append((msg.x, msg.y))
        if self.start_x is None:
            self.start_x = msg.x
            self.start_y = msg.y
            self.last_check_pos = (msg.x, msg.y)
            self.get_logger().info(f'Start position: ({msg.x:.2f}, {msg.y:.2f})')
            return

        if now - self.last_check_time > 2.0 and now > self.reverse_until:
            moved = math.hypot(msg.x - self.last_check_pos[0], msg.y - self.last_check_pos[1])
            self.last_check_time = now
            self.last_check_pos = (msg.x, msg.y)
            if moved < 0.15:
                self.reverse_steer = -self.reverse_steer if self.reverse_steer != 0.0 else 0.6
                self.reverse_until = now + 1.2
                self.get_logger().info(f'Stuck (moved {moved:.2f}m in 2s), reversing...')

        d = math.hypot(msg.x - self.start_x, msg.y - self.start_y)
        if d > 5.0 and len(self.ips_log) > 40:
            self.left_start = True
        elif self.left_start and d < 2.0 and (now - self.start_time) > 18.0:
            self.get_logger().info(f'Completed FULL mapping lap in {now - self.start_time:.1f}s ({len(self.ips_log)} pts)!')
            self._stop()
            self.done = True

    def _stop(self):
        for _ in range(3):
            self.steer_pub.publish(Float32(data=0.0))
            self.throttle_pub.publish(Float32(data=0.0))

    def _lidar_cb(self, msg: LaserScan):
        if self.done:
            return
        now = time.time()
        if now - self.start_time > 60.0:
            self.get_logger().info(f'Mapping timeout (60s), collected {len(self.ips_log)} pts.')
            self._stop()
            self.done = True
            return

        if now < self.reverse_until:
            self.steer_pub.publish(Float32(data=self.reverse_steer))
            self.throttle_pub.publish(Float32(data=-0.35))
            return

        ranges = np.array(msg.ranges, dtype=np.float32)
        ranges = np.where(np.isfinite(ranges), ranges, msg.range_max)
        ranges = np.clip(ranges, 0.0, 6.0)

        n = len(ranges)
        angles = msg.angle_min + np.arange(n) * msg.angle_increment
        mask = np.abs(angles) <= math.radians(85.0)
        front_r = ranges[mask]
        front_a = angles[mask]

        front_center = float(np.min(front_r[len(front_r)//2 - 25 : len(front_r)//2 + 25]))
        if front_center < 0.25:
            left_mean = float(np.mean(front_r[len(front_r)//2:]))
            right_mean = float(np.mean(front_r[:len(front_r)//2]))
            self.reverse_steer = -0.35 if left_mean > right_mean else 0.35
            self.reverse_until = now + 0.65
            self.steer_pub.publish(Float32(data=self.reverse_steer))
            self.throttle_pub.publish(Float32(data=-0.35))
            return

        min_idx = int(np.argmin(front_r))
        bubble_radius = 25
        proc = front_r.copy()
        lo = max(0, min_idx - bubble_radius)
        hi = min(len(proc), min_idx + bubble_radius + 1)
        proc[lo:hi] = 0.0

        free = proc > 1.0
        best_len = 0
        best_start = 0
        cur_len = 0
        cur_start = 0
        for i, val in enumerate(free):
            if val:
                if cur_len == 0:
                    cur_start = i
                cur_len += 1
                if cur_len > best_len:
                    best_len = cur_len
                    best_start = cur_start
            else:
                cur_len = 0

        if best_len > 0:
            # Aim slightly toward center of best gap
            mid_idx = best_start + best_len // 2
            max_idx = best_start + int(np.argmax(proc[best_start:best_start + best_len]))
            target_idx = int(0.5 * mid_idx + 0.5 * max_idx)
        else:
            target_idx = int(np.argmax(proc))

        target_angle = float(front_a[target_idx])
        steer_cmd = float(np.clip(0.85 * target_angle, -0.52, 0.52))
        throttle = 0.22 if abs(steer_cmd) < 0.2 else 0.16

        self.steer_pub.publish(Float32(data=steer_cmd))
        self.throttle_pub.publish(Float32(data=throttle))


def main():
    rclpy.init()
    node = TrackExplorer()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.05)
    node._stop()

    out_csv = '/home/nebir/leon/final_project/waypoints/track1_mapping_ips.csv'
    os.makedirs(os.path.dirname(out_csv), exist_ok=True)
    with open(out_csv, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['x', 'y'])
        for x, y in node.ips_log:
            w.writerow([f'{x:.4f}', f'{y:.4f}'])
    node.get_logger().info(f'Saved {len(node.ips_log)} IPS points to {out_csv}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
