#!/usr/bin/env python3
"""
Visualizes the Track 1 map, Dijkstra raw path, PCHIP smoothed path,
and live vehicle position (both as ROS 2 Path topics and a live plot window).
"""

import csv
import os
import yaml
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from PIL import Image

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path


def load_csv(path: str):
    pts = []
    with open(path, 'r') as f:
        for row in csv.DictReader(f):
            pts.append((float(row['x']), float(row['y'])))
    return np.array(pts)


class PathVisualizer(Node):
    def __init__(self):
        super().__init__('path_visualizer')
        base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        self.raw = load_csv(os.path.join(base, 'waypoints', 'raw_path.csv'))
        self.smooth = load_csv(os.path.join(base, 'waypoints', 'smoothed_path.csv'))

        self.raw_pub = self.create_publisher(Path, '/raw_path', 10)
        self.smooth_pub = self.create_publisher(Path, '/smoothed_path', 10)
        self.car_x = None
        self.car_y = None
        self.create_subscription(Point, '/autodrive/f1tenth_1/ips', self._ips_cb, 10)
        self.create_timer(1.0, self._publish_paths)

        with open(os.path.join(base, 'maps', 'Track1_Exact.yaml')) as f:
            meta = yaml.safe_load(f)
        img = np.flipud(np.array(Image.open(os.path.join(base, 'maps', meta['image'])).convert('L')))
        res = float(meta['resolution'])
        ox, oy = meta['origin'][0], meta['origin'][1]
        h, w = img.shape
        extent = [ox, ox + w * res, oy, oy + h * res]

        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(7, 6))
        self.ax.imshow(img, cmap='gray', origin='lower', extent=extent)
        self.ax.plot(self.raw[:, 0], self.raw[:, 1], 'r--', linewidth=1.3, label='Dijkstra Raw Path')
        self.ax.plot(self.smooth[:, 0], self.smooth[:, 1], 'b-', linewidth=2.2, label='PCHIP Smoothed Path')
        self.car_dot, = self.ax.plot([], [], 'go', markersize=9, label='F1TENTH Car')
        self.ax.set_title('Track 1: Path Planning & Live Vehicle Position')
        self.ax.set_xlabel('X (m)')
        self.ax.set_ylabel('Y (m)')
        self.ax.legend(loc='upper right')
        self.ax.grid(True, alpha=0.3)
        self.fig.tight_layout()
        plt.show(block=False)

    def _ips_cb(self, msg: Point):
        self.car_x = msg.x
        self.car_y = msg.y

    def _to_path_msg(self, pts: np.ndarray) -> Path:
        p = Path()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        for x, y in pts:
            ps = PoseStamped()
            ps.header = p.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            p.poses.append(ps)
        return p

    def _publish_paths(self):
        self.raw_pub.publish(self._to_path_msg(self.raw))
        self.smooth_pub.publish(self._to_path_msg(self.smooth))

    def update_plot(self):
        if self.car_x is not None:
            self.car_dot.set_data([self.car_x], [self.car_y])
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()


def main():
    rclpy.init()
    node = PathVisualizer()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            node.update_plot()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
