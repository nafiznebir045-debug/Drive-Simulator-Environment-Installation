#!/usr/bin/env python3
"""
Path Player Node:
Reads the planned waypoint path once, drops any duplicated closing point so
index (N-1) -> 0 forms a clean wrap at the start/finish line, and publishes
the full Path once with TRANSIENT_LOCAL (latched) QoS so it stays available
to the tracking controller, RViz, and rosbag2 without streaming points as
steering commands.
"""

import csv
import math
import os
import sys
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


def load_waypoints(csv_path: str) -> np.ndarray:
    pts = []
    with open(csv_path, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            pts.append([float(row['x']), float(row['y'])])
    pts = np.asarray(pts, dtype=np.float64)
    if len(pts) > 2 and math.hypot(*(pts[0] - pts[-1])) < 1e-3:
        pts = pts[:-1]
    return pts


class PathPlayer(Node):
    def __init__(self, csv_path: str):
        super().__init__('path_player')
        self.waypoints = load_waypoints(csv_path)

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.path_pub = self.create_publisher(Path, '/planned_path', latched_qos)
        self._publish_once()
        self.get_logger().info(
            f'Published {len(self.waypoints)} waypoints ONCE on /planned_path '
            f'(TRANSIENT_LOCAL) from {csv_path}'
        )

    def _publish_once(self):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        n = len(self.waypoints)
        for i, (x, y) in enumerate(self.waypoints):
            nx, ny = self.waypoints[(i + 1) % n]
            yaw = math.atan2(ny - y, nx - x)
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.z = math.sin(0.5 * yaw)
            ps.pose.orientation.w = math.cos(0.5 * yaw)
            msg.poses.append(ps)
        self.path_pub.publish(msg)


def main():
    base_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    default_csv = os.path.join(base_dir, 'waypoints', 'smoothed_path.csv')
    csv_path = sys.argv[1] if len(sys.argv) > 1 else default_csv

    rclpy.init()
    node = PathPlayer(csv_path)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
