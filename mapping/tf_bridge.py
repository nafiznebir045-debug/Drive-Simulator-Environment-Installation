#!/usr/bin/env python3
"""Publishes odom -> f1tenth_1 and f1tenth_1 -> lidar TFs synced to LiDAR timestamps."""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, TransformStamped
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import TransformBroadcaster


class OdomTfBridge(Node):
    def __init__(self):
        super().__init__('odom_tf_bridge')
        self.tf_broadcaster = TransformBroadcaster(self)

        self.x = 0.0
        self.y = 0.0
        self.qx = 0.0
        self.qy = 0.0
        self.qz = 0.0
        self.qw = 1.0
        self.has_ips = False

        self.create_subscription(Point, '/autodrive/f1tenth_1/ips', self._ips_cb, 10)
        self.create_subscription(Imu, '/autodrive/f1tenth_1/imu', self._imu_cb, 10)
        self.create_subscription(LaserScan, '/autodrive/f1tenth_1/lidar', self._lidar_cb, 10)

    def _ips_cb(self, msg: Point):
        self.x = msg.x
        self.y = msg.y
        self.has_ips = True

    def _imu_cb(self, msg: Imu):
        self.qx = msg.orientation.x
        self.qy = msg.orientation.y
        self.qz = msg.orientation.z
        self.qw = msg.orientation.w

    def _lidar_cb(self, msg: LaserScan):
        if not self.has_ips:
            return
        stamp = msg.header.stamp

        t1 = TransformStamped()
        t1.header.stamp = stamp
        t1.header.frame_id = 'odom'
        t1.child_frame_id = 'f1tenth_1'
        t1.transform.translation.x = self.x
        t1.transform.translation.y = self.y
        t1.transform.translation.z = 0.0
        t1.transform.rotation.x = self.qx
        t1.transform.rotation.y = self.qy
        t1.transform.rotation.z = self.qz
        t1.transform.rotation.w = self.qw

        t2 = TransformStamped()
        t2.header.stamp = stamp
        t2.header.frame_id = 'f1tenth_1'
        t2.child_frame_id = 'lidar'
        t2.transform.translation.x = 0.2733
        t2.transform.translation.y = 0.0
        t2.transform.translation.z = 0.096
        t2.transform.rotation.w = 1.0

        self.tf_broadcaster.sendTransform([t1, t2])


def main():
    rclpy.init()
    node = OdomTfBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
