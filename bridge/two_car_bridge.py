#!/usr/bin/env python3
"""
ONE-simulator, TWO-car AutoDRIVE <-> ROS 2 bridge for Track 1 (Track1_TwoCar_Sim).

The simulator hosts both vehicles in a single scene (V1 and V2 in the AutoDRIVE
Socket API) and connects once on port 4567. This bridge:
  * publishes /autodrive/f1tenth_{1,2}/{ips,imu,lidar,throttle,steering}
  * subscribes /autodrive/f1tenth_{1,2}/{throttle_command,steering_command}
  * supports teleport ("co-simulation") of each car through
      /autodrive/f1tenth_{k}/cosim_enable (std_msgs/Int32)
      /autodrive/f1tenth_{k}/cosim_pose   (std_msgs/Float32MultiArray = [x, y, z, yaw], ROS frame)
    Car 2 is parked above the start line (CoSim enabled) until the race begins.
"""

import math
import os
import sys
import threading

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import Float32, Int32, Float32MultiArray, Header
from geometry_msgs.msg import Point
from sensor_msgs.msg import Imu, LaserScan

from gevent import pywsgi
from geventwebsocket.handler import WebSocketHandler
import socketio

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'controller'))
import two_car_common as common  # noqa: E402

NUM_CARS = 2
PORT = 4567

state = {}
for k in range(1, NUM_CARS + 1):
    state[k] = {
        'throttle': 0.0,
        'steering': 0.0,
        'cosim': 1 if k == 2 else 0,
        'pose': common.grid_pose(k, parked=(k == 2)),
    }

bridge_node = None
publishers = {}


def f32(v):
    m = Float32()
    m.data = float(v)
    return m


def make_imu(q, w, a, stamp):
    imu = Imu()
    imu.header = Header()
    imu.header.stamp = stamp
    imu.header.frame_id = 'imu'
    imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = [float(v) for v in q]
    imu.orientation_covariance = [0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0025]
    imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = [float(v) for v in w]
    imu.angular_velocity_covariance = [0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0025]
    imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = [float(v) for v in a]
    imu.linear_acceleration_covariance = [0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0025]
    return imu


def make_scan(rate, ranges, stamp):
    ls = LaserScan()
    ls.header = Header()
    ls.header.stamp = stamp
    ls.header.frame_id = 'lidar'
    ls.angle_min = -2.35619
    ls.angle_max = 2.35619
    ls.angle_increment = 0.004363323
    ls.time_increment = (1 / rate) / 360
    ls.scan_time = ls.time_increment * 360
    ls.range_min = 0.06
    ls.range_max = 10.0
    ls.ranges = ranges
    ls.intensities = []
    return ls


class BridgeNode(Node):
    def __init__(self):
        super().__init__('two_car_bridge')
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        for k in range(1, NUM_CARS + 1):
            ns = f'/autodrive/f1tenth_{k}'
            publishers[k] = {
                'throttle': self.create_publisher(Float32, f'{ns}/throttle', qos),
                'steering': self.create_publisher(Float32, f'{ns}/steering', qos),
                'ips': self.create_publisher(Point, f'{ns}/ips', qos),
                'imu': self.create_publisher(Imu, f'{ns}/imu', qos),
                'lidar': self.create_publisher(LaserScan, f'{ns}/lidar', qos),
            }
            self.create_subscription(Float32, f'{ns}/throttle_command', self._mk(k, 'throttle'), 10)
            self.create_subscription(Float32, f'{ns}/steering_command', self._mk(k, 'steering'), 10)
            self.create_subscription(Int32, f'{ns}/cosim_enable', self._mk_enable(k), 10)
            self.create_subscription(Float32MultiArray, f'{ns}/cosim_pose', self._mk_pose(k), 10)

    def _mk(self, k, key):
        def cb(msg):
            state[k][key] = float(np.round(msg.data, 3))
        return cb

    def _mk_enable(self, k):
        def cb(msg):
            state[k]['cosim'] = int(msg.data)
        return cb

    def _mk_pose(self, k):
        def cb(msg):
            if len(msg.data) >= 4:
                state[k]['pose'] = [float(v) for v in msg.data[:4]]
        return cb


def arr(s):
    return np.fromstring(s, dtype=float, sep=' ')


sio = socketio.Server(async_mode='gevent')


@sio.on('connect')
def connect(sid, environ):
    print('Connected!')


@sio.on('Bridge')
def bridge(sid, data):
    if not data:
        return
    stamp = bridge_node.get_clock().now().to_msg()
    reply = {}
    for k in range(1, NUM_CARS + 1):
        p = f'V{k} '
        try:
            pub = publishers[k]
            pub['throttle'].publish(f32(data[p + 'Throttle']))
            pub['steering'].publish(f32(data[p + 'Steering']))
            pos = arr(data[p + 'Position'])
            msg = Point()
            msg.x, msg.y, msg.z = float(pos[0]), float(pos[1]), float(pos[2])
            pub['ips'].publish(msg)
            pub['imu'].publish(make_imu(arr(data[p + 'Orientation Quaternion']),
                                        arr(data[p + 'Angular Velocity']),
                                        arr(data[p + 'Linear Acceleration']), stamp))
            if p + 'LIDAR Range Array' in data:
                pub['lidar'].publish(make_scan(float(data[p + 'LIDAR Scan Rate']),
                                               arr(data[p + 'LIDAR Range Array']).tolist(), stamp))
        except (KeyError, ValueError):
            pass

        st = state[k]
        x, y, z, yaw = st['pose']
        reply[p + 'Throttle'] = str(st['throttle'])
        reply[p + 'Steering'] = str(st['steering'])
        reply[p + 'CoSim'] = str(int(st['cosim']))
        reply[p + 'PosX'] = str(x)
        reply[p + 'PosY'] = str(y)
        reply[p + 'PosZ'] = str(z)
        reply[p + 'RotX'] = '0.0'
        reply[p + 'RotY'] = '0.0'
        reply[p + 'RotZ'] = str(math.sin(yaw / 2.0))
        reply[p + 'RotW'] = str(math.cos(yaw / 2.0))
    sio.emit('Bridge', data=reply)


def main():
    global bridge_node
    rclpy.init()
    bridge_node = BridgeNode()
    threading.Thread(target=rclpy.spin, args=(bridge_node,), daemon=True).start()
    print(f'Two-car AutoDRIVE bridge listening on port {PORT} (V1 -> f1tenth_1, V2 -> f1tenth_2)')
    app = socketio.WSGIApp(sio)
    pywsgi.WSGIServer(('', PORT), app, handler_class=WebSocketHandler).serve_forever()


if __name__ == '__main__':
    main()
