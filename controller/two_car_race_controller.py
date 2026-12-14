#!/usr/bin/env python3
"""
One-Simulator Two-Car Race Controller (Track 1)
Author: NEBIR (Nevir Nafiz Molla)

Scenario (all inside ONE AutoDRIVE simulator instance, Track1_TwoCar_Sim):
  PHASE 1  SOLO : Car 1 drives `solo_laps` (default 10) laps alone while Car 2 is parked above the grid.
  PHASE 2  GRID : both cars are placed side by side on the start grid (Car 1 left, Car 2 right).
  PHASE 3  RACE : both cars race `race_laps` (default 10) laps side by side, overtaking each other
                  without collision. Every overtake is logged (who overtook whom, lap, position,
                  speeds of both cars and lateral clearance).

Per-car control = adaptive Pure Pursuit (lateral) + curvature-preview PI speed control (longitudinal),
the same controller used for the single-car tests. The race layer adds:
  - per-waypoint left/right wall clearance (from the occupancy grid)
  - lap-alternating "attacker" role (attacker uses the fast profile, defender the stability profile)
  - lateral-offset overtaking: the rear attacker shifts to the roomier side, the defender yields
    to the opposite side just enough to keep >= 0.5 m lateral separation, only when the wall
    clearance allows it; otherwise the attacker holds behind until room opens up
  - rear-end protection (speed cap when closing on another car at short range)
"""

import argparse
import json
import math
import os
import sys
import time

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import binary_dilation

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32, Int32, Float32MultiArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import two_car_common as common  # noqa: E402

PROFILES = {
    'stability': dict(base=2.4, vmin=1.3, la_min=0.90, la_max=1.55, max_thr=0.105, ff=0.022, kp=0.032, ki=0.010),
    'fast': dict(base=3.1, vmin=1.5, la_min=1.00, la_max=1.75, max_thr=0.135, ff=0.023, kp=0.036, ki=0.011),
}

WHEELBASE = 0.324
MAX_STEER = 0.5236
SEARCH_WINDOW = 40

WALL_MARGIN = 0.42      # keep car center at least this far from a wall while offset [m]
SEPARATION = 0.48       # required lateral separation between car centers while side by side [m]
MAX_PASS_OFFSET = 0.28  # max lateral offset of the passing car [m]
INTERACT_RANGE = 4.5    # along-track distance at which cars start coordinating [m]
OFFSET_RATE = 0.8       # lateral offset slew rate [m/s]


def quat_to_yaw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


class Agent:
    def __init__(self, node: Node, car_id: int, wps: np.ndarray, tang, normals):
        self.node = node
        self.car_id = car_id
        self.ns = f'f1tenth_{car_id}'
        self.base_wps = wps.copy()
        self.wps = wps.copy()
        self.normals = normals.copy()
        self.n = len(wps)
        self.wp_spacing = float(np.mean(np.hypot(*np.diff(wps, axis=0).T)))

        # sensor state
        self.x = self.y = self.yaw = None
        self.x_pred = self.y_pred = self.yaw_pred = None
        self.prev_ips = None
        self.last_ips_time = None
        self.speed = 0.0
        self.speed_pred = 0.0
        self.front_min = self.left_min = self.right_min = 10.0

        self.steer_pub = node.create_publisher(Float32, f'/autodrive/{self.ns}/steering_command', 10)
        self.throttle_pub = node.create_publisher(Float32, f'/autodrive/{self.ns}/throttle_command', 10)
        self.cosim_en_pub = node.create_publisher(Int32, f'/autodrive/{self.ns}/cosim_enable', 10)
        self.cosim_pose_pub = node.create_publisher(Float32MultiArray, f'/autodrive/{self.ns}/cosim_pose', 10)
        node.create_subscription(Point, f'/autodrive/{self.ns}/ips', self._ips_cb, 10)
        node.create_subscription(Imu, f'/autodrive/{self.ns}/imu', self._imu_cb, 10)
        node.create_subscription(LaserScan, f'/autodrive/{self.ns}/lidar', self._lidar_cb, 10)

        self.reset_run()

    # ---------------- state ----------------
    def reset_run(self):
        self.wp_idx = None
        self.init_idx = 0
        self.total_progress = 0
        self.progress_since_lap = 0
        self.lap_count = 0
        self.lap_start_time = None
        self.lap_times = []
        self.integral_err = 0.0
        self.prev_err = 0.0
        self.last_steer_cmd = 0.0
        self.last_throttle_cmd = 0.0
        self.prev_time = time.monotonic()
        self.finished = False
        self.finish_time = None
        self.stop_until = None
        self.stopped = False
        self.lat_offset = 0.0
        self.profile = 'stability'
        self.wps = self.base_wps.copy()
        self.prev_ips = None
        self.speed = 0.0
        self.speed_pred = 0.0
        self.x_pred, self.y_pred, self.yaw_pred = self.x, self.y, self.yaw

    def abs_progress(self):
        return self.init_idx + self.total_progress

    def ready(self):
        return self.x is not None and self.yaw is not None

    # ---------------- callbacks ----------------
    def _ips_cb(self, msg: Point):
        now = time.monotonic()
        if self.prev_ips is None or (now - self.prev_ips[2]) >= 2.5:
            self.prev_ips = (msg.x, msg.y, now)
        else:
            dt = now - self.prev_ips[2]
            if dt >= 0.08:
                dx, dy = msg.x - self.prev_ips[0], msg.y - self.prev_ips[1]
                v = math.hypot(dx, dy) / dt
                if self.yaw is not None and (dx * math.cos(self.yaw) + dy * math.sin(self.yaw)) < 0.0:
                    v = -v
                self.speed = 0.80 * v + 0.20 * self.speed
                self.speed_pred = self.speed
                self.prev_ips = (msg.x, msg.y, now)
        self.x, self.y = msg.x, msg.y
        self.x_pred, self.y_pred = msg.x, msg.y
        self.last_ips_time = now

    def _imu_cb(self, msg: Imu):
        self.yaw = quat_to_yaw(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
        self.yaw_pred = self.yaw

    def _lidar_cb(self, msg: LaserScan):
        r = np.array(msg.ranges, dtype=np.float32)
        r = np.where(np.isfinite(r) & (r > msg.range_min), r, msg.range_max)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        front, left, right = r[np.abs(a) < 0.35], r[(a >= 0.25) & (a <= 1.2)], r[(a <= -0.25) & (a >= -1.2)]
        if len(front):
            self.front_min = float(np.min(front))
        if len(left):
            self.left_min = float(np.min(left))
        if len(right):
            self.right_min = float(np.min(right))

    # ---------------- commands ----------------
    def publish_cmd(self, steer, throttle, min_t=-0.5, max_t=0.2):
        s = float(np.clip(steer, -1.0, 1.0))
        t = float(np.clip(throttle, min_t, max_t))
        self.last_steer_cmd, self.last_throttle_cmd = s, t
        sm, tm = Float32(), Float32()
        sm.data, tm.data = s, t
        self.steer_pub.publish(sm)
        self.throttle_pub.publish(tm)

    def publish_cosim(self, enable: int, pose):
        e = Int32()
        e.data = int(enable)
        self.cosim_en_pub.publish(e)
        p = Float32MultiArray()
        p.data = [float(v) for v in pose]
        self.cosim_pose_pub.publish(p)

    # ---------------- path tracking ----------------
    def init_index(self):
        d = np.hypot(self.wps[:, 0] - self.x, self.wps[:, 1] - self.y)
        ni = int(np.argmin(d))
        fwd = self.wps[(ni + 5) % self.n] - self.wps[ni]
        if (math.cos(self.yaw) * fwd[0] + math.sin(self.yaw) * fwd[1]) < 0.0:
            self.node.get_logger().warn(f'[Car {self.car_id}] heading opposite to path direction!')
        self.wp_idx = ni
        self.init_idx = ni
        self.total_progress = 0
        self.progress_since_lap = 0
        self.lap_start_time = time.monotonic()
        self.node.get_logger().info(f'[Car {self.car_id}] path index initialised at {ni}/{self.n - 1} ({d[ni]:.2f} m)')

    def advance_index(self, px, py):
        idxs = (self.wp_idx + np.arange(SEARCH_WINDOW + 1)) % self.n
        d = np.hypot(self.wps[idxs, 0] - px, self.wps[idxs, 1] - py)
        k = int(np.argmin(d))
        if k == 0:
            return None
        new_idx = int(idxs[k])
        wrapped = new_idx < self.wp_idx
        self.wp_idx = new_idx
        self.progress_since_lap += k
        self.total_progress += k
        if wrapped:
            now = time.monotonic()
            if self.progress_since_lap < self.n // 2:
                self.progress_since_lap = 0
                self.lap_start_time = now
                return None
            lt = now - self.lap_start_time
            self.lap_start_time = now
            self.progress_since_lap = 0
            self.lap_count += 1
            self.lap_times.append(lt)
            return lt
        return None

    def lookahead_point(self, px, py, lookahead):
        n = self.n
        max_steps = int(math.ceil(2.0 * 1.9 / self.wp_spacing)) + 5
        prev_i = self.wp_idx
        prev_wp = self.wps[prev_i]
        prev_d = math.hypot(prev_wp[0] - px, prev_wp[1] - py)
        for off in range(1, max_steps):
            i = (self.wp_idx + off) % n
            cur = self.wps[i]
            cd = math.hypot(cur[0] - px, cur[1] - py)
            if cd >= lookahead:
                if cd > prev_d + 1e-6 and prev_d < lookahead:
                    t = float(np.clip((lookahead - prev_d) / (cd - prev_d), 0.0, 1.0))
                    return prev_wp + t * (cur - prev_wp), i
                return cur, i
            prev_wp, prev_d = cur, cd
        i = (self.wp_idx + int(math.ceil(lookahead / self.wp_spacing))) % n
        return self.wps[i], i

    def preview_curvature(self):
        n = self.n
        mk = 0.0
        for off in (0, 3, 6, 9, 12):
            p0 = self.wps[(self.wp_idx + off) % n]
            p1 = self.wps[(self.wp_idx + off + 3) % n]
            p2 = self.wps[(self.wp_idx + off + 6) % n]
            v1, v2 = p1 - p0, p2 - p1
            cross = v1[0] * v2[1] - v1[1] * v2[0]
            den = max(float(np.linalg.norm(v1) * np.linalg.norm(v2) * np.linalg.norm(p2 - p0)), 1e-6)
            mk = max(mk, abs(2.0 * cross / den))
        return mk

    def control(self, prof_name, offset_target, speed_cap, dt_rate):
        """One 50 Hz control step. Returns lap time if a lap was completed."""
        now = time.monotonic()
        prof = PROFILES[prof_name]
        self.profile = prof_name
        if self.wp_idx is None:
            self.init_index()

        dt = max(now - self.prev_time, 1e-3)
        self.prev_time = now
        if self.last_ips_time is not None and (now - self.last_ips_time) < 0.5:
            if (now - self.last_ips_time) > 0.005:
                acc = 75.0 * self.last_throttle_cmd - 1.4 * self.speed_pred \
                    - (0.6 * abs(self.last_steer_cmd) if self.speed_pred > 0.05 else 0.0)
                self.speed_pred = float(np.clip(self.speed_pred + acc * dt, 0.0, 8.0))
            omega = (self.speed_pred / WHEELBASE) * math.tan(self.last_steer_cmd * MAX_STEER)
            ny = self.yaw_pred + omega * dt
            if abs(wrap_pi(ny - self.yaw)) <= 0.35:
                self.yaw_pred = ny
            self.x_pred += self.speed_pred * math.cos(self.yaw_pred) * dt
            self.y_pred += self.speed_pred * math.sin(self.yaw_pred) * dt
        px, py, pyaw = self.x_pred, self.y_pred, self.yaw_pred

        lap_time = self.advance_index(px, py)

        # smooth lateral offset
        self.lat_offset += float(np.clip(offset_target - self.lat_offset, -dt_rate * dt, dt_rate * dt))

        span = max(prof['base'] - prof['vmin'], 0.1)
        frac = float(np.clip((abs(self.speed_pred) - prof['vmin']) / span, 0.0, 1.0))
        la = prof['la_min'] + frac * (prof['la_max'] - prof['la_min'])
        target, ti = self.lookahead_point(px, py, la)
        target = target + self.lat_offset * self.normals[ti]

        dx, dy = target[0] - px, target[1] - py
        lx = math.cos(-pyaw) * dx - math.sin(-pyaw) * dy
        ly = math.sin(-pyaw) * dx + math.cos(-pyaw) * dy
        curv = 2.0 * ly / max(lx * lx + ly * ly, 1e-4)
        steer = math.atan(WHEELBASE * curv) / MAX_STEER

        if self.left_min < 0.28:
            steer -= 0.45 * (0.28 - self.left_min) / 0.28
        if self.right_min < 0.28:
            steer += 0.45 * (0.28 - self.right_min) / 0.28

        eff = max(abs(curv), self.preview_curvature())
        cap = min(prof['base'], speed_cap)
        tspeed = float(np.clip(cap / (1.0 + 0.85 * eff), min(prof['vmin'], cap), cap))
        if self.front_min < 0.65:
            tspeed = min(tspeed, max(0.30, 1.0 * (self.front_min - 0.20)))

        err = tspeed - self.speed_pred
        self.integral_err = float(np.clip(self.integral_err + err * dt, -1.5, 1.5))
        thr = prof['ff'] * tspeed + prof['kp'] * err + prof['ki'] * self.integral_err
        min_thr = -0.012 if (self.speed_pred > tspeed + 0.06 and self.speed > 0.40) else 0.0
        max_thr = 0.042 if abs(self.speed) < 0.08 else prof['max_thr']
        self.publish_cmd(steer, thr, min_t=min_thr, max_t=max_thr)
        return lap_time

    def brake_stop(self):
        """Gentle stop; returns True when stationary."""
        now = time.monotonic()
        if self.stop_until is None:
            self.stop_until = now + 1.0
        if now < self.stop_until:
            self.publish_cmd(0.0, -0.012 if self.speed > 0.30 else 0.0, min_t=-0.015)
        else:
            self.publish_cmd(0.0, 0.0)
            self.stopped = True
        return self.stopped


class RaceNode(Node):
    def __init__(self, solo_laps, race_laps, out_json):
        super().__init__('two_car_race_controller')
        self.solo_laps = solo_laps
        self.race_laps = race_laps
        self.out_json = out_json

        self.wps = common.load_waypoints()
        self.tang, self.normals = common.path_tangents_normals(self.wps)
        self.n = len(self.wps)
        self.spacing = float(np.mean(np.hypot(*np.diff(self.wps, axis=0).T)))
        self._compute_free_space()

        self.car1 = Agent(self, 1, self.wps, self.tang, self.normals)
        self.car2 = Agent(self, 2, self.wps, self.tang, self.normals)
        self.cars = {1: self.car1, 2: self.car2}

        self.phase = 'WAIT'
        self.phase_t0 = time.monotonic()
        self.log = {
            'solo_laps_target': solo_laps, 'race_laps_target': race_laps,
            'solo': {}, 'race': {}, 'overtakes': [], 'events': [],
        }
        self.leader = None
        self.pass_side = 0
        self.pass_min_dist = None
        self.race_min_dist = float('inf')
        self.contact_events = 0
        self.targets = {1: 0.0, 2: 0.0}
        self.caps = {1: 99.0, 2: 99.0}
        self.last_cosim_pub = 0.0
        self.last_status = 0.0
        self.timer = self.create_timer(0.02, self._loop)
        self.get_logger().info(f'TwoCar race controller: solo={solo_laps} laps, race={race_laps} laps')

    # ---------- geometry ----------
    def _compute_free_space(self):
        base = common.BASE_DIR
        with open(os.path.join(base, 'maps', 'Track1_Exact.yaml')) as f:
            meta = yaml.safe_load(f)
        img = np.flipud(np.array(Image.open(os.path.join(base, 'maps', meta['image'])).convert('L')))
        occ = binary_dilation(img < 128, iterations=1)
        res = float(meta['resolution'])
        ox, oy = meta['origin'][0], meta['origin'][1]
        h, w = occ.shape

        def free_along(sign):
            out = np.zeros(self.n)
            for i in range(self.n):
                d = 0.0
                while d < 2.5:
                    p = self.wps[i] + sign * d * self.normals[i]
                    c = int(round((p[0] - ox) / res))
                    r = int(round((p[1] - oy) / res))
                    if r < 0 or c < 0 or r >= h or c >= w or occ[r, c]:
                        break
                    d += 0.05
                out[i] = d
            return out

        self.free_left = free_along(+1.0)
        self.free_right = free_along(-1.0)
        width = self.free_left + self.free_right
        self.get_logger().info(
            f'Track width along path: min {width.min():.2f} m, mean {width.mean():.2f} m, max {width.max():.2f} m')

    def _room(self, start_idx, length, side):
        idxs = (start_idx + np.arange(length)) % self.n
        free = self.free_left[idxs] if side > 0 else self.free_right[idxs]
        return max(0.0, float(free.min()) - WALL_MARGIN)

    # ---------- main loop ----------
    def _loop(self):
        c1, c2 = self.car1, self.car2
        now = time.monotonic()

        if self.phase == 'WAIT':
            if c1.ready() and c2.ready():
                if self.solo_laps <= 0:
                    self.phase = 'GRID'
                    self.phase_t0 = now
                    self.log['events'].append({'t_unix': time.time(), 'event': 'grid_placement_start'})
                    self.get_logger().info('=== PHASE 2: GRID — placing both cars side by side ===')
                else:
                    self.log['solo']['start_unix'] = time.time()
                    self.phase = 'SOLO'
                    c1.reset_run()
                    self.get_logger().info('=== PHASE 1: SOLO — Car 1 driving alone ===')
            return

        if self.phase == 'SOLO':
            if not c1.finished:
                lt = c1.control('stability', 0.0, 99.0, OFFSET_RATE)
                if lt is not None:
                    best = min(c1.lap_times)
                    self.get_logger().info(
                        f'[SOLO Car 1] LAP {self.solo_laps}/{c1.lap_count} | Time: {lt:.3f} s | Best: {best:.3f} s')
                    if c1.lap_count >= self.solo_laps:
                        c1.finished = True
                        self.log['solo']['lap_times'] = [round(t, 3) for t in c1.lap_times]
                        self.log['solo']['fastest_lap'] = round(best, 3)
                        self.log['solo']['end_unix'] = time.time()
            else:
                if c1.brake_stop() and abs(c1.speed) < 0.15:
                    self.phase = 'GRID'
                    self.phase_t0 = now
                    self.log['events'].append({'t_unix': time.time(), 'event': 'grid_placement_start'})
                    self.get_logger().info('=== PHASE 2: GRID — placing both cars side by side ===')
            return

        if self.phase == 'GRID':
            el = now - self.phase_t0
            if now - self.last_cosim_pub >= 0.1:
                self.last_cosim_pub = now
                if el < 3.0:
                    c1.publish_cosim(1, common.grid_pose(1))
                    c2.publish_cosim(1, common.grid_pose(2))
                else:
                    c1.publish_cosim(0, common.grid_pose(1))
                    c2.publish_cosim(0, common.grid_pose(2))
            c1.publish_cmd(0.0, 0.0)
            c2.publish_cmd(0.0, 0.0)
            if el > 5.0:
                c1.reset_run()
                c2.reset_run()
                self.phase = 'RACE'
                self.phase_t0 = now
                self.log['race']['start_unix'] = time.time()
                self.get_logger().info('=== PHASE 3: RACE — both cars racing side by side (GO!) ===')
            return

        if self.phase == 'RACE':
            self._race_step()
            return

    # ---------- race ----------
    def _attacker_id(self):
        unfinished = [k for k, c in self.cars.items() if not c.finished]
        if len(unfinished) == 1:
            return unfinished[0]
        lead_laps = max(self.car1.lap_count, self.car2.lap_count)
        return 1 if (lead_laps % 2 == 1) else 2

    def _race_step(self):
        c1, c2 = self.car1, self.car2
        now = time.monotonic()
        dt = 0.02

        # initial index must exist before coordination
        for c in (c1, c2):
            if c.wp_idx is None:
                c.init_index()

        att = self._attacker_id()
        self._coordinate(att)

        for k, c in self.cars.items():
            if c.finished and self._both_finished():
                continue
            prof = 'fast' if (k == att and not c.finished) else 'stability'
            lt = c.control(prof, self.targets[k], self.caps[k], OFFSET_RATE)
            if lt is not None and not c.finished:
                best = min(c.lap_times)
                self.get_logger().info(
                    f'[RACE Car {k}] LAP {self.race_laps}/{c.lap_count} | Time: {lt:.3f} s | Best: {best:.3f} s')
                if c.lap_count >= self.race_laps:
                    c.finished = True
                    c.finish_time = time.time()
                    self.get_logger().info(f'[RACE Car {k}] FINISHED {self.race_laps} laps — cruising until the other car finishes')

        self._track_overtakes()

        if self._both_finished():
            done = True
            for c in (c1, c2):
                done = c.brake_stop() and done
            if done:
                self._finish()

        if now - self.last_status > 5.0:
            self.last_status = now
            self.get_logger().info(
                f'[status] laps C1={c1.lap_count} C2={c2.lap_count} | speeds C1={c1.speed:.2f} C2={c2.speed:.2f} m/s '
                f'| min car dist={self.race_min_dist:.2f} m | overtakes={len(self.log["overtakes"])} | attacker=Car {att}')

    def _both_finished(self):
        return self.car1.finished and self.car2.finished

    def _coordinate(self, att):
        c1, c2 = self.car1, self.car2
        n = self.n
        t1 = {1: 0.0, 2: 0.0}
        caps = {1: 99.0, 2: 99.0}

        ds = ((c2.wp_idx - c1.wp_idx + n // 2) % n) - n // 2   # >0: car 2 ahead of car 1 (waypoints)
        gap_m = ds * self.spacing
        dist = math.hypot(c1.x - c2.x, c1.y - c2.y) if c1.x is not None and c2.x is not None else 99.0
        if dist < self.race_min_dist:
            self.race_min_dist = dist
        if dist < 0.30:
            self.contact_events += 1

        if abs(gap_m) < INTERACT_RANGE:
            if ds > 0:
                rear, front = c1, c2
            elif ds < 0:
                rear, front = c2, c1
            else:
                rear, front = (c1, c2) if c1.abs_progress() <= c2.abs_progress() else (c2, c1)
            window = int(min(70, max(24, abs(ds) + 18)))
            start = rear.wp_idx

            if rear.car_id == att and not rear.finished or (rear.car_id == att):
                # attacker behind -> attempt a pass
                best = None
                for side in (+1.0, -1.0):
                    a_r = min(self._room(start, window, side), MAX_PASS_OFFSET)
                    a_f_allow = self._room(start, window, -side)
                    a_f = min(a_f_allow, max(0.0, SEPARATION - a_r))
                    total = a_r + a_f
                    score = total + (0.08 if side == self.pass_side else 0.0)
                    if best is None or score > best[0]:
                        best = (score, side, a_r, a_f, total)
                _, side, a_r, a_f, total = best
                if total >= SEPARATION - 1e-6:
                    self.pass_side = side
                    t1[rear.car_id] = side * a_r
                    t1[front.car_id] = -side * a_f
                else:
                    t1[rear.car_id] = 0.0
                    t1[front.car_id] = 0.0
                    if abs(gap_m) < 1.6:
                        caps[rear.car_id] = max(0.9, abs(front.speed) * 0.95)

            # rear-end protection (any car closing on another from behind inside the same lane)
            d = np.array([front.x - rear.x, front.y - rear.y])
            fwd = np.array([math.cos(rear.yaw), math.sin(rear.yaw)])
            left = np.array([-fwd[1], fwd[0]])
            lon, lat = float(d @ fwd), float(d @ left)
            if 0.0 < lon < 1.0 and abs(lat) < 0.40:
                caps[rear.car_id] = min(caps[rear.car_id], max(0.8, abs(front.speed) * 0.92))

            # track the passing window for min clearance
            if self.pass_min_dist is None or dist < self.pass_min_dist:
                self.pass_min_dist = dist
        else:
            self.pass_min_dist = None
            self.pass_side = 0

        self.targets = t1
        self.caps = caps

    def _track_overtakes(self):
        c1, c2 = self.car1, self.car2
        rel = c1.abs_progress() - c2.abs_progress()   # waypoints
        margin = 4
        if self.leader is None:
            if abs(rel) >= margin:
                self.leader = 1 if rel > 0 else 2
            return
        new_leader = None
        if self.leader == 2 and rel >= margin:
            new_leader = 1
        elif self.leader == 1 and rel <= -margin:
            new_leader = 2
        if new_leader is None:
            return
        passer = self.cars[new_leader]
        passed = self.cars[3 - new_leader]
        self.leader = new_leader
        ev = {
            'overtake_id': len(self.log['overtakes']) + 1,
            't_unix': time.time(),
            't_race_s': round(time.time() - self.log['race']['start_unix'], 2),
            'overtaking_car': f'Car {new_leader}',
            'overtaken_car': f'Car {3 - new_leader}',
            'passer_lap': passer.lap_count + 1,
            'passed_lap': passed.lap_count + 1,
            'x': round(float(passer.x), 2),
            'y': round(float(passer.y), 2),
            'overtaking_speed_mps': round(float(abs(passer.speed)), 2),
            'overtaken_speed_mps': round(float(abs(passed.speed)), 2),
            'min_clearance_m': round(float(self.pass_min_dist if self.pass_min_dist is not None else
                                           math.hypot(c1.x - c2.x, c1.y - c2.y)), 2),
        }
        self.log['overtakes'].append(ev)
        self.get_logger().info(
            f"OVERTAKE #{ev['overtake_id']}: {ev['overtaking_car']} overtook {ev['overtaken_car']} "
            f"(lap {ev['passer_lap']}) | speeds {ev['overtaking_speed_mps']:.2f} vs {ev['overtaken_speed_mps']:.2f} m/s "
            f"| min clearance {ev['min_clearance_m']:.2f} m")
        self._save()

    def _save(self):
        c1, c2 = self.car1, self.car2
        self.log['race']['car1_lap_times'] = [round(t, 3) for t in c1.lap_times]
        self.log['race']['car2_lap_times'] = [round(t, 3) for t in c2.lap_times]
        self.log['race']['car1_fastest_lap'] = round(min(c1.lap_times), 3) if c1.lap_times else None
        self.log['race']['car2_fastest_lap'] = round(min(c2.lap_times), 3) if c2.lap_times else None
        self.log['race']['min_car_distance_m'] = round(self.race_min_dist, 3) if self.race_min_dist < 1e8 else None
        self.log['race']['close_contact_events'] = self.contact_events
        self.log['total_overtakes'] = len(self.log['overtakes'])
        os.makedirs(os.path.dirname(self.out_json), exist_ok=True)
        with open(self.out_json, 'w') as f:
            json.dump(self.log, f, indent=2)

    def _finish(self):
        if self.phase == 'DONE':
            return
        self.phase = 'DONE'
        self.log['race']['end_unix'] = time.time()
        self._save()
        self.get_logger().info(
            f'=== RACE COMPLETE | overtakes: {len(self.log["overtakes"])} | '
            f'min car distance {self.race_min_dist:.2f} m | summary -> {self.out_json} ===')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--solo-laps', type=int, default=10)
    ap.add_argument('--race-laps', type=int, default=10)
    ap.add_argument('--out', default=os.path.join(common.BASE_DIR, 'docs', 'two_car_race_summary.json'))
    a = ap.parse_args()

    rclpy.init()
    node = RaceNode(a.solo_laps, a.race_laps, a.out)
    try:
        while rclpy.ok() and node.phase != 'DONE':
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node._save()
        except Exception:
            pass
        if rclpy.ok():
            node.car1.publish_cmd(0.0, 0.0)
            node.car2.publish_cmd(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
