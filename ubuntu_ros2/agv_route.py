#!/usr/bin/env python3
"""
============================================================
PROJECT AEGIS — ROUTE (straight legs joined by turns, then
straight until something is in the way)
============================================================
Drives a fixed route from where it stands:

    leg 1 -> turn -> leg 2 -> turn -> ... -> last turn -> straight on
    until the lidar (or the camera) has something inside the stop
    distance, and stops there.

  default: 6 m, left 90, 2 m, left 90, 3 m, left 90, straight to an object

The AGV cannot turn on the spot: every turn is an arc of --radius
(2.0 m = about 24 deg of wheel). A leg is the straight part only; the
arc comes after it, so each 90 deg turn also moves the AGV --radius
forward and --radius sideways.

Everything except the path and the ending is agv_column_lap.py: same
pure pursuit, same pose (halls + BNO085, IMU sign taken from the first
10 deg of turn), same stop corridor, same HOLD / blind REVERSE / detour
when something is on the path BEFORE the last leg, and the same halts.
Read the SAFETY block of agv_column_lap.py; it all applies.

  !! THE REVERSE IS BLIND !!  --reverse-s 0 = never reverse.

ADDED HERE
  * last leg, and the turn onto it: something inside the stop distance
    = arrived, stop, done
  * last leg runs at most --final-max m, then stops with "no object"
  * until the IMU sign is known the heading is the bicycle model
    (halls + AS5600). Halts if the IMU has turned --imu-agree-deg more
    than the bicycle model says in that time (wheel angle zero is off).
  * the route is checked against the scan before moving; anything
    nearer the path than --clearance is reported (not a halt: the
    stop corridor and the detour deal with it when it gets there)

PREREQUISITES (all running)
  sllidar_ros2, agv_motor_bridge.py (defaults = fixed-speed),
  agv_imu_node.py, depthai_ros_driver (RGBD) unless --camera off.

USAGE
  python3 agv_route.py --dry-run          # plan + scan check, no motion
  python3 agv_route.py
  python3 agv_route.py --legs 6,2,3 --turn-deg 90 --turn-dir left
============================================================
"""

import argparse
import math
import signal
import time

import numpy as np
import rclpy

from agv_roam import corridor_min, HALL_M_PER_COUNT
from agv_wheel_odom import WheelOdometry
from agv_column_lap import Lap, path_clearance, wrap_pi, WHEELBASE_M


# ---------------- pure logic (tested in tests/test_route.py) ----------------
def route_path(legs, turn_deg, left, radius, final_m, spacing=0.05):
    """Polyline from the origin heading +x: each leg straight, then an arc of
    turn_deg (left = counter-clockwise) of the given radius, then final_m
    straight. Returns Nx2."""
    s = 1.0 if left else -1.0
    sweep = math.radians(turn_deg)
    p, h, out = np.zeros(2), 0.0, []

    def straight(length):
        nonlocal p
        n = max(2, int(length / spacing))
        d = np.array([math.cos(h), math.sin(h)])
        out.append(p + np.outer(np.linspace(0.0, length, n, endpoint=False), d))
        p = p + length * d

    for leg in legs:
        straight(leg)
        c = p + radius * np.array([-s * math.sin(h), s * math.cos(h)])
        phi = h - s * math.pi / 2.0                       # centre -> arc start
        n = max(2, int(sweep * radius / spacing))
        ang = phi + s * np.linspace(0.0, sweep, n, endpoint=False)
        out.append(c + radius * np.stack([np.cos(ang), np.sin(ang)], axis=1))
        h += s * sweep
        p = c + radius * np.array([math.cos(phi + s * sweep), math.sin(phi + s * sweep)])
    straight(final_m)
    out.append(p[None, :])
    return np.vstack(out)


def path_left(path, idx):
    """Path length from index idx to the end, m."""
    return float(np.hypot(*np.diff(path[idx:], axis=0).T).sum()) if idx < len(path) - 1 else 0.0


# ---------------- node ----------------
class Route(Lap):

    def start(self):
        """Replaces FIND: lay the route down from the current pose."""
        a = self.a
        self.steer_ang = 0.0
        self.drive(0.0, 0.0)
        self.path = route_path(a.legs, a.turn_deg, a.turn_dir == 'left', a.radius, a.final_max)
        self.col = (1e6, 1e6, 0.0)                 # no column; keeps Lap's bookkeeping quiet
        self.ccw = a.turn_dir == 'left'            # first detour goes to the outside of the turns
        x, y = self.xy
        front = x > 0.2
        n_final = int(a.final_max / 0.05)
        c = path_clearance(self.path[:-n_final], x[front] + a.lidar_x, y[front], 1e6, 1e6, 0.0)
        ahead = corridor_min(x, y, a.half_width, a.noise_reject)
        f = lambda v: '--' if v is None else f'{v:.2f} m'
        end = self.path[-n_final]
        self.get_logger().info(
            f'PLAN legs {a.legs} m, {a.turn_dir} {a.turn_deg:.0f} deg after each (radius '
            f'{a.radius:.1f} m), route {path_left(self.path, 0) - a.final_max:.1f} m to the last '
            f'leg, which starts at x {end[0]:+.2f} y {end[1]:+.2f} m | now: lidar ahead '
            f'{f(ahead)}, camera ahead {f(self.cam)}, nearest scan point to the route {f(c)}')
        if c is not None and c < a.clearance:
            self.get_logger().warn(
                f'something seen from here is {c:.2f} m from the route (want '
                f'{a.clearance:.2f} m) — it will have to stop / go round it')
        if a.dry_run:
            self.halt('dry run — route planned, no motion')
            return
        self.x = self.y = self.yaw = 0.0
        self.bike = WheelOdometry(a.m_per_count, WHEELBASE_M)
        self.imu0 = self.imu_yaw
        if a.imu_sign != 'auto':                   # known mounting: IMU heading from the first metre
            self.sign = 1.0 if a.imu_sign == 'left' else -1.0
        self.idx = 0
        self.goto('FOLLOW')

    def update_pose(self, now):
        if not super().update_pose(now):
            return False
        if self.sign is None and self.imu0 is not None:
            imu = abs(math.degrees(wrap_pi(math.radians(self.imu_yaw - self.imu0))))
            bike = abs(math.degrees(self.bike.theta))
            if imu - bike > self.a.imu_agree_deg:
                self.halt(f'IMU has turned {imu:.1f} deg, bicycle model (halls + wheel angle) '
                          f'says {bike:.1f} deg — wheel angle zero is off; re-home the '
                          f'steering (/agv/steer_home) with the wheel straight')
                return False
        return True

    def tick(self):
        a = self.a
        if self.state == 'FIND':
            self.start()
            return
        if self.state == 'FOLLOW' and self.xy is not None:
            rem = path_left(self.path, self.idx)
            # on the last leg, or in the turn onto it: an object there is the goal,
            # not something to back away from
            if rem <= a.final_max + math.radians(a.turn_deg) * a.radius:
                front = corridor_min(self.xy[0], self.xy[1], a.half_width, a.noise_reject)
                cam = self.cam if a.camera != 'off' else None
                ahead = min(v for v in (front, cam, 99.0) if v is not None)
                if ahead <= (a.escape_stop if self.squeezed else a.stop_distance):
                    src = 'camera' if front is None or (cam is not None and cam < front) else 'lidar'
                    self.drive(0.0, 0.0)
                    self.halt(f'object found {ahead:.2f} m ahead ({src}) — stopped at '
                              f'{self.x:+.2f} {self.y:+.2f} m, {self.dist:.1f} m driven')
                    return
                if rem <= a.arrive_m + 0.05:
                    self.drive(0.0, 0.0)
                    self.halt(f'no object within {a.final_max:.0f} m on the last leg — stopped '
                              f'at {self.x:+.2f} {self.y:+.2f} m, {self.dist:.1f} m driven')
                    return
        super().tick()


# ================= main =================
def main():
    p = argparse.ArgumentParser(description='AGV: straight legs and turns, then straight to an object')
    p.add_argument('--legs', type=lambda s: [float(v) for v in s.split(',')], default=[6.0, 2.0, 3.0],
                   help='straight legs in m, a turn after each (default 6,2,3)')
    p.add_argument('--turn-deg', type=float, default=90.0, help='heading change of each turn')
    p.add_argument('--turn-dir', choices=('left', 'right'), default='left')
    p.add_argument('--radius', type=float, default=2.0,
                   help='turn radius, m (1.3 = full lock; 1.50 V stalls near lock)')
    p.add_argument('--final-max', type=float, default=15.0,
                   help='give up on the last leg after this many m with no object')
    p.add_argument('--imu-agree-deg', type=float, default=8.0,
                   help='halt if the IMU turns this much more than the bicycle model '
                        'before the IMU sign is known')
    p.add_argument('--imu-sign', choices=('auto', 'left', 'right'), default='auto',
                   help='which way /agv/imu yaw counts positive (measured 2026-10-03: right). '
                        'auto = take it from the first 10 deg of turn; heading is the '
                        'bicycle model until then')
    p.add_argument('--max-run', type=float, default=900.0, help='hard time limit, s')
    p.add_argument('--lidar-x', type=float, default=0.6,
                   help='lidar ahead of the rear axle, m')
    p.add_argument('--clearance', type=float, default=0.75,
                   help='report scan points nearer the route than this, m')
    p.add_argument('--lookahead', type=float, default=1.2, help='pure-pursuit look-ahead, m')
    p.add_argument('--max-xte', type=float, default=1.0, help='halt this far off the path, m')
    p.add_argument('--arrive-m', type=float, default=0.15)
    p.add_argument('--stop-distance', type=float, default=1.2,
                   help='stop for anything this near ahead (from the lidar), m')
    p.add_argument('--side-clear', type=float, default=0.8,
                   help='the side being turned into must be clearer than this, m')
    p.add_argument('--half-width', type=float, default=0.55, help='half the stop corridor, m')
    p.add_argument('--resume-s', type=float, default=2.0)
    p.add_argument('--resume-margin', type=float, default=0.4)
    p.add_argument('--hold-timeout', type=float, default=30.0)
    p.add_argument('--stall-s', type=float, default=5.0,
                   help='drive commanded this long with the wheel not turning = blocked')
    p.add_argument('--reverse-s', type=float, default=3.0,
                   help='BLIND reverse when blocked, s (0 = never reverse)')
    p.add_argument('--reverse-after', type=float, default=3.0)
    p.add_argument('--reverse-check-s', type=float, default=1.5)
    p.add_argument('--max-escapes', type=int, default=4)
    p.add_argument('--escape-stop', type=float, default=0.7)
    p.add_argument('--detour-m', type=float, default=1.3)
    p.add_argument('--skip-m', type=float, default=2.0)
    p.add_argument('--detour-xte', type=float, default=0.5)
    p.add_argument('--steer-lock-deg', type=float, default=35.0)
    p.add_argument('--steer-tol-deg', type=float, default=3.0)
    p.add_argument('--steer-rearm-deg', type=float, default=5.0)
    p.add_argument('--speed', type=float, default=0.5,
                   help='cmd_vel linear.x (fixed-speed bridge: only the sign matters)')
    p.add_argument('--m-per-count', type=float, default=HALL_M_PER_COUNT)
    p.add_argument('--forward-bearing', type=float, default=-180.0)
    p.add_argument('--ignore-closer-than', type=float, default=0.12)
    p.add_argument('--noise-reject', type=int, default=2)
    p.add_argument('--camera', choices=('required', 'off'), default='required')
    p.add_argument('--depth-topic', default='/oak/stereo/image_raw')
    p.add_argument('--cam-stale-s', type=float, default=1.5)
    p.add_argument('--hall-log', default=None, metavar='FILE',
                   help='write every raw hall edge (tick_ns,gpio,level) to FILE')
    p.add_argument('--yes', action='store_true', help='skip the confirmation prompt')
    p.add_argument('--dry-run', action='store_true')
    a = p.parse_args()
    if a.radius < 1.3:
        p.error('--radius below 1.3 m needs more than the 35 deg steering lock')

    print('=' * 70)
    print('  AGV ROUTE  ' + ('(reverses BLIND when blocked — keep clear behind)'
                             if a.reverse_s > 0 else '(forward only — never reverses)'))
    print(f'  legs {a.legs} m | {a.turn_dir} {a.turn_deg:.0f} deg after each, radius '
          f'{a.radius:.1f} m | then straight to an object (max {a.final_max:.0f} m)')
    print(f'  stop <= {a.stop_distance:.2f} m ahead | camera {a.camera} | off-path limit '
          f'{a.max_xte:.1f} m | limit {a.max_run:.0f} s')
    if a.dry_run:
        print('  *** DRY RUN — plans and checks the scan, commands no motion ***')
    print('=' * 70, flush=True)

    rclpy.init()

    if not a.dry_run:
        if not a.yes and input('Room clear of people (BEHIND too) and power within '
                               'reach? (yes/no): ').strip().lower() != 'yes':
            print('Aborting.')
            if rclpy.ok():
                rclpy.shutdown()
            return
        for i in (3, 2, 1):
            print(f'  starting in {i} …', flush=True)
            time.sleep(1.0)

    node = Route(a)
    if a.hall_log:
        node.hall.log = []

    def on_sig(_s, _f):
        print('\nstop signal — stopping AGV')
        node.halt('user abort')
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    try:
        while rclpy.ok() and node.state != 'DONE':
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.halt('shutdown')
        _, tr, inv, mis, rate, _ = node.hall.snapshot()
        print(f'\nRESULT: {node.result or "shutdown"}  ({node.n_stops} stops, '
              f'{node.n_stalls} stalls, {node.n_reverses} reverses)', flush=True)
        print(f'  driven {node.dist:.2f} m | end position {node.x:+.2f} {node.y:+.2f} m, heading '
              f'{math.degrees(node.yaw):+.0f} deg | max off-path {node.max_xte:.2f} m | IMU sign '
              f'{"not determined" if node.sign is None else ("+ = left" if node.sign > 0 else "+ = right")}'
              f' | hall edges {tr}, invalid {inv}, missed {mis}, peak {rate:.0f} Hz', flush=True)
        if a.hall_log:
            with node.hall.lock:
                rows = list(node.hall.log)
            with open(a.hall_log, 'w') as f:
                f.write(f'# pins 17,27,22 start_state {node.hall.start_state:03b}\n')
                for t, g, lv in rows:
                    f.write(f'{t},{g},{lv}\n')
            print(f'  [{len(rows)} raw hall edges written to {a.hall_log}]')
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
