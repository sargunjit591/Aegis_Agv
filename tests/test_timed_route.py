#!/usr/bin/env python3
"""Simulated test of agv_timed_route.py's state machine.

The node is real, but nothing is spun: the clock is fake, /cmd_vel is caught
instead of published, and the AGV is a bicycle model at 0.27 m/s. The steering
motor runs up to 100 deg/s with a 0.08 s lag (about 8 deg of coast) and the wheel
rate is filtered the way the bridge does it. The IMU counts + = right, as on the
vehicle. This checks the logic only and proves nothing about hardware behaviour.

Run:  python3 tests/test_timed_route.py
"""
import json
import math
import os
import pathlib
import sys

os.environ['ROS_DOMAIN_ID'] = '77'          # never the vehicle's domain (42)
os.environ['ROS_LOCALHOST_ONLY'] = '1'
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / 'ubuntu_ros2'))

import numpy as np
import rclpy
from std_msgs.msg import String

import agv_timed_route as tr

V, L, RATE, DT = 0.27, 0.9, 100.0, 0.05
MOTOR_TAU_S, RATE_ALPHA = 0.08, 0.35      # steering lag; bridge steer_rate_alpha
fails = 0


def check(ok, what):
    global fails
    fails += not ok
    print(f'  {"ok  " if ok else "FAIL"} {what}')


class Catch:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append((m.linear.x, m.angular.z))


def run(argv, wall_y=-6.0, block=None, imu_flip=False, imu_dies_at=None, t_max=400.0):
    """Drive the node through the sim. block = (t0, t1): something 1 m ahead
    between those times. Returns (node, track, cmds)."""
    a = tr.build_parser().parse_args(argv)
    node = tr.TimedRoute(a)
    node.get_logger().set_level(rclpy.logging.LoggingSeverity.FATAL)
    tr.time.sleep = lambda s: None
    T = [100.0]
    node.clock = lambda: T[0]
    node.t_state = T[0]
    node.pub = Catch()
    x = y = th = wheel = omega = rate = 0.0
    lin = ang = 0.0
    track = []
    wx = np.arange(-8.0, 14.0, 0.05)
    while node.state != 'DONE' and T[0] - 100.0 < t_max:
        T[0] += DT
        for k in range(5):                              # 100 Hz wheel, 50 Hz rate estimate
            omega += (ang * RATE - omega) * (0.01 / MOTOR_TAU_S)
            wheel += omega * 0.01
            if k % 2:
                rate = RATE_ALPHA * omega + (1.0 - RATE_ALPHA) * rate
        v = V if lin > 0 else 0.0
        th += v * math.tan(math.radians(wheel)) / L * DT
        x += v * math.cos(th) * DT
        y += v * math.sin(th) * DT
        track.append((T[0] - 100.0, x, y, math.degrees(th), node.state, wheel))
        # wall along y = wall_y, as body-frame points
        dx, dy = wx - x, wall_y - y
        bx = dx * math.cos(th) + dy * math.sin(th)
        by = -dx * math.sin(th) + dy * math.cos(th)
        t = T[0] - 100.0
        if block and block[0] <= t <= block[1]:
            bx = np.concatenate([bx, np.full(5, 1.0)])
            by = np.concatenate([by, np.linspace(-0.1, 0.1, 5)])
        node.xy = (bx, by)
        node.scan_t = T[0]
        node.on_status(String(data=json.dumps({
            'steer_angle_deg': wheel, 'steer_rate_dps': rate, 'steer_fault': None,
            'estopped': False, 'target_v': 1.6 if lin else 0.8,
            'drive_v_forward': 1.6, 'drive_v_reverse': 1.38})))
        if imu_dies_at is None or t < imu_dies_at:
            yaw = tr.wrap180(math.degrees(th) * (1.0 if imu_flip else -1.0))
            node.on_imu(String(data=json.dumps({'ok': True, 'yaw_deg': yaw})))
        node.tick()
        lin, ang = node.pub.msgs[-1]
    cmds = node.pub.msgs
    node.destroy_node()
    return node, track, cmds


rclpy.init()

print('== pure logic ==')
check(tr.trim(0.0) == 0.0 and tr.trim(2.0) == 0.0, 'no trim inside 2.5 deg')
check(tr.trim(4.0) == 5.0 and tr.trim(-4.0) == -5.0, 'trim steers toward the wanted heading')
check(tr.trim(40.0) == 10.0 and tr.trim(-40.0) == -10.0, 'trim capped at 10 deg')
check(tr.wrap180(190.0) == -170.0 and tr.wrap180(-190.0) == 170.0, 'wrap180')
check(abs(tr.turn_radius(30.0) - 1.559) < 0.01, 'radius at 30 deg wheel')

print('== full route 6,2,2 left, wall on the last leg ==')
node, track, cmds = run(['--yes'])
check('object found' in (node.result or ''), f'ends on the object: {node.result}')
check(all(c[0] >= 0.0 for c in cmds), 'never commands reverse')
t1 = next(t for t in track if t[4] == 'TURN')
check(abs(t1[1] - 6.0) < 0.15 and abs(t1[2]) < 0.1, f'first turn starts at 6 m ({t1[1]:.2f}, {t1[2]:.2f})')
end = track[-1]
check(abs(tr.wrap180(end[3] - 270.0)) < 6.0, f'ends heading -y after three left turns ({end[3]:.0f} deg)')
check(abs(node.heading - 270.0) < 6.0, f'node heading unwrapped to 270 ({node.heading:.0f})')
check(1.0 < end[2] - (-6.0) <= 1.25, f'stopped {end[2] + 6.0:.2f} m from the wall')
r = tr.turn_radius(30.0)
check(abs(end[1] - (6.0 + r - r - 2.0 - r)) < 0.6, f'last leg runs down x = {end[1]:.2f} (expect about {4.0 - r:.2f})')
check(node.leg == 3 and node.n_stops == 0, 'three legs and turns done, no stops')

print('== something 1 m ahead for 8 s on leg 1 ==')
node, track, cmds = run(['--yes'], block=(5.0, 13.0))
held = [t for t in track if t[4] == 'HOLD']
check(node.n_stops == 1 and held, 'stops once and holds')
check(abs(held[0][1] - held[-1][1]) < 0.02, 'stands still in the hold')
check(held[-1][0] - held[0][0] >= 8.0, f'holds until it is clear (+resume): {held[-1][0] - held[0][0]:.1f} s')
t1 = next(t for t in track if t[4] == 'TURN')
check(abs(t1[1] - 6.0) < 0.2, f'leg clock paused: first turn still at 6 m ({t1[1]:.2f})')
check('object found' in (node.result or ''), 'still finishes the route')

print('== blocked for good ==')
node, track, cmds = run(['--yes'], block=(5.0, 1e9))
check('blocked for 30 s' in (node.result or ''), f'halts after the hold timeout: {node.result}')

print('== right turns ==')
node, track, cmds = run(['--yes', '--turn-dir', 'right'], wall_y=6.0)
check('object found' in (node.result or '') and abs(node.heading + 270.0) < 6.0,
      f'three right turns, heading {node.heading:.0f}: {node.result}')

print('== IMU sign wrong ==')
node, track, cmds = run(['--yes'], imu_flip=True)
check('wrong way' in (node.result or ''), f'halts in the first turn: {node.result}')
check(max(abs(t[3]) for t in track) < 25.0, 'before it has turned 25 deg')

print('== IMU stops publishing ==')
node, track, cmds = run(['--yes'], imu_dies_at=10.0)
check(node.result == 'IMU stale', f'halts: {node.result}')
check(track[-1][0] < 11.0, f'within 1 s ({track[-1][0]:.1f} s)')

print('== no object on the last leg ==')
node, track, cmds = run(['--yes', '--final-max', '3'], wall_y=-30.0)
check('no object within 3 m' in (node.result or ''), f'gives up: {node.result}')

print('== dry run ==')
node, track, cmds = run(['--dry-run'])
check('dry run' in (node.result or '') and all(c == (0.0, 0.0) for c in cmds),
      'plans and commands nothing')

rclpy.shutdown()
print('\nALL PASSED' if not fails else f'\n{fails} FAILED')
sys.exit(1 if fails else 0)
