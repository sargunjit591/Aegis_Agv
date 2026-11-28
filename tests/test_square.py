#!/usr/bin/env python3
"""Simulated test of agv_square.py's state machine.

The node is real, but nothing is spun: the clock is fake, /cmd_vel is caught
instead of published, and the AGV is a bicycle model (rear axle at x, y; lidar
0.9 m ahead of it) at 0.27 m/s forward, 0.20 m/s in reverse. The steering motor
runs up to 100 deg/s with a 0.08 s lag and the wheel rate is filtered the way
the bridge does it. The IMU counts + = right, as on the vehicle. Reverse only
moves once the direction relay has been in reverse for 2 s (the prime quirk).
Walls are points; reverse is stopped dead at a wall (blind contact).
This checks the logic only and proves nothing about hardware behaviour.

Run:  python3 tests/test_square.py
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

import agv_square as sq

V, V_REV, L, RATE, DT = 0.27, 0.20, 0.9, 100.0, 0.05
MOTOR_TAU_S, RATE_ALPHA = 0.08, 0.35      # steering lag; bridge steer_rate_alpha
RELAY_DWELL_S = 2.0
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


def box(x0, x1, y0, y1, step=0.05):
    """Wall points of a rectangular room."""
    xs, ys = np.arange(x0, x1 + step, step), np.arange(y0, y1 + step, step)
    return (np.concatenate([xs, xs, np.full(ys.size, x0), np.full(ys.size, x1)]),
            np.concatenate([np.full(xs.size, y0), np.full(xs.size, y1), ys, ys]))


def wall_x(xw, y0=-12.0, y1=12.0, step=0.05):
    ys = np.arange(y0, y1, step)
    return np.full(ys.size, xw), ys


OPEN = box(-9.0, 9.0, -9.0, 9.0)            # far walls only: something for the scan to see


def run(argv, world=OPEN, room=None, offset=0.0, block=None, stuck=None, relay_dead=False,
        imu_flip=False, imu_dies_at=None, t_max=900.0):
    """world = (wx, wy) wall points. room = (x0, x1, y0, y1): the rear axle cannot
    leave it (contact). offset: physical wheel = reading + offset. block = (t0, t1):
    something 1 m ahead of the lidar between those times; stuck = t0: from then on,
    for good, and it moves with the AGV. relay_dead: reverse commands drive forward.
    Returns (node, track, cmds); track rows are
    (t, x, y, heading, state, wheel, lin, nearest wall to the lidar, v)."""
    node = sq.Square(sq.parse_args(argv))
    node.get_logger().set_level(rclpy.logging.LoggingSeverity.FATAL)
    sq.time.sleep = lambda s: None
    T = [100.0]
    node.clock = lambda: T[0]
    node.t_state = T[0]
    node.pub = Catch()
    x = y = th = wheel = omega = rate = 0.0
    lin = ang = 0.0
    direction, rev_since = 'forward', None
    wx, wy = world
    track = []
    while node.state != 'DONE' and T[0] - 100.0 < t_max:
        T[0] += DT
        t = T[0] - 100.0
        for k in range(5):                              # 100 Hz wheel, 50 Hz rate estimate
            omega += (ang * RATE - omega) * (0.01 / MOTOR_TAU_S)
            wheel += omega * 0.01
            if k % 2:
                rate = RATE_ALPHA * omega + (1.0 - RATE_ALPHA) * rate
        v = 0.0
        if lin > 0:
            direction, rev_since, v = 'forward', None, V
        elif lin < 0:
            if direction != 'reverse':
                direction, rev_since = 'reverse', t
            if relay_dead:
                v = V
            elif t - rev_since >= RELAY_DWELL_S:
                v = -V_REV
        nx, ny = x + v * math.cos(th) * DT, y + v * math.sin(th) * DT
        if room and not (room[0] + 0.3 <= nx <= room[1] - 0.3
                         and room[2] + 0.3 <= ny <= room[3] - 0.3):
            v = 0.0                                     # touching the wall: stands
        else:
            x, y = nx, ny
        th += v * math.tan(math.radians(wheel + offset)) / L * DT
        lx, ly = x + L * math.cos(th), y + L * math.sin(th)     # the lidar
        dx, dy = wx - lx, wy - ly
        bx = dx * math.cos(th) + dy * math.sin(th)
        by = -dx * math.sin(th) + dy * math.cos(th)
        near = float(np.hypot(dx, dy).min())
        track.append((t, x, y, math.degrees(th), node.state, wheel, lin, near, v))
        if (block and block[0] <= t <= block[1]) or (stuck is not None and t >= stuck):
            bx = np.concatenate([bx, np.full(5, 1.0)])
            by = np.concatenate([by, np.linspace(-0.1, 0.1, 5)])
        node.xy = (bx, by)
        node.scan_t = T[0]
        node.on_status(String(data=json.dumps({
            'steer_angle_deg': wheel, 'steer_rate_dps': rate, 'steer_fault': None,
            'estopped': False, 'direction': direction,
            'target_v': 1.6 if lin > 0 else 1.38 if lin < 0 else 0.8,
            'drive_v_forward': 1.6, 'drive_v_reverse': 1.38})))
        if imu_dies_at is None or t < imu_dies_at:
            yaw = sq.wrap180(math.degrees(th) * (1.0 if imu_flip else -1.0))
            node.on_imu(String(data=json.dumps({'ok': True, 'yaw_deg': yaw})))
        node.tick()
        lin, ang = node.pub.msgs[-1]
    cmds = node.pub.msgs
    node.destroy_node()
    return node, track, cmds


def fwd_clear(track):
    """Nearest the lidar came to a wall while moving forward."""
    return min((t[7] for t in track if t[8] > 0), default=99.0)


rclpy.init()
R = sq.turn_radius(30.0)

print('== pure logic ==')
check(sq.trim(0.0) == 0.0 and sq.trim(2.0) == 0.0, 'no trim inside 2.5 deg')
check(sq.trim(4.0) == 5.0 and sq.trim(-4.0) == -5.0, 'trim steers toward the wanted heading')
check(sq.trim(90.0) == 25.0 and sq.trim(-90.0) == -25.0, 'trim capped at 25 deg')
check(sq.trim(0.0, -18.0) == -20.0 and sq.trim(10.0, -18.0) == -10.0, 'trim rides on the bias')
check(sq.turn_target(1.0, 30.0, 0.0, 35.0) == 30.0 and sq.turn_target(-1.0, 30.0, 0.0, 35.0) == -30.0,
      'turn target = wheel angle')
check(sq.turn_target(1.0, 30.0, -18.0, 35.0) == 10.0 and sq.turn_target(1.0, 30.0, 18.0, 35.0) == 35.0,
      'turn target rides on the bias, inside lock')
check(sq.turn_target(1.0, 30.0, -40.0, 35.0) == 10.0 and sq.turn_target(-1.0, 30.0, 40.0, 35.0) == -10.0,
      'a turn never steers the other way')

print('== 3 m square, left, open floor ==')
node, track, cmds = run(['--yes'])
check('square complete' in (node.result or ''), f'finishes: {node.result}')
check(all(c[0] >= 0.0 for c in cmds) and node.n_backups == 0, 'never commands reverse')
turns = [t for i, t in enumerate(track) if t[4] == 'TURN' and track[i - 1][4] != 'TURN']
check(len(turns) == 4, f'four turns ({len(turns)})')
check(abs(turns[0][1] - 3.0) < 0.15 and abs(turns[0][2]) < 0.1,
      f'first turn starts at 3 m ({turns[0][1]:.2f}, {turns[0][2]:.2f})')
end = track[-1]
check(abs(node.heading - 360.0) < 8.0, f'heading back to the start: {node.heading:.0f} deg')
check(math.hypot(end[1], end[2]) < 0.8, f'ends at the start: ({end[1]:.2f}, {end[2]:.2f})')
check(abs(end[5]) < 6.0, f'wheel straightened: {end[5]:+.1f} deg')
xs, ys = [t[1] for t in track], [t[2] for t in track]
check(max(xs) < 3.0 + R + 0.5 and min(xs) > -R - 0.5 and max(ys) < 3.0 + 2 * R + 0.5
      and min(ys) > -0.5,
      f'footprint x {min(xs):.1f}..{max(xs):.1f}, y {min(ys):.1f}..{max(ys):.1f} m')
i_fin = next(i for i, t in enumerate(track) if t[4] == 'FINISH')
check(all(t[6] == 0.0 for t in track[i_fin + 1:]), 'no drive command after the last turn')
check(node.n_stops == 0 and not node.cut, 'no stops, no side cut')

print('== right ==')
node, track, cmds = run(['--yes', '--turn-dir', 'right'])
check('square complete' in (node.result or '') and abs(node.heading + 360.0) < 8.0,
      f'four right turns, heading {node.heading:.0f}')
check(min(t[2] for t in track) < -5.0, 'goes to the right')

print('== steering zero off: wheel reads 0 but sits 18 deg left (as on 2026-10-12) ==')
node, track, cmds = run(['--yes'], offset=18.0)
check('square complete' in (node.result or ''), f'finishes: {node.result}')
check(-20.0 <= node.bias < -10.0, f'learns the bias: {node.bias:+.1f} deg')
check(abs(node.heading - 360.0) < 10.0, f'heading {node.heading:.0f} deg')
end = track[-1]
check(math.hypot(end[1], end[2]) < 2.0, f'ends near the start: ({end[1]:.2f}, {end[2]:.2f})')
node, track, cmds = run(['--yes'], offset=-18.0)
check('square complete' in (node.result or '') and 10.0 < node.bias <= 20.0,
      f'and 18 deg right: bias {node.bias:+.1f} — {node.result}')

print('== wall across side 1, 3 m ahead of the start ==')
w = wall_x(3.0)
world = (np.concatenate([OPEN[0], w[0]]), np.concatenate([OPEN[1], w[1]]))
node, track, cmds = run(['--yes'], world=world)
check('square complete' in (node.result or ''), f'finishes: {node.result}')
check(node.n_backups >= 1 and any(c[0] < 0.0 for c in cmds), f'backs up ({node.n_backups} reverses)')
check(node.cut and node.cut[0][0] == 1, f'side 1 cut short: {node.cut}')
check(fwd_clear(track) > 0.6, f'never nearer than {fwd_clear(track):.2f} m to a wall going forward')
check(max(t[1] + L for t in track) < 3.0, 'the lidar never crosses the wall')
check(abs(node.heading - 360.0) < 10.0, f'four turns made: heading {node.heading:.0f} deg')
i_rev = next(i for i, t in enumerate(track) if t[4] == 'REVERSE')
i_hold = max(i for i, t in enumerate(track[:i_rev]) if t[4] == 'HOLD')
check(track[i_rev][0] - track[i_hold][0] >= 3.0, 'relay primed: 3 s between the hold and the reverse')
moved = track[i_hold][1] - min(t[1] for t in track[i_rev:i_rev + 200])
check(0.15 < moved < 1.1, f'reverse moved it back {moved:.2f} m')
rev = [t for t in track if t[4] == 'REVERSE']
check(max(abs(t[5]) for t in rev) < 8.0, 'wheel straight while reversing')

print('== closed 5 x 5 m room (the 6.1 m footprint does not fit) ==')
room = (-1.5, 3.5, -1.0, 4.0)
node, track, cmds = run(['--yes'], world=box(*room), room=room)
check('square complete' in (node.result or '') or 'reverses' in (node.result or ''),
      f'finishes or gives up cleanly: {node.result}')
check(fwd_clear(track) > 0.6, f'never nearer than {fwd_clear(track):.2f} m to a wall going forward')
check(all(not (t[8] > 0 and t[4] not in ('STRAIGHT', 'TURN')) for t in track),
      'forward motion only in STRAIGHT / TURN')
print(f'       ({node.n_backups} reverses, cut {[(n, round(m, 1)) for n, m in node.cut]})')

print('== something behind: reverse cannot move ==')
room = (-0.35, 9.0, -9.0, 9.0)             # wall right behind the start
w = wall_x(2.2)
world = (np.concatenate([OPEN[0], w[0]]), np.concatenate([OPEN[1], w[1]]))
node, track, cmds = run(['--yes'], world=world, room=room)
i0 = next(i for i, t in enumerate(track) if t[4] == 'REVERSE')
i1 = next(i for i in range(i0, len(track)) if track[i][4] != 'REVERSE')
dur = track[i1][0] - track[i0][0]
check(dur < 3.0, f'gives up the reverse early ({dur:.1f} s of 5)')
back = track[i0][1] - track[i1][1]
check(back < 0.2, f'stopped by the wall after {back:.2f} m')
check(node.result is not None, f'ends: {node.result}')

print('== something 1 m ahead for 3 s on side 1 (goes away) ==')
node, track, cmds = run(['--yes'], block=(5.0, 8.0))
held = [t for t in track if t[4] == 'HOLD']
check(node.n_stops == 1 and held and abs(held[0][1] - held[-1][1]) < 0.02,
      'stops once and stands still')
check(node.n_backups == 0 and all(c[0] >= 0.0 for c in cmds), 'does not reverse')
check('square complete' in (node.result or '') and not node.cut, 'then finishes the full square')

print('== something stuck 1 m ahead for good (moves with the AGV) ==')
node, track, cmds = run(['--yes'], stuck=5.0)
check('3 reverses in a row' in (node.result or ''), f'halts: {node.result}')
check(node.n_backups == 3, f'after exactly 3 reverses ({node.n_backups})')
check(sum(DT for t in track if t[8] < 0) <= 3 * 5.0 + 0.5, 'each reverse within --reverse-s')

print('== direction relay does not switch ==')
w = wall_x(6.0)
world = (np.concatenate([OPEN[0], w[0]]), np.concatenate([OPEN[1], w[1]]))
node, track, cmds = run(['--yes', '--side', '9'], world=world, relay_dead=True)
check('moving FORWARD' in (node.result or ''), f'halts: {node.result}')
i_hold = next(i for i, t in enumerate(track) if t[4] == 'HOLD')
crept = track[-1][1] - track[i_hold][1]
check(crept < 0.3, f'after creeping {crept:.2f} m toward the wall')

print('== --reverse-s 0 ==')
w = wall_x(3.0)
world = (np.concatenate([OPEN[0], w[0]]), np.concatenate([OPEN[1], w[1]]))
node, track, cmds = run(['--yes', '--reverse-s', '0'], world=world)
check('not allowed to reverse' in (node.result or ''), f'halts after the hold timeout: {node.result}')
check(all(c[0] >= 0.0 for c in cmds), 'never commands reverse')

print('== IMU sign wrong ==')
node, track, cmds = run(['--yes'], imu_flip=True)
check(node.result is not None and 'complete' not in node.result, f'halts: {node.result}')
check(max(abs(t[3]) for t in track) < 45.0, 'before it has turned 45 deg')

print('== IMU stops publishing ==')
node, track, cmds = run(['--yes'], imu_dies_at=10.0)
check(node.result == 'IMU stale' and track[-1][0] < 11.0, f'halts within 1 s: {node.result}')

print('== time limit ==')
node, track, cmds = run(['--yes', '--max-run', '20'])
check('time limit' in (node.result or ''), f'halts: {node.result}')

print('== dry run ==')
node, track, cmds = run(['--dry-run'])
check('dry run' in (node.result or '') and all(c == (0.0, 0.0) for c in cmds),
      'plans and commands nothing')

rclpy.shutdown()
print('\nALL PASSED' if not fails else f'\n{fails} FAILED')
sys.exit(1 if fails else 0)
