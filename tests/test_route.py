#!/usr/bin/env python3
"""Route: path geometry, and the run against a fake clock, a kinematic
bicycle and a 2-D point world. No hardware: lgpio is mocked.

    python3 tests/test_route.py
"""
import argparse
import math
import os
import sys
import types

import numpy as np

_m = types.ModuleType('lgpio')
_m.BOTH_EDGES = 3
_m.gpiochip_open = lambda n: 0
_m.gpiochip_close = lambda h: 0
_m.gpio_get_chip_info = lambda h: (0, 54, 'gpiochip', 'pinctrl-rp1')
_m.gpio_claim_alert = lambda *a, **k: 0
_m.gpio_set_debounce_micros = lambda *a, **k: 0
_m.gpio_read = lambda h, p: 1 if p == 22 else 0
_m.callback = lambda h, p, e, f: types.SimpleNamespace(cancel=lambda: None)
sys.modules['lgpio'] = _m

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ubuntu_ros2'))
import agv_column_lap as L
import agv_route as R
from agv_route import route_path, path_left

# ---------------- geometry ----------------
p = route_path([6.0, 2.0, 3.0], 90.0, True, 2.0, 15.0)
assert np.allclose(p[0], [0, 0])
assert np.allclose(p[-1], [1.0, 4.0 - 15.0], atol=1e-6), p[-1]     # last leg heads -y from (1, 4)
assert abs(path_left(p, 0) - (6 + 2 + 3 + 15 + 3 * math.pi)) < 0.05
assert np.hypot(*np.diff(p, axis=0).T).max() < 0.08                # no jumps
k = int(np.argmin(np.hypot(p[:, 0] - 8.0, p[:, 1] - 2.0)))         # end of the first arc
assert np.hypot(p[k, 0] - 8.0, p[k, 1] - 2.0) < 0.03
pr = route_path([6.0], 90.0, False, 2.0, 5.0)                      # right turn mirrors
assert np.allclose(pr[-1], [8.0, -7.0], atol=1e-6), pr[-1]


# ---------------- run ----------------
class Clock:
    t = 100.0
    def monotonic(self): return Clock.t
    def sleep(self, s): pass


def circle(cx, cy, r, n=40):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], axis=1)


def run_sim(obstacles=(), seconds=600.0, imu_sgn=-1.0, wheel_bias=0.0, v=0.3, **over):
    """wheel_bias: deg the reported wheel angle is off (reported = real - bias).
    Returns (node, log of (t, state, x, y))."""
    import rclpy
    L.time = R.time = Clock()
    a = argparse.Namespace(
        legs=[6.0, 2.0, 3.0], turn_deg=90.0, turn_dir='left', radius=2.0, final_max=15.0,
        imu_sign='auto', imu_agree_deg=8.0, max_run=900.0, lidar_x=0.0, clearance=0.75, lookahead=1.2,
        max_xte=1.0, arrive_m=0.15, stop_distance=1.2, side_clear=0.8, half_width=0.55,
        resume_s=2.0, resume_margin=0.4, hold_timeout=30.0, stall_s=5.0,
        reverse_s=3.0, reverse_after=3.0, reverse_check_s=1.5, max_escapes=4,
        escape_stop=0.7, detour_m=1.3, detour_xte=0.5, skip_m=2.0, steer_lock_deg=35.0,
        steer_tol_deg=3.0, steer_rearm_deg=5.0, speed=0.5, m_per_count=0.006421,
        forward_bearing=-180.0, ignore_closer_than=0.12, noise_reject=2,
        camera='off', depth_topic='x', cam_stale_s=1.5, yes=True, dry_run=False)
    for key, val in over.items():
        setattr(a, key, val)
    if not rclpy.ok():
        rclpy.init()
    n = R.Route(a)
    world = np.vstack([circle(*o) for o in obstacles]) if obstacles else np.array([[1e3, 1e3]] * 3)
    x = y = yaw = 0.0
    wheel, travelled, sim_dir = 0.0, 0.0, 'forward'

    class FakeHall:
        def snapshot(self):
            return (int(round(travelled / a.m_per_count)), 0, 0, 0, 0.0, 1)
        def cancel(self): pass
    n.hall = FakeHall()
    cmds, log = [], []
    n.drive = lambda lin, ang=0.0: cmds.append((lin, ang))

    for _ in range(int(seconds * 20)):
        Clock.t += 0.05
        dx, dy = world[:, 0] - x, world[:, 1] - y
        c, s = math.cos(yaw), math.sin(yaw)
        n.xy = (dx * c + dy * s, -dx * s + dy * c)
        n.scan_t = n.status_t = n.imu_t = Clock.t
        n.steer_deg, n.steer_rate, n.direction = wheel - wheel_bias, 0.0, sim_dir
        n.imu_yaw = imu_sgn * math.degrees(yaw)
        cmds.clear()
        n.tick()
        lin, ang = cmds[-1] if cmds else (0.0, 0.0)
        sim_dir = 'reverse' if lin < 0 else 'forward' if lin > 0 else sim_dir
        step = v * 0.05 if lin > 0 else -v * 0.05 if lin < 0 else 0.0
        nx, ny = x + step * math.cos(yaw), y + step * math.sin(yaw)
        if step > 0 and obstacles and min(
                math.hypot(nx - o[0], ny - o[1]) - o[2] for o in obstacles) < 0.6:
            raise AssertionError(('drove into an obstacle', x, y))
        yaw += step * math.tan(math.radians(wheel)) / 0.9
        x, y, travelled = nx, ny, travelled + step
        wheel = max(-45.0, min(45.0, wheel + ang * 100.0 * 0.05))
        log.append((Clock.t, n.state, x, y))
        if n.state == 'DONE':
            break
    n.destroy_node()
    return n, log


def nearest(log, px, py):
    return min(math.hypot(x - px, y - py) for _, _, x, y in log)


# object on the last leg (which runs down x = 1 from y = 4): stops short of it
target = (1.0, -3.0, 0.3)
for sgn in (-1.0, 1.0):
    n, log = run_sim([target], imu_sgn=sgn)
    assert n.result.startswith('object found'), n.result
    _, _, x, y = log[-1]
    assert abs(x - 1.0) < 0.4 and 0.9 < y - (-3.0) - 0.3 < 1.35, (x, y)
    assert n.n_reverses == 0 and n.sign == sgn
    # went round the corners: passes the ends of legs 2 and 3
    assert nearest(log, 8.0, 4.0) < 0.4 and nearest(log, 3.0, 6.0) < 0.4, (
        nearest(log, 8.0, 4.0), nearest(log, 3.0, 6.0))
    print(f'  object on the last leg (IMU sign {sgn:+.0f}) -> {n.result}')

# nothing on the last leg: gives up at the end of it
n, log = run_sim([], final_max=4.0)
assert n.result.startswith('no object within'), n.result
print(f'  nothing on the last leg -> {n.result}')

# something on leg 1: backs up, goes round it, still finishes at the object
n, log = run_sim([(3.0, 0.0, 0.2), target])
assert n.result.startswith('object found'), n.result
assert n.n_reverses >= 1 and log[-1][3] < 0.0, (n.n_reverses, log[-1])
assert nearest(log, 3.0, 0.0) > 0.8
print(f'  obstacle on leg 1 -> {n.result} ({n.n_stops} stops, {n.n_reverses} reverses)')

# something on the middle of the first turn
n, log = run_sim([(7.4, 0.6, 0.2), target])
print(f'  obstacle on turn 1 -> {n.result} ({n.n_stops} stops, {n.n_reverses} reverses)')
assert n.result.startswith('object found') or 'stuck' in n.result or 'off the path' in n.result

# wheel angle zero 6 deg off: the IMU sees the curve the bicycle model does not
n, log = run_sim([target], wheel_bias=6.0)
assert n.result.startswith('IMU has turned'), n.result
print(f'  wheel zero 6 deg off -> {n.result[:60]}…')

# dry run: no command other than zero
n, log = run_sim([target], dry_run=True)
assert n.result.startswith('dry run') and log[-1][2:] == (0.0, 0.0), n.result

print('route: all checks passed')

# the real fault (2026-10-03): zero 1.5 deg off trips the guard on the 6 m leg ...
n, log = run_sim([target], wheel_bias=1.5)
print(f'  wheel zero 1.5 deg off, IMU sign auto -> {n.result}')
# ... with the IMU sign given, the heading is the IMU's from the start and it finishes
n, log = run_sim([target], wheel_bias=1.5, imu_sign='right')
assert n.result.startswith('object found'), n.result
assert n.sign == -1.0 and n.max_xte < 0.3, (n.sign, n.max_xte)
print(f'  wheel zero 1.5 deg off, --imu-sign right -> {n.result} (max off-path {n.max_xte:.2f} m)')
n, log = run_sim([target], wheel_bias=6.0, imu_sign='right')
print(f'  wheel zero 6 deg off, --imu-sign right -> {n.result} (max off-path {n.max_xte:.2f} m)')
