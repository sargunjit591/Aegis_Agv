#!/usr/bin/env python3
"""Column lap: pure geometry, and the FOLLOW / HOLD / REVERSE / DETOUR state
machine against a fake clock, a kinematic bicycle and a 2-D point world.
No hardware: lgpio is mocked, FIND is bypassed (column given directly).

    python3 tests/test_column_lap.py
"""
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
from agv_column_lap import lap_path, pursuit, imu_sign, path_clearance, detour_path

# ---------------- geometry ----------------
p = lap_path(4.0, 0.5, 2.0, True)
d = np.hypot(p[:, 0] - 4.0, p[:, 1] - 0.5)
assert abs(d.min() - 2.0) < 0.01, d.min()                  # never inside the circle
assert np.hypot(*p[0]) < 1e-6 and np.hypot(*p[-1]) < 1e-6  # starts and ends at the start
D = math.hypot(4.0, 0.5)
want = 2 * math.sqrt(D * D - 4.0) + (math.pi + 2 * math.asin(2.0 / D)) * 2.0
assert abs(np.hypot(*np.diff(p, axis=0).T).sum() - want) < 0.1
assert np.hypot(*np.diff(p, axis=0).T).max() < 0.08        # no jumps in the polyline
assert lap_path(1.9, 0.0, 2.0, True) is None               # start inside the circle
pr = lap_path(4.0, 0.5, 2.0, False)                        # other way round: mirror side
assert p[len(p) // 4, 1] < 0.5 < pr[len(pr) // 4, 1]
assert imu_sign(12.0, -9.0) == -1.0 and imu_sign(-12.0, -9.0) == 1.0
assert imu_sign(5.0, 4.0) is None and imu_sign(30.0, 1.0) == 0
wall = np.stack([np.full(50, 4.0), np.linspace(-3, 3, 50)])
assert path_clearance(p, wall[0], wall[1], 4.0, 0.5, 0.5) < 0.3
assert path_clearance(p, np.array([4.0]), np.array([0.5]), 4.0, 0.5, 0.5) is None
dp, nd = detour_path(p, 5, p[5, 0], p[5, 1], p[45, 0], p[45, 1], -1.0, 1.3, 2.0)
assert np.allclose(dp[0], p[5]) and np.allclose(dp[-1], p[-1])
# passes 1.3 m to the right of the block, and the detour part never comes nearer than that
dblock = np.hypot(dp[:nd, 0] - p[45, 0], dp[:nd, 1] - p[45, 1])
assert abs(dblock.min() - 1.3) < 0.05, dblock.min()
# starting right next to the block (reverse could not move): no room to get alongside first
dq, nq = detour_path(p, 30, p[35, 0], p[35, 1], p[45, 0], p[45, 1], -1.0, 1.3, 2.0)
assert np.hypot(dq[:nq, 0] - p[45, 0], dq[:nq, 1] - p[45, 1]).min() > 0.4
via = dp[int(np.argmin(dblock))]
t = p[46] - p[44]
assert t[0] * (via[1] - p[45, 1]) - t[1] * (via[0] - p[45, 0]) < 0      # right of travel
assert np.hypot(*np.diff(dp, axis=0).T).max() < 0.08
assert detour_path(p, 10, 0, 0, 50.0, 50.0, 1.0, 1.3, 2.0) is None      # block not on the path
assert detour_path(p, len(p) - 20, 0.3, 0.2, 0.0, 0.0, 1.0, 1.3, 2.0) is None   # path ends first

# ---------------- state machine ----------------
class Clock:
    t = 100.0
    def monotonic(self): return Clock.t
    def sleep(self, s): pass


def circle(cx, cy, r, n=40):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], axis=1)


def run_sim(obstacles=(), seconds=400.0, imu_sgn=-1.0, fwd_works=True, rear_free=True,
            relay_works=True, v=0.3, col=(4.0, 0.5, 0.4), **over):
    """Returns (node, log of (t, state, lin, ang, x, y, wheel))."""
    import argparse
    import rclpy
    L.time = Clock()
    a = argparse.Namespace(
        max_run=900.0, radius=2.0, side='auto', find_range=6.0, find_scans=5,
        find_timeout=15.0, lidar_x=0.0, clearance=0.75, lookahead=1.2, max_xte=1.0,
        arrive_m=0.15, stop_distance=1.2, side_clear=0.8, half_width=0.55,
        resume_s=2.0, resume_margin=0.4, hold_timeout=30.0, stall_s=5.0,
        reverse_s=3.0, reverse_after=3.0, reverse_check_s=1.5, max_escapes=4,
        escape_stop=0.7, detour_m=1.3, detour_xte=0.5, skip_m=2.0, steer_lock_deg=35.0,
        steer_tol_deg=3.0, steer_rearm_deg=5.0, speed=0.5, m_per_count=0.006421,
        forward_bearing=-180.0, ignore_closer_than=0.12, noise_reject=2,
        camera='off', depth_topic='x', cam_stale_s=1.5, yes=True, dry_run=False)
    for k, val in over.items():
        setattr(a, k, val)
    if not rclpy.ok():
        rclpy.init()
    n = L.Lap(a)
    # obstacles appear after the plan is made (something moved into the path)
    world = circle(col[0], col[1], 0.5 * col[2])
    x = y = yaw = 0.0
    wheel, travelled = 0.0, 0.0
    sim_dir = 'forward'

    class FakeHall:
        def snapshot(self):
            return (int(round(travelled / a.m_per_count)), 0, 0, 0, 0.0, 1)
        def cancel(self): pass
    n.hall = FakeHall()
    cmds, log = [], []
    n.drive = lambda lin, ang=0.0: cmds.append((lin, ang))

    def feed():
        dx, dy = world[:, 0] - x, world[:, 1] - y
        c, s = math.cos(yaw), math.sin(yaw)
        n.xy = (dx * c + dy * s, -dx * s + dy * c)
        n.scan_t = n.status_t = n.imu_t = Clock.t
        n.steer_deg, n.steer_rate, n.direction = wheel, 0.0, sim_dir
        n.imu_yaw = imu_sgn * math.degrees(yaw)

    # WAIT -> FIND with the column handed over, as FIND would after its N scans
    Clock.t += 0.05; feed(); n.tick()
    assert n.state == 'FIND', n.state
    n.col = col
    assert n.plan() is None
    world = np.vstack([world] + [circle(*o) for o in obstacles])
    n.imu0, n.idx = n.imu_yaw, 0
    n.goto('FOLLOW')

    for _ in range(int(seconds * 20)):
        Clock.t += 0.05
        feed()
        cmds.clear()
        n.tick()
        lin, ang = cmds[-1] if cmds else (0.0, 0.0)
        want = 'reverse' if lin < 0 else 'forward' if lin > 0 else sim_dir
        sim_dir = want
        step = 0.0
        if lin > 0 and fwd_works:
            step = v * 0.05
        elif lin < 0 and not relay_works:
            step = v * 0.05
        elif lin < 0 and rear_free:
            step = -v * 0.05
        # a solid obstacle: the AGV cannot drive through it
        nx, ny = x + step * math.cos(yaw), y + step * math.sin(yaw)
        # never nearer than the short stop distance (0.7 m, minus a tick), as in
        # test_roam_logic.py; ranges are from the lidar, here at the rear axle
        if step > 0 and obstacles and min(
                math.hypot(nx - o[0], ny - o[1]) - o[2] for o in obstacles) < 0.6:
            raise AssertionError(('drove into an obstacle', x, y))
        yaw += step * math.tan(math.radians(wheel)) / 0.9
        x, y, travelled = nx, ny, travelled + step
        wheel = max(-45.0, min(45.0, wheel + ang * 100.0 * 0.05))
        log.append((Clock.t, n.state, lin, ang, x, y, wheel))
        if n.state == 'DONE':
            break
    n.destroy_node()
    return n, log


def near_column(log, col=(4.0, 0.5)):
    return min(math.hypot(x - col[0], y - col[1]) for *_, x, y, _ in log)


# clean lap, IMU + = right: comes back to the start, stays ~2 m from the column
n, log = run_sim()
assert 'lap complete' in n.result, n.result
assert math.hypot(log[-1][4], log[-1][5]) < 0.5, (log[-1][4], log[-1][5])
assert near_column(log) > 1.5 and n.max_xte < 0.6, (near_column(log), n.max_xte)
assert n.sign == -1.0 and n.n_reverses == 0 and n.n_stops == 0
assert all(lin >= 0 for _, _, lin, *_ in log)

# IMU + = left: same result
n, log = run_sim(imu_sgn=+1.0)
assert 'lap complete' in n.result and n.sign == 1.0, (n.result, n.sign)
assert math.hypot(log[-1][4], log[-1][5]) < 0.5

# obstacle sitting on the outbound leg: stops, straightens, backs up, goes round, finishes
p = lap_path(4.0, 0.5, 2.0, True)
ob = (float(p[45, 0]), float(p[45, 1]), 0.15)              # ~2.2 m along the path
n, log = run_sim(obstacles=(ob,))
states = [s for _, s, *_ in log]
assert n.n_stops >= 1 and n.n_reverses >= 1, (n.n_stops, n.n_reverses, n.result)
assert 'REVERSE' in states and 'TURN' in states
# reverse only ever with the steering command at zero and the wheel near straight
assert all(ang == 0.0 and abs(w) < 8.0 for _, _, lin, ang, _, _, w in log if lin < 0)
assert 'lap complete' in n.result or 'reverse attempts' in n.result, n.result
print('  obstacle on the path ->', n.result.split(' — ')[0],
      f'({n.n_stops} stops, {n.n_reverses} reverses)')

# drive does not move it: the stall is caught by the halls within stall_s, it backs
# up and tries again, and ends on a halt (out of attempts, or backed off the path)
n, log = run_sim(fwd_works=False, seconds=200.0)
assert n.n_stalls >= 1 and n.n_reverses >= 1, (n.n_stalls, n.n_reverses)
assert 'reverse attempts' in n.result or 'off the path' in n.result, n.result
run = best = 0
for _, _, lin, *_ in log:
    run = run + 1 if lin > 0 else 0
    best = max(best, run)
assert best * 0.05 <= 5.0 + 0.5 + 0.11, best * 0.05

# something behind: the reverse is cut at the check time
n, log = run_sim(obstacles=(ob,), rear_free=False, seconds=200.0)
run = best = 0
for _, _, lin, *_ in log:
    run = run + 1 if lin < 0 else 0
    best = max(best, run)
assert best * 0.05 <= 1.5 + 0.3 + 0.11 + 0.5, best * 0.05   # + prime pulse

# relay stuck (reverse command drives FORWARD): halts within HALL_WRONG_M
n, log = run_sim(obstacles=(ob,), relay_works=False)
assert 'relay' in n.result, n.result

# --reverse-s 0: never reverses, gives up after the hold timeout
n, log = run_sim(obstacles=(ob,), reverse_s=0.0)
assert all(lin >= 0 for _, _, lin, *_ in log) and n.n_reverses == 0
assert 'blocked for' in n.result, n.result

import rclpy
rclpy.shutdown()
print('column lap: all checks passed')
