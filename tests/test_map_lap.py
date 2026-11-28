#!/usr/bin/env python3
"""Pure-logic tests for agv_map_lap.py: path geometry and a closed-loop
bicycle-model run (wheel rate ~100 deg/s, bang-bang like the bridge)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ubuntu_ros2'))
from agv_map_lap import (plan, Tracker, cumlen, headings, footprint_clearance,  # noqa: E402
                         WHEELBASE_M, FOOT_X, FOOT_HALF_W)
from agv_roam import steer_cmd  # noqa: E402

COL = np.array([5.30, 1.64])
A = np.array([0.39, 1.54])       # the column next to the start
AXLE = -0.9


def body_dist(rear, yaw, pt):
    """Distance from a point to the body box."""
    x0, x1 = FOOT_X[0] - AXLE, FOOT_X[1] - AXLE
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = pt[0] - rear[0], pt[1] - rear[1]
    px, py = dx * c + dy * s, -dx * s + dy * c
    ex = max(x0 - px, px - x1, 0.0)
    ey = max(abs(py) - FOOT_HALF_W, 0.0)
    return math.hypot(ex, ey)


def test_path_shape():
    path, end, h = plan((0.0, 0.0), 0.0, COL, 1.8, 1.5, AXLE)
    s = cumlen(path)
    assert np.all(np.diff(s) < 0.06), 'gaps in the path'
    hs = headings(path)
    jumps = np.abs((np.diff(hs) + math.pi) % (2 * math.pi) - math.pi)
    assert jumps.max() < math.radians(10), f'kink {math.degrees(jumps.max()):.1f} deg'
    # first leg roughly along the start heading
    assert abs(math.degrees(hs[0])) < 10.0
    # encloses the column: winding number around it ~ 1 (closed by the start-end gap)
    ang = np.unwrap(np.arctan2(path[:, 1] - COL[1], path[:, 0] - COL[0]))
    assert ang[-1] - ang[0] > math.radians(300), math.degrees(ang[-1] - ang[0])
    # base_link at the end is back at the start
    base_end = end - AXLE * np.array([math.cos(h), math.sin(h)])
    assert np.hypot(*base_end) < 0.02, base_end
    # body never within 0.3 m of a column centre's 0.25 m radius
    for col in (COL, A):
        dmin = min(body_dist(p, hh, col) for p, hh in zip(path, hs))
        assert dmin > 0.25 + 0.3, (col, dmin)
    print(f'path {s[-1]:.1f} m, encloses {math.degrees(ang[-1] - ang[0]):.0f} deg, '
          f'ends facing {math.degrees(h):+.0f}')


def test_footprint_clearance():
    path, _, _ = plan((0.0, 0.0), 0.0, COL, 1.8, 1.5, AXLE)
    c, _ = footprint_clearance(path, np.array([COL]), AXLE, step=1)
    assert 1.0 < c < 1.6, c
    c, _ = footprint_clearance(path, np.array([[3.0, 0.0]]), AXLE, step=1)
    assert c == 0.0


def simulate(x0=0.0, y0=0.0, yaw0=0.0, v=0.27, dt=0.05, wheel_rate=100.0, steer_lag=0.1,
             wheel_bias=0.0):
    path, end, _ = plan((x0, y0), yaw0, COL, 1.8, 1.5, AXLE)
    trk = Tracker(path, 1.2, 35.0)
    rear = np.array([x0, y0]) + AXLE * np.array([math.cos(yaw0), math.sin(yaw0)])
    yaw, wheel, rate, holding, target = yaw0, 0.0, 0.0, False, 0.0
    cmd_hist = [0.0] * int(steer_lag / dt + 1)
    min_col, min_a, max_xte = 9.0, 9.0, 0.0
    for k in range(int(200 / dt)):
        t, done = trk.update(rear, yaw)
        if done:
            break
        if t != target:
            target, holding = t, False
        cmd, holding = steer_cmd(target, wheel, rate, holding, 3.0, 5.0)
        cmd_hist.append(cmd)
        c = cmd_hist.pop(0)                     # bridge / motor delay
        rate = wheel_rate * c
        wheel = max(-35.0, min(35.0, wheel + rate * dt))
        true = math.radians(wheel + wheel_bias)
        rear = rear + v * dt * np.array([math.cos(yaw), math.sin(yaw)])
        yaw += v * dt * math.tan(true) / WHEELBASE_M
        min_col = min(min_col, body_dist(rear, yaw, COL))
        min_a = min(min_a, body_dist(rear, yaw, A))
        max_xte = max(max_xte, trk.xte)
    base = rear - AXLE * np.array([math.cos(yaw), math.sin(yaw)])
    return done, k * dt, base, min_col, min_a, max_xte, trk


def test_closed_loop():
    done, t, base, mc, ma, xte, trk = simulate()
    print(f'sim: done {done} in {t:.0f} s, base_link ends {np.hypot(*base):.2f} m from start, '
          f'body to B centre >= {mc:.2f} m, to A centre >= {ma:.2f} m, max off path {xte:.2f} m')
    assert done
    assert np.hypot(*base) < 0.5
    assert mc > 0.25 + 0.4 and ma > 0.25 + 0.4
    assert xte < 0.35


def test_closed_loop_wheel_zero_off():
    """AS5600 zero 4 deg off: still completes."""
    for bias in (-4.0, 4.0):
        done, t, base, mc, ma, xte, _ = simulate(wheel_bias=bias)
        print(f'bias {bias:+.0f}: done {done} {t:.0f} s, end {np.hypot(*base):.2f} m, '
              f'B {mc:.2f}, A {ma:.2f}, xte {xte:.2f}')
        assert done and np.hypot(*base) < 0.6 and mc > 0.5 and ma > 0.5


def test_closed_loop_start_offset():
    """Placed 0.3 m and 10 deg off the original start."""
    done, t, base, mc, ma, xte, _ = simulate(x0=-0.2, y0=0.3, yaw0=math.radians(10))
    print(f'offset start: done {done} {t:.0f} s, end {np.hypot(base[0] + 0.2, base[1] - 0.3):.2f} m, '
          f'B {mc:.2f}, A {ma:.2f}, xte {xte:.2f}')
    assert done and mc > 0.5 and ma > 0.5


if __name__ == '__main__':
    for f in (test_path_shape, test_footprint_clearance, test_closed_loop,
              test_closed_loop_wheel_zero_off, test_closed_loop_start_offset):
        f()
        print(f'PASS {f.__name__}')
