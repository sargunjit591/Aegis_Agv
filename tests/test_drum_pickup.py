#!/usr/bin/env python3
"""Mock tests for agv_drum_pickup.py: rear-lidar frame, drum fit, reverse planner.
Run: python3 tests/test_drum_pickup.py   (or pytest)"""
import math
import os
import sys
from types import SimpleNamespace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'ubuntu_ros2'))
from agv_drum_pickup import (build_parser, rear_points, find_drum, plan_step,  # noqa: E402
                             reverse_kinematics, drum_in_axle_frame, DRUM_DIA_M)

A = build_parser().parse_args([])
PLAY = 0.019            # 0.75 in each side of the open-gap centre


def scan_of(points_behind_right, n=720):
    """Fake rear scan (raw angles -pi..pi, raw 180 deg = straight back, yaw 0)."""
    ranges = np.full(n, np.inf)
    inc = 2 * math.pi / n
    for xb, yr in points_behind_right:
        # base frame: x fwd = -xb, y left = -yr
        ang = math.atan2(-yr, -xb)
        i = int(round((ang + math.pi) / inc)) % n
        r = math.hypot(xb, yr)
        if r < ranges[i]:
            ranges[i] = r
    return ranges, -math.pi, inc


def drum_arc(cx, cy, r=DRUM_DIA_M / 2, noise=0.002, rng=None):
    rng = rng or np.random.default_rng(0)
    pts = []
    for t in np.linspace(0, 2 * math.pi, 400, endpoint=False):
        px, py = cx + r * math.cos(t), cy + r * math.sin(t)
        # keep only the side facing the lidar
        if (px - cx) * px + (py - cy) * py < 0:
            pts.append((px + rng.normal(0, noise), py + rng.normal(0, noise)))
    return pts


def test_rear_frame_signs():
    rng, a0, inc = scan_of([(2.0, 0.0), (3.0, 1.0), (3.0, -1.0)])
    x, y = rear_points(rng, a0, inc, 0.0)
    pts = sorted(zip(np.round(x, 2), np.round(y, 2)))
    assert (2.0, 0.0) in pts and (3.0, 1.0) in pts and (3.0, -1.0) in pts, pts


def test_find_drum_on_scan():
    pts = drum_arc(3.73, 0.67) + [(4.19, -1.5 - 0.04 * k) for k in range(10)]   # + pillar face
    rng, a0, inc = scan_of(pts)
    x, y = rear_points(rng, a0, inc, 0.0)
    d = find_drum(x, y)
    assert d is not None
    assert abs(d[0] - 3.73) < 0.02 and abs(d[1] - 0.67) < 0.02, d
    assert abs(d[2] - DRUM_DIA_M) <= A.dia_tol, d
    # gated on a wrong place -> nothing
    assert find_drum(x, y, near=(1.0, -1.0), gate=0.3) is None


def test_find_drum_close():
    """Drum almost at the grip point (front face ~0.2 m away)."""
    pts = drum_arc(0.46, -0.04)
    rng, a0, inc = scan_of(pts)
    x, y = rear_points(rng, a0, inc, 0.0)
    d = find_drum(x, y)
    assert d is not None and abs(d[0] - 0.46) < 0.02 and abs(d[1] + 0.04) < 0.02, d


def test_planner_sign():
    """Drum to the right -> wheel right (negative), and that turns the rear toward it."""
    p = plan_step(3.6, 0.67, A)
    assert p['state'] == 'move' and p['delta_deg'] < 0, p
    pose = reverse_kinematics((0.0, 0.0, 0.0), p['delta_deg'], p['step_m'])
    xb, yb = drum_in_axle_frame(pose, (-3.6, -0.67))
    assert abs(yb + A.grip_left) < abs(0.67 + A.grip_left), (xb, yb)


def test_planner_never_plans_past_grip():
    x_t = A.grip_back - A.axle_behind_lidar
    for rem in (0.05, 0.2, 1.0, 3.0):
        p = plan_step(x_t + rem, -A.grip_left, A)
        assert p['step_m'] <= rem + 1e-9, p


def test_grip_and_miss_states():
    x_t = A.grip_back - A.axle_behind_lidar
    assert plan_step(x_t + 0.01, -A.grip_left + 0.005, A)['state'] == 'grip'
    assert plan_step(x_t + 0.01, -A.grip_left + 0.05, A)['state'] == 'miss'
    assert plan_step(x_t + 0.08, -A.grip_left + 0.05, A)['state'] == 'miss'
    assert plan_step(x_t + 0.5, -A.grip_left + 0.05, A)['state'] == 'move'


def simulate(start_b, start_r, rng, slop=True):
    """Closed loop with real-world slop. Returns (final_state, true lateral error, steps)."""
    pose = (0.0, 0.0, 0.0)
    drum = (-start_b, -start_r)
    for i in range(A.max_steps):
        xb, yb = drum_in_axle_frame(pose, drum)
        mx, my = (xb + rng.normal(0, 0.003), yb + rng.normal(0, 0.003)) if slop else (xb, yb)
        p = plan_step(mx, my, A)
        if p['state'] != 'move':
            return p['state'], yb + A.grip_left, xb - (A.grip_back - A.axle_behind_lidar), i
        wheel = p['delta_deg']
        step = p['step_m']
        if slop:
            wheel += rng.uniform(-A.steer_tol, A.steer_tol)
            step *= rng.uniform(0.6, 1.5)
        # the real overrun guard stops at grip - overrun
        x_t = A.grip_back - A.axle_behind_lidar
        step = min(step, xb - (x_t - A.overrun))
        pose = reverse_kinematics(pose, wheel, max(step, 0.0))
        xb2, _ = drum_in_axle_frame(pose, drum)
        if xb2 <= x_t - A.overrun + 1e-6:
            return 'overrun', None, None, i
    return 'steps', None, None, A.max_steps


def test_ideal_converges():
    st, ey, ex, n = simulate(3.597, 0.67, np.random.default_rng(1), slop=False)
    assert st == 'grip' and abs(ey) < A.tol_y, (st, ey, n)


def test_monte_carlo():
    rng = np.random.default_rng(7)
    starts = [(3.597, 0.67), (3.0, -0.5), (2.5, 0.3), (4.0, 1.0), (2.0, -0.2)]
    tally = {}
    worst = 0.0
    for sb, sr in starts:
        for _ in range(100):
            st, ey, ex, n = simulate(sb, sr, rng)
            tally[st] = tally.get(st, 0) + 1
            if st == 'grip':
                worst = max(worst, abs(ey))
                assert abs(ey) <= PLAY, ey          # inside the open jaws
    total = sum(tally.values())
    print(f'  monte carlo {total} runs: {tally}, worst grip lateral {worst * 1000:.1f} mm')
    assert tally.get('grip', 0) / total >= 0.85, tally


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('PASS', name)
