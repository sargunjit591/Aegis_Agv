#!/usr/bin/env python3
"""Mock tests for agv_map_nav.py planner + tracking, on the real saved room map.
Run: python3 tests/test_map_nav.py"""
import math
import os
import re
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'ubuntu_ros2'))
from agv_map_nav import Costmap, body_circles, lap_goals, plan_route, plan_escape, hybrid_astar, reverse_arc  # noqa: E402
from agv_map_lap import Tracker, cumlen, WHEELBASE_M  # noqa: E402

MAP = os.path.join(HERE, '..', 'maps', 'room_20261017_1742')
AXLE_X = -0.9
COL = (5.30, 1.64)
HOME = (0.05, -0.66)
NEED = 0.15
LOCK = 35.0


def load_map():
    meta = open(MAP + '.yaml').read()
    res = float(re.search(r'resolution:\s*([\d.]+)', meta).group(1))
    ox, oy = map(float, re.search(r'origin:\s*\[([-\d.]+),\s*([-\d.]+)', meta).groups())
    f = open(MAP + '.pgm', 'rb').read()
    m = re.match(rb'P5\s+(?:#.*\n)?\s*(\d+)\s+(\d+)\s+(\d+)\s', f)
    w, h, _ = map(int, m.groups())
    img = np.frombuffer(f[m.end():], np.uint8)[:w * h].reshape(h, w)[::-1]
    data = np.where(img == 0, 100, np.where(img == 254, 0, -1))     # trinary pgm -> grid
    return data.ravel(), w, h, res, (ox, oy)


def rear_of(bx, by, th):
    return bx + AXLE_X * math.cos(th), by + AXLE_X * math.sin(th), th


def check_path(cm, path, circles, skip_m=0.7):
    s = cumlen(path[:, :2])
    clr = cm.body_clearance(path[:, 0], path[:, 1], path[:, 2], circles)
    assert clr[s > skip_m].min() >= NEED - 1e-6, f'clearance {clr[s > skip_m].min():.2f}'
    # curvature from consecutive headings
    dth = np.abs(np.angle(np.exp(1j * np.diff(path[:, 2]))))
    dl = np.hypot(*np.diff(path[:, :2], axis=0).T)
    k = dth[dl > 1e-6] / dl[dl > 1e-6]
    assert k.max() <= math.tan(math.radians(LOCK)) / WHEELBASE_M + 1e-3, 'too tight'
    return clr[s > skip_m].min(), s[-1]


def winding(path, c):
    a = np.unwrap(np.arctan2(path[:, 1] - c[1], path[:, 0] - c[0]))
    return math.degrees(a[-1] - a[0])


def test_lap_plan(data, w, h, res, o):
    cm = Costmap.from_grid(data, w, h, res, o)
    circ = body_circles(AXLE_X)
    start = rear_of(0.17, -0.58, math.radians(-4.5))
    goals = lap_goals(COL, 1.8, HOME, AXLE_X)
    t0 = time.monotonic()
    path, ends, skipped = plan_route(cm, start, goals, circ, NEED, lock_deg=LOCK - 3)
    dt = time.monotonic() - t0
    assert path is not None and not skipped, 'lap plan failed'
    clr, L = check_path(cm, path, circ)
    wind = winding(path, COL)
    end = path[-1]
    bx, by = end[0] - AXLE_X * math.cos(end[2]), end[1] - AXLE_X * math.sin(end[2])
    home_err = math.hypot(bx - HOME[0], by - HOME[1])
    print(f'lap plan: {L:.1f} m in {dt:.1f} s, min clearance {clr:.2f} m, wound {wind:+.0f} deg '
          f'round B, front lidar ends {home_err:.2f} m from home')
    assert wind > 270.0, 'did not go round B anticlockwise'
    assert home_err <= 0.25
    return cm, circ, path


def node_like_plan(cm, start, goals, circ, retries=2, tl=8.0, attempts=12):
    """Re-try like MapNav does (defaults): an optional goal is skipped after `retries`
    failures. Time reported excludes the node's 3 s pause between attempts."""
    fails, t0 = {}, time.monotonic()
    for _ in range(attempts):
        path, ends, skipped = plan_route(cm, start, goals, circ, NEED, fails, retries,
                                         lock_deg=LOCK - 3, time_limit=tl)
        goals = [gl for gl in goals if gl.name not in skipped]
        if path is not None:
            return path, ends, goals, time.monotonic() - t0
    return None, [], goals, time.monotonic() - t0


def test_replan_round_obstacle(data, w, h, res, o, path):
    # drop a 0.6 m box on the planned path, re-plan from 2 m before it
    s = cumlen(path[:, :2])
    circ = body_circles(AXLE_X)
    for at in (5.0, 7.0, 13.0):
        i_obs, i_now = int(np.searchsorted(s, at)), int(np.searchsorted(s, at - 3.0))
        ox, oy = path[i_obs, :2]
        g = np.mgrid[-0.3:0.31:0.05, -0.3:0.31:0.05].reshape(2, -1).T + [ox, oy]
        cm = Costmap.from_grid(data, w, h, res, o, g)
        goals = lap_goals(COL, 1.8, HOME, AXLE_X)
        p2, ends, left, dt = node_like_plan(cm, tuple(path[i_now]), goals, circ)
        assert p2 is not None, f'no re-plan round the obstacle at {at} m'
        clr, L = check_path(cm, p2, circ)
        print(f're-plan round obstacle {at:.0f} m along ({ox:+.2f},{oy:+.2f}): {L:.1f} m in '
              f'{dt:.1f} s, min clearance {clr:.2f} m, via {[gl.name for gl, _ in ends]}')
        assert ends[-1][0].name == 'home'


def test_blocked_goal_skipped(data, w, h, res, o):
    # wall off the column's east waypoint completely: it must be skipped, home still reached
    goals = lap_goals(COL, 1.8, HOME, AXLE_X)
    e = goals[1]
    g = np.mgrid[-0.5:0.51:0.05, -0.5:0.51:0.05].reshape(2, -1).T + [e.x, e.y]
    cm = Costmap.from_grid(data, w, h, res, o, g)
    circ = body_circles(AXLE_X)
    start = rear_of(0.17, -0.58, math.radians(-4.5))
    path, ends, left, dt = node_like_plan(cm, start, goals, circ)
    assert path is not None and ends[-1][0].name == 'home', 'never got home'
    assert 'col E' not in [gl.name for gl in left]
    print(f'blocked waypoint "col E": skipped, home in {dt:.1f} s via {[gl.name for gl, _ in ends]}')


def test_follow_sim(path):
    """Bicycle sim: wheel 100 deg/s, +10 deg zero error, pure pursuit on the plan."""
    trk = Tracker(path[:, :2], 1.2, LOCK)
    x, y, th = path[0]
    wheel, dt, v, max_xte = 0.0, 0.05, 0.27, 0.0
    for _ in range(int(400 / dt)):
        tgt, done = trk.update((x, y), th)
        if done:
            break
        max_xte = max(max_xte, trk.xte)
        wheel += max(-5.0, min(5.0, tgt - wheel))        # 100 deg/s
        true = math.radians(wheel - 10.0)                 # reads 10 deg more than it is
        x += v * dt * math.cos(th)
        y += v * dt * math.sin(th)
        th += v * dt * math.tan(true) / WHEELBASE_M
    assert done, 'sim did not finish'
    print(f'follow sim: max off path {max_xte:.2f} m (re-plan threshold 0.60)')
    assert max_xte < 0.6


def test_escape_from_wall(data, w, h, res, o):
    """Run 5 end spot: facing the south wall 0.7 m away — no forward route, a reverse
    move must give one."""
    cm = Costmap.from_grid(data, w, h, res, o)
    circ = body_circles(AXLE_X)
    st = rear_of(0.63, -2.05, math.radians(-83))
    goals = lap_goals(COL, 1.8, (0.63, -2.05), AXLE_X)
    assert hybrid_astar(cm, st, goals, circ, NEED, lock_deg=LOCK - 3)[0] is None
    e = plan_escape(cm, st, goals, circ, NEED, LOCK - 3)
    assert e is not None and e[3] is not None, 'no escape'
    arc = reverse_arc(st, e[0], e[1])
    assert cm.body_clearance(arc[:, 0], arc[:, 1], arc[:, 2], circ).min() > 0
    moved = math.hypot(arc[-1, 0] - st[0], arc[-1, 1] - st[1])
    back = (arc[-1, 0] - st[0]) * math.cos(st[2]) + (arc[-1, 1] - st[1]) * math.sin(st[2])
    assert back < 0, 'escape did not go backwards'
    print(f'escape from the wall: reverse {e[1]:.1f} m wheel {e[0]:+.0f} deg (moved {moved:.2f} m), '
          f'then forward route {cumlen(e[3][:, :2])[-1]:.1f} m')


if __name__ == '__main__':
    d = load_map()
    cm, circ, path = test_lap_plan(*d)
    test_replan_round_obstacle(*d, path)
    test_blocked_goal_skipped(*d)
    test_follow_sim(path)
    test_escape_from_wall(*d)
    print('ALL PASS')
