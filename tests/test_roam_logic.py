#!/usr/bin/env python3
"""Pure-logic checks for ubuntu_ros2/agv_roam.py. Run: python3 tests/test_roam_logic.py"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ubuntu_ros2'))
import agv_roam
from agv_roam import (corridor_min, depth_front, escape_side, front_profile,
                      overdriven, profile_shift, scan_xy, side_min, side_space,
                      steer_cmd)

N = 720
INC = 2 * math.pi / N
AMIN = -math.pi


def scan_with(points, fill=6.0):
    """Raw scan (lidar mounted 180 deg rotated) with obstacles given as
    (body bearing deg, + = left, range m, width deg)."""
    r = np.full(N, fill, dtype=np.float32)
    for bearing, rng, width in points:
        for i in range(N):
            raw = math.degrees(AMIN + i * INC)
            body = (raw + 180.0 + 180.0) % 360.0 - 180.0     # raw -180 = forward
            if abs((body - bearing + 180.0) % 360.0 - 180.0) <= width / 2:
                r[i] = rng
    return scan_xy(r, AMIN, INC, -180.0, 0.12, 12.0)


# forward obstacle lands at +x, and only in the front corridor
x, y = scan_with([(0, 1.0, 20)])
assert abs(corridor_min(x, y, 0.55) - 1.0) < 0.05

# rear obstacle (the AGV's own body) lands at -x and never blocks the front
x, y = scan_with([(180, 0.2, 60)])
assert x.min() < -0.15 and corridor_min(x, y, 0.55) > 5.0

# an obstacle at body-left is +y: left quadrant is tight, right is open
x, y = scan_with([(65, 0.7, 20)])
assert abs(side_min(x, y, +1.0) - 0.7) < 0.05
assert side_min(x, y, -1.0) > 5.0
assert side_space(x, y, -1.0) > side_space(x, y, +1.0)
# ... and it is outside the straight-ahead corridor (y >= 0.57 m)
assert corridor_min(x, y, 0.55) > 5.0

# a wall 0.7 m to the side, parallel to travel, does not block the corridor
r = np.full(N, 6.0, dtype=np.float32)
for i in range(N):
    body = math.radians((math.degrees(AMIN + i * INC) + 360.0) % 360.0 - 180.0)
    if math.sin(body) > 0.12:
        r[i] = min(6.0, 0.7 / math.sin(body))
x, y = scan_xy(r, AMIN, INC, -180.0, 0.12, 12.0)
assert corridor_min(x, y, 0.55) > 5.0

# a single noisy return does not trigger
r = np.full(N, 6.0, dtype=np.float32)
r[0] = 0.3
x, y = scan_xy(r, AMIN, INC, -180.0, 0.12, 12.0)
assert corridor_min(x, y, 0.55) > 5.0

# NaN / inf / too-close returns are dropped
r = np.full(N, np.inf, dtype=np.float32)
r[:10] = np.nan
r[10:20] = 0.05
x, y = scan_xy(r, AMIN, INC, -180.0, 0.12, 12.0)
assert x.size == 0 and corridor_min(x, y, 0.55) is None

# depth: open room, then a box dead ahead, then a box off to the side
d = np.full((720, 1280), 5000, dtype=np.uint16)
assert abs(depth_front(d, 0.55)[0] - 5.0) < 0.01
d2 = d.copy(); d2[200:400, 560:720] = 900
assert abs(depth_front(d2, 0.55)[0] - 0.9) < 0.01
d3 = d.copy(); d3[200:400, 1150:1280] = 900       # 0.9 m away, ~0.5..0.63 m right
assert depth_front(d3, 0.45)[0] > 4.0
# floor rows (bottom of the image) are not looked at; chair height is
d4 = d.copy(); d4[650:, :] = 600
assert abs(depth_front(d4, 0.55)[0] - 5.0) < 0.01
d5 = d.copy(); d5[500:600, 560:720] = 1000
assert abs(depth_front(d5, 0.55)[0] - 1.0) < 0.01
# a small false-match blob (ribbed pillar, ~2000 px) is rejected
d6 = d.copy(); d6[400:445, 600:645] = 700
assert abs(depth_front(d6, 0.55)[0] - 5.0) < 0.01
# all-invalid frame -> no reading
assert depth_front(np.zeros((720, 1280), np.uint16), 0.55) == (None, 0.0)

# steering: drives toward target, stops early by look-ahead, then holds
assert steer_cmd(35, 0, 0, False, 5, 10) == (1.0, False)
assert steer_cmd(-35, 0, 0, False, 5, 10) == (-1.0, False)
assert steer_cmd(35, 24, 100, False, 5, 10) == (0.0, True)      # 24 + 12 = 36
assert steer_cmd(35, 43, 0, True, 5, 10) == (0.0, True)         # coasted, inside rearm
assert steer_cmd(35, 50, 0, True, 5, 10) == (-1.0, False)       # too far, correct
assert steer_cmd(0, 35, 0, False, 5, 10) == (-1.0, False)

# simulated wheel: 100 deg/s, 20 Hz status, 0.1 s coast -> settles, no hunting
deg, rate, hold, coast, flips, last = 0.0, 0.0, False, 0, 0, 0.0
for _ in range(100):
    cmd, hold = steer_cmd(35, deg, rate, hold, 5, 10)
    if cmd:
        coast = 2
    eff = cmd if cmd else (last if coast > 0 else 0.0)
    coast -= 0 if cmd else 1
    if cmd and last and cmd != last:
        flips += 1
    last = cmd or last
    rate = eff * 100.0
    deg += rate * 0.05
assert abs(deg - 35) <= 10 and flips <= 1, (deg, flips)

# escape side: freer side first, then alternate
assert escape_side(+1.0, 0.0, 0) == +1.0
assert escape_side(+1.0, +1.0, 1) == -1.0
assert escape_side(+1.0, -1.0, 2) == +1.0
assert escape_side(-1.0, +1.0, 0) == -1.0        # progress since: freer side again

# motion from the front half of the scan: a wall 3 m ahead, then 0.2 m further away
def wall_xy(d):
    r = np.full(N, np.inf, dtype=np.float32)
    for i in range(N):
        body = math.radians((math.degrees(AMIN + i * INC) + 360.0) % 360.0 - 180.0)
        if abs(body) < math.radians(80):
            r[i] = d / math.cos(body)
        elif abs(body) > math.radians(120):
            r[i] = 0.5                                   # the AGV's own structure
    return scan_xy(r, AMIN, INC, -180.0, 0.12, 12.0)

p0, p1 = front_profile(*wall_xy(3.0)), front_profile(*wall_xy(3.2))
assert p0.size == 90 and np.isfinite(p0).sum() > 40
assert profile_shift(p0, p0) == 0.0
assert profile_shift(p0, p1) > 0.15                      # moved
assert profile_shift(p0, front_profile(*wall_xy(3.01))) < 0.04   # noise-sized
# the rear structure is not in the profile; nothing in view = cannot tell
assert np.nanmin(p0) > 2.9
assert profile_shift(p0, np.full(90, np.nan, dtype=np.float32)) is None

# bridge in proportional mode: --speed 0.5 becomes 2.5 V, above the fixed 1.50/1.28 V
assert overdriven(2.50, 1.50, 1.28)
assert not overdriven(1.50, 1.50, 1.28) and not overdriven(1.28, 1.50, 1.28)
assert not overdriven(0.80, 1.50, 1.28) and not overdriven(None, 1.50, 1.28)


# ---------------- state machine against a fake clock and a 1-D world ----------------
class Clock:
    t = 100.0
    def monotonic(self): return Clock.t
    def sleep(self, s): pass


def run_sim(wall, start=0.0, rear_free=True, fwd_works=True, seconds=110.0,
            steer_works=True, relay_works=True, wheel0=0.0, rev_dwell=0.0,
            hall=False, **over):
    """AGV on a line facing a wall `wall` m ahead; a wall cannot be steered
    round, so steering does not change the path. Returns (node, log of
    (t, state, lin, ang, distance to wall))."""
    import argparse
    import rclpy
    agv_roam.time = Clock()
    a = argparse.Namespace(
        max_run=120.0, stop_distance=1.2, escape_stop=0.7, avoid_distance=2.5,
        side_clear=0.8, half_width=0.55, steer_lock_deg=35.0, steer_tol_deg=5.0,
        steer_rearm_deg=10.0, speed=0.5, clear_s=1.0, resume_s=2.0,
        resume_margin=0.4, blocked_timeout=15.0, stall_s=2.5, reverse_s=3.0,
        reverse_after=3.0, reverse_check_s=1.5, max_escapes=4,
        forward_bearing=-180.0, ignore_closer_than=0.12, noise_reject=2,
        camera='off', depth_topic='x', cam_stale_s=1.5, yes=True, dry_run=False,
        halls='off', m_per_count=0.006421, hall_log=None)
    for k, v in over.items():
        setattr(a, k, v)
    if not rclpy.ok():
        rclpy.init()
    n = agv_roam.Roam(a)
    cmds, log = [], []
    n.drive = lambda lin, ang=0.0: cmds.append((lin, ang))
    pos, wheel = start, wheel0
    if hall:                                     # fake HallCounter: wheel travel = pos
        class FakeHall:
            def snapshot(self):
                return (int(round((pos - start) / a.m_per_count)), 0, 0, 0, 0.0, 1)
            def cancel(self): pass
        n.hall = FakeHall()
        n.hall_act = hall != 'log'
    sim_dir, dir_since = 'forward', Clock.t      # bridge relay state and when it switched
    for _ in range(int(seconds * 20)):
        Clock.t += 0.05
        n.xy = wall_xy(wall - pos)
        n.scan_t = n.status_t = Clock.t
        n.steer_deg, n.steer_rate = wheel, 0.0
        n.direction = sim_dir
        cmds.clear()
        n.tick()
        lin, ang = cmds[-1] if cmds else (0.0, 0.0)
        want = 'reverse' if lin < 0 else 'forward' if lin > 0 else sim_dir
        if want != sim_dir:
            sim_dir, dir_since = want, Clock.t
        if lin > 0 and fwd_works:
            pos += 0.4 * 0.05
        elif lin < 0 and not relay_works:
            pos += 0.4 * 0.05
        elif lin < 0 and rear_free and Clock.t - dir_since >= rev_dwell:
            # rev_dwell: the controller ignores reverse until the relay has
            # been in reverse this long (measured behaviour)
            pos -= 0.4 * 0.05
        wheel += ang * 100.0 * 0.05 if steer_works else 0.0
        assert abs(wheel) < 60.0, wheel
        assert wall - pos > 0.6, ('hit the wall', wall - pos)
        log.append((Clock.t, n.state, lin, ang, wall - pos))
        if n.state == 'DONE':
            break
    n.destroy_node()
    return n, log


def longest(log, sign):
    best = run = 0
    for _, _, lin, _, _ in log:
        run = run + 1 if lin * sign > 0 else 0
        best = max(best, run)
    return best * 0.05


# wall 4 m ahead: drives up, stops, straightens, backs up, tries one side then the
# other, gives up after 4 attempts that made no progress
n, log = run_sim(4.0)
states = [s for _, s, _, _, _ in log]
assert 'ALIGN' in states and 'REVERSE' in states and 'TURN' in states
assert n.n_reverses == 4 and 'reverse attempts' in n.result, (n.n_reverses, n.result)
assert 2.9 <= longest(log, -1) <= 3.0 + 0.06, longest(log, -1)
assert n.n_stalls == 0
# reverse only ever with the wheel command at zero, and with the wheel straight
assert all(ang == 0.0 for _, _, lin, ang, _ in log if lin < 0)
# never closer than the normal stop distance (minus one tick) when it can back up
assert min(d for *_, d in log) > 1.2 - 0.05
# the two sides were both tried
turns = {ang for _, s, _, ang, _ in log if s == 'TURN' and ang}
assert turns == {1.0, -1.0}, turns

# controller ignores reverse for 2 s after the relay switches: the prime pulse
# covers it, every timed reverse still moves the AGV back about 1.2 m
n, log = run_sim(4.0, rev_dwell=2.0)
assert n.n_reverses == 4 and 'reverse attempts' in n.result, (n.n_reverses, n.result)
assert max(d for _, s, _, _, d in log if s == 'TURN') > 1.2 + 1.0

# starts already blocked 1 m from the wall: reverses from a standing start
n, log = run_sim(4.0, start=3.0)
first = next(lin for _, _, lin, _, _ in log if lin)
assert first < 0 and n.n_reverses >= 1, (first, n.n_reverses)

# something behind (AGV does not move back): the reverse is cut at the check time,
# then it goes forward past the normal stop distance, never nearer than the
# shorter one (against a flat wall the turn-side check, 0.8 m, stops it first)
n, log = run_sim(4.0, rear_free=False)
assert 1.7 <= longest(log, -1) <= 1.5 + 0.3 + 0.11, longest(log, -1)
assert 0.7 - 0.02 < min(d for *_, d in log) <= 0.8, min(d for *_, d in log)
assert 'reverse attempts' in n.result, n.result

# forward drive does not move it (stalled at lock): throttle is cut within
# stall_s + 0.5 s, it backs up and tries again, then gives up
n, log = run_sim(5.0, start=1.5, fwd_works=False)
assert n.n_stalls >= 1 and n.n_reverses >= 1, (n.n_stalls, n.n_reverses)
assert longest(log, +1) <= 2.5 + 0.5 + 0.11, longest(log, +1)
assert 'reverse attempts' in n.result, n.result

# wheel off-centre at start: straightens before the first forward command
n, log = run_sim(8.0, wheel0=-30.0, seconds=6.0)
assert log[1][1] == 'ALIGN', log[1]
first_fwd = next(i for i, (_, _, lin, _, _) in enumerate(log) if lin > 0)
assert all(s in ('WAIT', 'ALIGN') or lin == 0 for _, s, lin, _, _ in log[:first_fwd])

# dead steering (no 24 V): halts 1.5 s after the first steering command, before the wall
n, log = run_sim(4.0, steer_works=False)
assert 'steering not responding' in n.result, n.result
assert n.n_stops == 0 and n.n_reverses == 0

# direction relay stuck (a reverse command drives FORWARD): halts within ~0.1 m
n, log = run_sim(4.0, relay_works=False)
assert 'relay' in n.result and n.n_reverses == 1, n.result
assert min(d for *_, d in log) > 1.2 - 0.15

# bridge in proportional mode: halts on the first status showing the over-voltage
def _overdrive(n):
    n.target_v, n.v_fwd, n.v_rev = 2.5, 1.5, 1.28
_tick = agv_roam.Roam.tick
agv_roam.Roam.tick = lambda self: (_overdrive(self) if self.state == 'CRUISE' else None,
                                   _tick(self))[1]
n, log = run_sim(4.0)
agv_roam.Roam.tick = _tick
assert 'proportional' in n.result, n.result
assert sum(1 for _, _, lin, _, _ in log if lin > 0) == 0, 'drove while over-voltage'

# --reverse-s 0 restores forward-only
n, log = run_sim(4.0, reverse_s=0.0)
assert all(lin >= 0 for _, _, lin, _, _ in log) and n.n_reverses == 0
assert 'not allowed to reverse' in n.result, n.result

# ---- halls ----
# with halls on, the wall scenario behaves exactly as before
n, log = run_sim(4.0, hall=True)
assert n.n_reverses == 4 and 'reverse attempts' in n.result and n.n_stalls == 0, n.result
assert abs(n.hall_d - (4.0 - log[-1][4])) < 0.01, (n.hall_d, log[-1][4])
assert n.dist_fwd > 2.0 and n.dist_rev > 4.0, (n.dist_fwd, n.dist_rev)

# open room (nothing within the 10 m the scan can judge motion from) and the
# drive does not move it: the scan cannot tell, the halls can
n, log = run_sim(30.0, fwd_works=False, seconds=20.0)
assert n.n_stalls == 0, 'scan alone should not see this stall'
n, log = run_sim(30.0, fwd_works=False, hall=True)
assert n.n_stalls >= 1 and longest(log, +1) <= 2.5 + 0.5 + 0.11, (n.n_stalls, longest(log, +1))

# open room, blocked by a forward stall, relay stuck: the scan sees nothing
# shrink, the halls halt it within HALL_WRONG_M (+ one tick)
n, log = run_sim(30.0, start=0.0, fwd_works=False, relay_works=False, hall=True)
assert 'halls' in n.result and 'relay' in n.result, n.result
assert 30.0 - min(d for *_, d in log) < agv_roam.HALL_WRONG_M + 0.03

# something behind: wheel does not turn in reverse -> cut at the check time
n, log = run_sim(4.0, rear_free=False, hall=True)
assert 1.7 <= longest(log, -1) <= 1.5 + 0.3 + 0.11, longest(log, -1)

# --halls log: counted and reported, but never decides anything
n, log = run_sim(30.0, fwd_works=False, hall='log', seconds=20.0)
assert n.n_stalls == 0 and n.result is None, (n.n_stalls, n.result)
n, log = run_sim(4.0, hall='log')
assert n.n_reverses == 4 and abs(n.hall_d - (4.0 - log[-1][4])) < 0.01

import rclpy
rclpy.shutdown()

print('roam logic: all checks passed')
