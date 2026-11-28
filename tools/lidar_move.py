#!/usr/bin/env python3
"""Drive straight forward/reverse a set distance, measured by matching the
whole FRONT lidar scan (walls, pillars) against a reference scan (2D ICP).
Written 2026-11-06 because the hall sensors stopped counting (a 0.46 m pulse,
confirmed on a static drum, read 1 count). Single-object range is NOT used:
people walking past fooled it.

Speed/voltage come from the bridge (fixed-speed mode): reverse uses
drive_volts_reverse, refused here if above 1.28 V.

usage: lidar_move.py reverse|forward METRES [--watch-drum] [--dry-run]

Halts (zero cmd) on: scan match lost (few inliers / high error), position
jump > 0.25 m between scans, heading drift > 10 deg, no progress for 6 s,
60 s total, stale scan, object < 0.6 m ahead (forward), drum leaving the
gripper (--watch-drum: rear-lidar drum face moves > 0.10 m)."""
import sys, json, time, math, argparse
import numpy as np, rclpy
from scipy.spatial import cKDTree
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
sys.path.insert(0, '/home/sargunjit/aegis_agv/ubuntu_ros2')
from agv_roam import scan_xy, steer_cmd

p = argparse.ArgumentParser()
p.add_argument('direction', choices=['reverse', 'forward'])
p.add_argument('metres', type=float)
p.add_argument('--trim', type=float, default=4.5, help='AS5600 reading for straight, deg')
p.add_argument('--gain', type=float, default=1.0, help='wheel deg per deg of heading error')
p.add_argument('--wheel-span', type=float, default=6.0, help='max wheel offset from trim, deg')
p.add_argument('--lead', type=float, default=0.2, help='stop this far early for coast, m')
p.add_argument('--keyframe', type=float, default=1.0, help='new reference scan every N m')
p.add_argument('--max-rev-v', type=float, default=1.28, help='refuse if the bridge reverse voltage is above this')
p.add_argument('--watch-drum', action='store_true')
p.add_argument('--dry-run', action='store_true')
a = p.parse_args()
sign = -1.0 if a.direction == 'reverse' else 1.0


def icp(src, tree, ref, pose, iters=15, gate=0.3):
    """2D point-to-point ICP. src: Nx2 body-frame points; ref/tree: world
    frame. pose = (x, y, th) initial guess. Returns pose, inlier fraction, rms."""
    x, y, th = pose
    frac, rms = 0.0, 9.9
    for _ in range(iters):
        c, s = math.cos(th), math.sin(th)
        w = src @ np.array([[c, s], [-s, c]]) + (x, y)
        d, j = tree.query(w, distance_upper_bound=gate)
        ok = np.isfinite(d)
        frac = ok.mean()
        if ok.sum() < 30:
            return (x, y, th), frac, rms
        A, B = w[ok], ref[j[ok]]
        ma, mb = A.mean(0), B.mean(0)
        H = (A - ma).T @ (B - mb)
        dth = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        cd, sd = math.cos(dth), math.sin(dth)
        R = np.array([[cd, -sd], [sd, cd]])
        t = mb - R @ ma
        x, y = R @ np.array([x, y]) + t
        th += dth
        rms = float(np.sqrt(np.mean(d[ok] ** 2)))
        if abs(dth) < 1e-4 and np.hypot(*t) < 1e-4:
            break
    return (x, y, th), frac, rms


rclpy.init()
n = Node('lidar_move')
pub = n.create_publisher(Twist, 'cmd_vel', 10)
S = {'scans': 0}

def front(m):
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, 0.3, 10.0)
    # drop returns off the AGV itself (37% of the scan): they move with us and
    # pinned the match at 0 m on 2026-11-06 while the AGV really rolled
    world = ~((x > -1.7) & (x < 0.3) & (np.abs(y) < 0.8))
    S['pts'] = np.column_stack([x[world], y[world]]); S['scan_t'] = time.monotonic(); S['scans'] += 1
    near = (x > 0) & (np.abs(y) < 0.45)
    S['front_min'] = float(np.sort(x[near])[2]) if near.sum() >= 3 else 99.0

def rear(m):
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, 0.05, 3.0)
    s = (x > 0) & (np.abs(y + 0.12) < 0.2)   # drum sits ~0.12 m right of the rear lidar
    S['drum'] = float(np.sort(x[s])[2]) if s.sum() >= 3 else None

n.create_subscription(LaserScan, '/scan', front, qos_profile_sensor_data)
n.create_subscription(LaserScan, '/scan_rear', rear, qos_profile_sensor_data)
n.create_subscription(String, 'agv/status', lambda m: S.update(st=json.loads(m.data)), 10)

def cmd(lin, ang=0.0):
    t = Twist(); t.linear.x, t.angular.z = float(lin), float(ang); pub.publish(t)

def spin(dt=0.05):
    end = time.monotonic() + dt
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.01)

t0 = time.monotonic()
while 'pts' not in S or 'st' not in S or (a.watch_drum and S.get('drum') is None):
    spin(0.1)
    if time.monotonic() - t0 > 10:
        sys.exit(f'missing inputs: have {sorted(S)}')
spin(0.3)

st = S['st']
if st['drive_v_reverse'] > a.max_rev_v + 1e-6:
    sys.exit(f"bridge reverse is {st['drive_v_reverse']} V > {a.max_rev_v} — refusing")
ref = S['pts'].copy(); tree = cKDTree(ref)
pose, kf_pose = (0.0, 0.0, 0.0), (0.0, 0.0)
drum0 = S.get('drum')
# self-check: match the next scan against the reference while standing still
seen = S['scans']
while S['scans'] == seen: spin(0.02)
pose_chk, frac, rms = icp(S['pts'], tree, ref, pose)
print(f"start: {len(ref)} scan points | standing self-match {np.hypot(*pose_chk[:2])*1000:.0f} mm, "
      f"{math.degrees(pose_chk[2]):+.1f} deg, inliers {frac:.0%}, rms {rms*1000:.0f} mm | wheel "
      f"{st['steer_angle_deg']:+.1f} | rev {st['drive_v_reverse']} V | drum face {drum0}")
if frac < 0.6 or np.hypot(*pose_chk[:2]) > 0.05:
    sys.exit('scan match not trustworthy standing still — refusing')
if a.dry_run:
    print(f'dry run: would {a.direction} {a.metres} m'); sys.exit(0)

why, holding, best, last_prog_t, t0, seen = 'done', False, 0.0, time.monotonic(), time.monotonic(), S['scans']
last_print = 0.0
try:
    while True:
        spin(0.03)
        now = time.monotonic(); st = S['st']
        if S['scans'] != seen:
            seen = S['scans']
            new, frac, rms = icp(S['pts'], tree, ref, pose)
            if frac < 0.4 or rms > 0.12:
                why = f'scan match lost (inliers {frac:.0%}, rms {rms*1000:.0f} mm)'; break
            if np.hypot(new[0] - pose[0], new[1] - pose[1]) > 0.25:
                why = f'position jumped {np.hypot(new[0]-pose[0], new[1]-pose[1]):.2f} m in one scan'; break
            pose = new
            if np.hypot(pose[0] - kf_pose[0], pose[1] - kf_pose[1]) > a.keyframe:
                c, s = math.cos(pose[2]), math.sin(pose[2])
                ref = S['pts'] @ np.array([[c, s], [-s, c]]) + pose[:2]
                tree, kf_pose = cKDTree(ref), pose[:2]
        d = sign * pose[0]                      # along the start heading
        dyaw = math.degrees(pose[2])
        if d > best + 0.02: best, last_prog_t = d, now
        if d < -0.15: why = f'moving the WRONG way per scan match ({d:+.2f} m)'; break
        if abs(dyaw) > 10: why = f'heading drifted {dyaw:+.1f} deg'; break
        if now - last_prog_t > 6: why = f'no progress for 6 s at {d:.2f} m'; break
        if now - t0 > 60: why = '60 s limit'; break
        if now - S['scan_t'] > 1.0: why = 'front lidar stale'; break
        if sign > 0 and S['front_min'] < 0.6: why = f"object {S['front_min']:.2f} m ahead"; break
        if st.get('estopped'): why = 'bridge E-stopped'; break
        if a.watch_drum:
            dr = S.get('drum')
            if dr is None or abs(dr - drum0) > 0.10:
                why = f'drum left the gripper (face {dr} vs {drum0:.2f})'; break
        if d >= a.metres - a.lead: break
        # forward: yaw drifted + (left) -> steer right. Reversing flips it.
        tgt = a.trim + max(-a.wheel_span, min(a.wheel_span, -sign * a.gain * dyaw))
        ang, holding = steer_cmd(tgt, st['steer_angle_deg'], st.get('steer_rate_dps') or 0.0,
                                 holding, 2.0, 4.0)
        cmd(sign * 0.5, ang)
        if now - last_print > 0.5:
            last_print = now
            print(f'{now-t0:5.1f}s  d {d:5.2f} m  side {pose[1]:+.2f}  yaw {dyaw:+5.1f}  '
                  f'wheel {st["steer_angle_deg"]:+5.1f}  match {frac:.0%}/{rms*1000:.0f}mm  drum {S.get("drum")}')
finally:
    for _ in range(40):
        cmd(0.0); spin(0.05)
    t_end = time.monotonic()
    while time.monotonic() - t_end < 2.5:            # coast watch, keep matching
        spin(0.03)
        if S['scans'] != seen:
            seen = S['scans']
            new, frac, rms = icp(S['pts'], tree, ref, pose)
            if frac >= 0.4 and rms <= 0.12: pose = new
    print(f'STOP ({why}) | travelled {sign*pose[0]:.2f} m of {a.metres} (side {pose[1]:+.2f} m, '
          f'yaw {math.degrees(pose[2]):+.1f}) | drum face {S.get("drum")}')
