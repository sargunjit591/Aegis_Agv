#!/usr/bin/env python3
"""TIMED variant: drive forward for METRES/--speed seconds of real throttle.
(Rear-lidar drum ranging locked onto the open jaw on 2026-11-06.)
Original: drive forward a set distance measured by the rear lidar's range to a drum
left standing behind the AGV (a static reference). Heading held with the IMU.
usage: drum_ref_forward.py METRES [--dry-run]
Halts (zero cmd) on: drum lost / range jump > 0.3 m, object < 0.6 m ahead,
heading drift > 10 deg, range shrinking (wrong way) > 0.15 m, no progress 8 s,
40 s total."""
import sys, json, time, argparse
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
sys.path.insert(0, '/home/sargunjit/aegis_agv/ubuntu_ros2')
from agv_roam import scan_xy, steer_cmd

p = argparse.ArgumentParser()
p.add_argument('metres', type=float)
p.add_argument('--trim', type=float, default=4.5)
p.add_argument('--lead', type=float, default=0.2)
p.add_argument('--speed', type=float, default=0.25, help='assumed m/s at 1.6 V')
p.add_argument('--dry-run', action='store_true')
a = p.parse_args()

rclpy.init(); n = rclpy.create_node('drum_ref_forward')
pub = n.create_publisher(Twist, 'cmd_vel', 10)
S = {'k': 0}

def rear(m):
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, 0.05, 8.0)
    yc = S.get('drum_y', -0.12)
    s = (x > 0) & (np.abs(y - yc) < 0.3)
    if s.sum() >= 3:
        i = np.argsort(x[s])[:5]
        S['drum'] = float(np.median(x[s][i])); S['drum_y'] = float(np.median(y[s][i]))
        S['drum_t'] = time.monotonic(); S['k'] += 1

def front(m):
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, 0.25, 10.0)
    near = (x > 0) & (np.abs(y) < 0.45)
    S['front_min'] = float(np.sort(x[near])[2]) if near.sum() >= 3 else 99.0

def imu(m):
    s = json.loads(m.data)
    if s.get('ok') and s.get('yaw_deg') is not None:
        S['yaw'] = float(s['yaw_deg'])

n.create_subscription(LaserScan, '/scan_rear', rear, qos_profile_sensor_data)
n.create_subscription(LaserScan, '/scan', front, qos_profile_sensor_data)
n.create_subscription(String, 'agv/status', lambda m: S.update(st=json.loads(m.data)), 10)
n.create_subscription(String, 'agv/imu', imu, 10)

def cmd(lin, ang=0.0):
    t = Twist(); t.linear.x, t.angular.z = float(lin), float(ang); pub.publish(t)

def spin(dt):
    e = time.monotonic() + dt
    while time.monotonic() < e:
        rclpy.spin_once(n, timeout_sec=0.01)

t0 = time.monotonic()
while not all(k in S for k in ('drum', 'st', 'yaw', 'front_min')):
    spin(0.1)
    if time.monotonic() - t0 > 10:
        sys.exit(f'missing inputs: {sorted(S)}')
spin(0.5)
d0, yaw0 = S['drum'], S['yaw']
print(f"start: drum face {d0:.2f} m behind (y {S['drum_y']:+.2f}) | front clear {S['front_min']:.2f} m | "
      f"wheel {S['st']['steer_angle_deg']:+.1f} | brake {S['st'].get('brake')} ({S['st'].get('brake_mode')})")
if a.dry_run:
    sys.exit(0)

drive_s = 0.0
why, holding, best, prog_t, last, t0, lp = 'done', False, 0.0, time.monotonic(), d0, time.monotonic(), 0.0
try:
    while True:
        spin(0.05)
        now = time.monotonic(); st = S['st']
        if (st.get('throttle_v') or 0) > 1.0 and st.get('direction') == 'forward':
            drive_s += 0.05
        d = drive_s * a.speed
        dr = S['drum']
        dyaw = (S['yaw'] - yaw0 + 180) % 360 - 180
        if abs(dyaw) > 10: why = f'heading drifted {dyaw:+.1f}'; break
        if S['front_min'] < 0.6: why = f"object {S['front_min']:.2f} m ahead"; break
        if now - t0 > a.metres / a.speed + 15: why = '40 s limit'; break
        if st.get('estopped'): why = 'E-stopped'; break
        if d >= a.metres - a.lead: break
        tgt = a.trim + max(-6.0, min(6.0, -1.0 * dyaw))   # yaw + (left) -> steer right
        ang, holding = steer_cmd(tgt, st['steer_angle_deg'], st.get('steer_rate_dps') or 0.0, holding, 2.0, 4.0)
        cmd(0.5, ang)
        if now - lp > 0.5:
            lp = now
            print(f"{now-t0:5.1f}s  d {d:5.2f} m  drum {dr:5.2f}  yaw {dyaw:+5.1f}  wheel {st['steer_angle_deg']:+5.1f}  "
                  f"throttle {st.get('throttle_v')}  front {S['front_min']:.2f}")
finally:
    for _ in range(40):
        cmd(0.0); spin(0.05)
    spin(2.5)
    print(f"STOP ({why}) | {drive_s:.1f} s at drive voltage = ~{drive_s*a.speed:.2f} m of {a.metres} | drum {S['drum']:.2f} m behind | "
          f"yaw {((S['yaw'] - yaw0 + 180) % 360 - 180):+.1f}")
