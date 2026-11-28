#!/usr/bin/env python3
"""Reverse straight down the stall lane and stop on a CAMERA landmark (2026-11-20).

Landmark: the near end of the LEFT lane line (the bar's lower tape west of the entry opening).
At the drum pickup spot it was 1.68 m ahead of the lens. Reversing east, that end first hides
below the camera's view (a line 0.85 m to the left is only visible from ~1.26 m ahead), then
reappears and moves away. Stop when it reaches --stop-at (minus --coast).

  lane_reverse.py --dry-run
  lane_reverse.py --stop-at 1.68 [--coast 0.10] [--watch-drum]

Halts on: E-stop, stale status/IMU/camera, heading drift > 6 deg, drum leaving the jaws (rear lidar),
far-end tape seen beyond --far-max (overshoot), --max-s. Pads are not used (they read ~1/3 low)."""
import sys, json, time, math, argparse, threading
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
sys.path.insert(0, '/home/sargunjit/aegis_agv/ubuntu_ros2')
sys.path.insert(0, '/home/sargunjit/aegis_agv/tools')
from agv_roam import scan_xy, steer_cmd
from tape_line import ColourCam, floor_lines

ap = argparse.ArgumentParser()
ap.add_argument('--stop-at', type=float, default=1.68, help='left-line near end distance ahead of the lens, m')
ap.add_argument('--coast', type=float, default=0.10)
ap.add_argument('--min-valid', type=float, default=1.40, help='near-end readings below this are the view edge, not the line end')
ap.add_argument('--far-max', type=float, default=3.7, help='halt if the far-end tape is seen further than this, m')
ap.add_argument('--trim', type=float, default=3.6)
ap.add_argument('--gain', type=float, default=2.0)
ap.add_argument('--lin', type=float, default=-0.5)
ap.add_argument('--watch-drum', action='store_true')
ap.add_argument('--max-s', type=float, default=60.0)
ap.add_argument('--dry-run', action='store_true')
a = ap.parse_args()

rclpy.init(); n = rclpy.create_node('lane_reverse')
pub = n.create_publisher(Twist, 'cmd_vel', 10)
S = {}
n.create_subscription(String, 'agv/status', lambda m: S.update(st=json.loads(m.data), st_t=time.monotonic()), 10)
def imu(m):
    s = json.loads(m.data)
    if s.get('ok') and s.get('yaw_deg') is not None: S['yaw'] = float(s['yaw_deg']); S['yaw_t'] = time.monotonic()
n.create_subscription(String, 'agv/imu', imu, 10)
def rear_cb(m):
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, 0.05, 0.75)
    S['drum_pts'] = int(((x > 0) & (np.abs(y) < 0.5)).sum())
n.create_subscription(LaserScan, '/scan_rear', rear_cb, qos_profile_sensor_data)

CAM = {'left': None, 'far': None, 't': 0.0, 'n': 0}
cc = ColourCam(); cc.start(); stop_cam = False
def cam_loop():
    last = None
    while not stop_cam:
        t, bgr = cc.frame()
        if bgr is None or t == last: time.sleep(0.01); continue
        last = t
        try: L = floor_lines(bgr, max_range=4.5)
        except Exception: L = []
        left = [l for l in L if l['normal'][1] > 0.85 and 0.5 < l['dist'] < 1.3 and l['n'] > 60]
        far = [l for l in L if l['normal'][0] > 0.85 and l['dist'] > 0.5 and l['n'] > 60]
        CAM['left'] = max(left, key=lambda l: l['n']) if left else None
        CAM['far'] = max(far, key=lambda l: l['n']) if far else None
        CAM['t'] = t; CAM['n'] += 1
threading.Thread(target=cam_loop, daemon=True).start()

def cmd(lin, ang=0.0):
    m = Twist(); m.linear.x, m.angular.z = float(lin), float(ang); pub.publish(m)
def spin(dt):
    e = time.monotonic() + dt
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.01)
def desc():
    l, f = CAM['left'], CAM['far']
    s = f"left line near end {l['x_range'][0]:.2f} m (lat {l['dist']:.2f})" if l else 'left line: none'
    return s + (f" | far tape {f['dist']:.2f} m" if f else ' | far tape: none')

t0 = time.monotonic()
while not all(k in S for k in ('st', 'yaw', 'drum_pts')) or CAM['n'] < 4:
    spin(0.1)
    if time.monotonic() - t0 > 12: cc.stop(); sys.exit(f'missing inputs {sorted(S)} cam {CAM["n"]}')
st = S['st']; drum0 = S['drum_pts']
print(f"start: wheel {st['steer_angle_deg']:+.1f} | dir {st.get('direction')} | brake {st.get('brake')} | drum pts {drum0} | {desc()}")
if a.watch_drum and drum0 < 15: stop_cam = True; cc.stop(); sys.exit(f'only {drum0} rear points — drum not gripped?')
if a.dry_run: stop_cam = True; cc.stop(); sys.exit(0)

if st.get('direction') != 'reverse':
    print('relay prime: reverse 0.5 s + 2.5 s idle')
    e = time.monotonic() + 0.5
    while time.monotonic() < e: cmd(-0.5); spin(0.05)
    e = time.monotonic() + 2.5
    while time.monotonic() < e: cmd(0.0); spin(0.05)

yaw0 = S['yaw']; why, holding, lp, seen_valid = 'done', False, 0.0, 0
t0 = time.monotonic()
try:
    while True:
        spin(0.05); now = time.monotonic(); st = S['st']
        if st.get('estopped'): why = 'E-stopped'; break
        if now - S.get('st_t', 0) > 1 or now - S.get('yaw_t', 0) > 1: why = 'status/IMU stale'; break
        if now - CAM['t'] > 1.5: why = 'camera stale'; break
        if now - t0 > a.max_s: why = 'time limit'; break
        dy = -((S['yaw'] - yaw0 + 180) % 360 - 180)                     # + = left
        if abs(dy) > 6: why = f'heading drifted {dy:+.1f}'; break
        if a.watch_drum and S['drum_pts'] < 0.5 * drum0: why = f"drum leaving the jaws ({S['drum_pts']} vs {drum0} pts)"; break
        f, l = CAM['far'], CAM['left']
        if f and f['dist'] > a.far_max: why = f"far tape {f['dist']:.2f} m > {a.far_max} (overshoot backstop)"; break
        if l:
            ne = l['x_range'][0]
            if ne >= a.min_valid:
                seen_valid += 1
                if seen_valid >= 2 and ne >= a.stop_at - a.coast: why = f'left line end {ne:.2f} m reached'; break
            else:
                seen_valid = 0
        tgt = a.trim + max(-6.0, min(6.0, a.gain * dy))                  # reversing: yaw left -> steer left
        ang, holding = steer_cmd(tgt, st['steer_angle_deg'], st.get('steer_rate_dps') or 0.0, holding, 2.0, 4.0)
        cmd(a.lin, ang)
        if now - lp > 0.5:
            lp = now
            print(f"{now-t0:5.1f}s yaw {dy:+5.1f} wheel {st['steer_angle_deg']:+5.1f} V {st.get('throttle_v')} drum {S['drum_pts']} | {desc()}")
finally:
    for _ in range(40): cmd(0.0); spin(0.05)
    spin(2.5)
    print(f"STOP ({why}) | yaw(+left) {-((S['yaw'] - yaw0 + 180) % 360 - 180):+.1f} | wheel {S['st']['steer_angle_deg']:+.1f} | {desc()}")
    stop_cam = True; cc.stop()
