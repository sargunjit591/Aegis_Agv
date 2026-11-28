#!/usr/bin/env python3
"""Reverse in the stall bar and stop on the END TAPE seen by the REAR OAK-D Lite (2026-11-28).

Mirror of the lane_hop forward stop the user called perfect: drive until the crosswise yellow/black
tape behind reaches the bottom of the OAK view (--stop-row, upright image 720x1280), or disappears
off the bottom after being seen low (passed under the near edge).

OAK must run RGB-only (see memory agv-use-both-cameras). Image is rotated 90 deg -> ROTATE_90_CLOCKWISE
makes it upright (floor at bottom). Columns >= --xmax-col are ignored (drum/gripper at the right edge).

Reverse speed: kick at --kick-v then hold --hold-v via the live /agv/drive_volts_reverse topic.
Halts on: E-stop, stale status/IMU/OAK, heading drift > --max-yaw, drum leaving the jaws (--watch-drum),
tape never seen within --absent-ok-s, --max-s."""
import sys, json, time, argparse
import numpy as np, rclpy, cv2
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Float32
from sensor_msgs.msg import LaserScan, Image
sys.path.insert(0, '/home/sargunjit/aegis_agv/ubuntu_ros2')
from agv_roam import scan_xy, steer_cmd

ap = argparse.ArgumentParser()
ap.add_argument('--stop-row', type=int, default=1200, help='stop when the tape band bottom reaches this row')
ap.add_argument('--low-row', type=int, default=1050, help='tape lost after reaching this row = passed the edge -> stop')
ap.add_argument('--band-px', type=int, default=120, help='yellow px in a row to count as crosswise tape')
ap.add_argument('--xmax-col', type=int, default=650)
ap.add_argument('--kick-v', type=float, default=1.33)
ap.add_argument('--hold-v', type=float, default=1.30)
ap.add_argument('--trim', type=float, default=3.6)
ap.add_argument('--max-yaw', type=float, default=5.0)
ap.add_argument('--clip', type=float, default=6.0, help='max heading-hold wheel offset from trim, deg')
ap.add_argument('--rest-v', type=float, default=1.33, help='reverse volts restored at exit')
ap.add_argument('--hold-yaw', type=float, default=None, help='hold this absolute IMU yaw (raw, + = right)')
ap.add_argument('--max-s', type=float, default=60.0)
ap.add_argument('--absent-ok-s', type=float, default=40.0)
ap.add_argument('--watch-drum', action='store_true')
ap.add_argument('--max-m', type=float, default=3.5, help='pad backstop: halt after this distance (GPIO26, 0.193 m/pad)')
ap.add_argument('--dry-run', action='store_true')
a = ap.parse_args()

def band(bgr):
    b = cv2.rotate(bgr, cv2.ROTATE_90_CLOCKWISE)[:, :a.xmax_col]
    h, s, v = cv2.split(cv2.cvtColor(b, cv2.COLOR_BGR2HSV))
    m = ((h >= 15) & (h <= 40) & (s > 70) & (v > 70)).astype(np.uint8)
    k, lab, st, _ = cv2.connectedComponentsWithStats(m, 8)
    keep = np.zeros(k, bool); keep[1:] = st[1:, cv2.CC_STAT_AREA] >= 30
    rows = np.nonzero(keep[lab].sum(1) >= a.band_px)[0]
    return int(rows.max()) if rows.size else None

import lgpio
from hall_odometry import find_header_chip
PAD = 1.541 / 8
gh = lgpio.gpiochip_open(find_header_chip())
lgpio.gpio_claim_alert(gh, 26, lgpio.BOTH_EDGES); lgpio.gpio_set_debounce_micros(gh, 26, 1000)
PADS = {'n': 0, 't': 0.0}
def _pad(_c, _g, lv, _t):
    now = time.monotonic()
    if lv == 1 and now - PADS['t'] > 0.2: PADS['n'] += 1; PADS['t'] = now
_pcb = lgpio.callback(gh, 26, lgpio.BOTH_EDGES, _pad)
rclpy.init(); n = rclpy.create_node('oak_hop')
pub = n.create_publisher(Twist, 'cmd_vel', 10)
vpub = n.create_publisher(Float32, 'agv/drive_volts_reverse', 10)
S = {'oak_n': 0, 'row': None, 'row_t': 0.0, 'oak_t': 0.0, 'max_row': -1}
n.create_subscription(String, 'agv/status', lambda m: S.update(st=json.loads(m.data), st_t=time.monotonic()), 10)
def imu(m):
    s = json.loads(m.data)
    if s.get('ok') and s.get('yaw_deg') is not None: S['yaw'] = float(s['yaw_deg']); S['yaw_t'] = time.monotonic()
n.create_subscription(String, 'agv/imu', imu, 10)
def rear_cb(m):
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, 0.05, 0.75)
    S['drum_pts'] = int(((x > 0) & (np.abs(y) < 0.5)).sum())
n.create_subscription(LaserScan, '/scan_rear', rear_cb, qos_profile_sensor_data)
def oak_cb(m):
    if m.encoding not in ('bgr8', 'rgb8'): return
    img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    if m.encoding == 'rgb8': img = img[..., ::-1]
    r = band(img); now = time.monotonic()
    S['oak_t'] = now; S['oak_n'] += 1; S['row'] = r
    if r is not None: S['row_t'] = now; S['max_row'] = max(S['max_row'], r)
n.create_subscription(Image, '/oak/rgb/image_raw', oak_cb, qos_profile_sensor_data)

def cmd(lin_, ang=0.0):
    m = Twist(); m.linear.x, m.angular.z = float(lin_), float(ang); pub.publish(m)
def spin(dt):
    e = time.monotonic() + dt
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.01)
def setv(v): vpub.publish(Float32(data=float(v)))

t0 = time.monotonic()
while not all(k in S for k in ('st', 'yaw', 'drum_pts')) or S['oak_n'] < 5:
    spin(0.1)
    if time.monotonic() - t0 > 12: print(f"RESULT fail: missing inputs {sorted(S)} oak frames {S['oak_n']}"); sys.exit(2)
st = S['st']; drum0 = S['drum_pts']
print(f"start: tape row {S['row']} | stop-row {a.stop_row} | wheel {st['steer_angle_deg']:+.1f} | dir {st.get('direction')} | drum pts {drum0}", flush=True)
if a.watch_drum and drum0 < 15: print(f'RESULT fail: only {drum0} rear points — drum not gripped?'); sys.exit(2)
if S['row'] is not None and S['row'] >= a.stop_row: print('RESULT fail: already at the tape'); sys.exit(2)
if a.dry_run: print('RESULT dry-run'); sys.exit(0)

if st.get('direction') != 'reverse':
    print('relay prime: reverse 0.5 s + 2.5 s idle', flush=True)
    e = time.monotonic() + 0.5
    while time.monotonic() < e: cmd(-0.5); spin(0.05)
    e = time.monotonic() + 2.5
    while time.monotonic() < e: cmd(0.0); spin(0.05)

yaw0 = S['yaw'] if a.hold_yaw is None else a.hold_yaw; why, ok, holding, lp = '', False, False, 0.0
S['max_row'] = S['row'] if S['row'] is not None else -1
setv(a.kick_v); kicked = False; streak = 0; PADS['n'] = 0
t0 = time.monotonic()
try:
    while True:
        spin(0.05); now = time.monotonic(); st = S['st']; r = S['row']
        if st.get('estopped'): why = 'E-stopped'; break
        if now - S.get('st_t', 0) > 1 or now - S.get('yaw_t', 0) > 1: why = 'status/IMU stale'; break
        if now - S['oak_t'] > 1.5: why = 'OAK stale'; break
        if now - t0 > a.max_s: why = 'time limit'; break
        if PADS['n'] * PAD >= a.max_m: why = f"pad backstop {PADS['n']} pads = {PADS['n']*PAD:.2f} m"; break
        if not kicked and now - t0 > 1.0: setv(a.hold_v); kicked = True
        dy = -((S['yaw'] - yaw0 + 180) % 360 - 180)
        if abs(dy) > a.max_yaw: why = f'heading drifted {dy:+.1f}'; break
        if a.watch_drum and S['drum_pts'] < 0.5 * drum0: why = f"drum leaving the jaws ({S['drum_pts']} vs {drum0})"; break
        if r is not None and r >= a.stop_row:
            streak += 1
            if streak >= 2: why, ok = f'tape at row {r} (bottom of view)', True; break
        else: streak = 0
        if r is None and S['max_row'] >= a.low_row and now - S['row_t'] > 0.3: why, ok = f"tape passed the bottom edge (last row {S['max_row']})", True; break
        if S['max_row'] < 0 and now - t0 > a.absent_ok_s: why = f'tape never seen in {a.absent_ok_s:.0f} s'; break
        tgt = a.trim + max(-a.clip, min(a.clip, 2.0 * dy))
        ang, holding = steer_cmd(tgt, st['steer_angle_deg'], st.get('steer_rate_dps') or 0.0, holding, 2.0, 4.0)
        cmd(-0.5, ang)
        if now - lp > 0.5:
            lp = now
            print(f"{now-t0:5.1f}s tape row {r} (max {S['max_row']}) yaw {dy:+.1f} wheel {st['steer_angle_deg']:+.1f} V {st.get('throttle_v')} drum {S['drum_pts']} pads {PADS['n']}", flush=True)
finally:
    for _ in range(40): cmd(0.0); spin(0.05)
    setv(a.rest_v)
    spin(2.0)
    print(f"STOP ({why}) | pads {PADS['n']} = {PADS['n']*PAD:.2f} m | tape row now {S['row']} | yaw(+left) {-((S['yaw'] - yaw0 + 180) % 360 - 180):+.1f}")
    print('RESULT ' + ('ok' if ok else 'fail: ' + why))
