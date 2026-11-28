#!/usr/bin/env python3
"""Straight move in the stall lane, stopped on a CAMERA tape landmark (2026-11-20, rewrite).

Landmark = the nearest 5 cm distance band (ahead of the lens) holding >= --band-px blue-tape pixels
inside a floor zone x in [--xmin, --xmax], y in [--ymin, --ymax] (m, x ahead of the lens, y left).
Every mask pixel is used (no RANSAC), so a thin far tape still counts; scattered speckles never fill a band.

Stops when the landmark crosses --stop-at in the direction of travel, allowing --coast:
  forward: landmark gets nearer  -> stop at <= stop_at + coast
  reverse: landmark gets further -> stop at >= stop_at - coast

Stall presets (camera upside-down mount, cam_mount_2026-11-20.json):
  far-left end / top tape (crosswise)  --xmin 0.45 --xmax 4.2 --ymin -0.45 --ymax 0.45
  entry-opening corner (near end of the left lane line west of the opening; 1.66 m at the pickup)
                      --xmin 1.25 --xmax 3.2 --ymin 0.60 --ymax 0.85

Halts on: E-stop, stale status/IMU/camera, heading drift > --max-yaw, drum leaving the jaws
(--watch-drum), landmark lost > 1.5 s once seen, landmark never seen within --absent-ok-s,
landmark not changing for 4 s while driving, --max-s."""
import sys, json, time, argparse, threading
import numpy as np, rclpy, cv2
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
sys.path.insert(0, '/home/sargunjit/aegis_agv/ubuntu_ros2')
sys.path.insert(0, '/home/sargunjit/aegis_agv/tools')
from agv_roam import scan_xy, steer_cmd
from tape_line import ColourCam, blue_mask, ground

ap = argparse.ArgumentParser()
ap.add_argument('direction', choices=['forward', 'reverse'])
ap.add_argument('--stop-at', type=float, required=True)
ap.add_argument('--coast', type=float, default=0.05)
ap.add_argument('--xmin', type=float, default=1.25)
ap.add_argument('--xmax', type=float, default=3.2)
ap.add_argument('--ymin', type=float, default=0.60)
ap.add_argument('--ymax', type=float, default=0.85)
ap.add_argument('--band-px', type=int, default=20)
ap.add_argument('--bin', type=float, default=0.05, help='distance band width, m')
ap.add_argument('--min-span', type=float, default=0.0, help='crosswise-tape presets: band must span this much sideways, m (0.3)')
ap.add_argument('--must-move', action='store_true', help='fail (not succeed) if already at the target at start')
ap.add_argument('--blob-px', type=int, default=30, help='drop connected blue blobs smaller than this (speckle)')
ap.add_argument('--min-valid', type=float, default=0.0, help='ignore landmark readings below this (view edge), m')
ap.add_argument('--lost-s', type=float, default=1.5, help='halt if the landmark disappears this long after being seen')
ap.add_argument('--absent-ok-s', type=float, default=0.0, help='allow driving this long before the landmark first appears')
ap.add_argument('--lin', type=float, default=None, help='|linear.x|; default 0.15 forward (creep 1.55 V), 0.5 reverse (1.33 V)')
ap.add_argument('--trim', type=float, default=3.6)
ap.add_argument('--max-yaw', type=float, default=5.0)
ap.add_argument('--lost-near', type=float, default=0.15, help='forward: landmark lost within stop+coast+this = reached')
ap.add_argument('--clip', type=float, default=6.0, help='max heading-hold wheel offset from trim, deg')
ap.add_argument('--hold-yaw', type=float, default=None, help='hold this absolute IMU yaw (raw, + = right) instead of the start heading')
ap.add_argument('--max-s', type=float, default=40.0)
ap.add_argument('--watch-drum', action='store_true')
ap.add_argument('--dry-run', action='store_true')
a = ap.parse_args()
sign = 1.0 if a.direction == 'forward' else -1.0
lin = a.lin if a.lin is not None else (0.15 if sign > 0 else 0.5)

def landmark(bgr):
    m = blue_mask(bgr).astype(np.uint8)
    # tape = connected pixel chains; sensor speckle in shadow = isolated pixels -> keep blobs >= --blob-px
    k, lab, stats, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
    keep = np.zeros(k, bool); keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= a.blob_px
    vs, us = np.nonzero(keep[lab])
    if us.size == 0: return None, 0
    x, y = ground(us, vs)
    ok = np.isfinite(x) & (x > a.xmin) & (x < a.xmax) & (y > a.ymin) & (y < a.ymax)
    if ok.sum() < a.band_px: return None, int(ok.sum())
    xs, ys = x[ok], y[ok]
    edges = np.arange(a.xmin, a.xmax + a.bin, a.bin)
    h, _ = np.histogram(xs, bins=edges)
    for i in np.nonzero(h >= a.band_px)[0]:
        if a.min_span > 0:      # crosswise tape must spread sideways; a lane line running ahead does not
            yb = ys[(xs >= edges[i]) & (xs < edges[i + 1])]
            if np.percentile(yb, 95) - np.percentile(yb, 5) < a.min_span: continue
        return float(edges[i]), int(ok.sum())
    return None, int(ok.sum())

rclpy.init(); n = rclpy.create_node('lane_hop')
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

CAM = {'lm': None, 'lm_t': 0.0, 'npx': 0, 't': 0.0, 'n': 0}
cc = ColourCam(); cc.start()
RUN = {'cam': True}
def cam_loop():
    last = None
    while RUN['cam']:
        t, bgr = cc.frame()
        if bgr is None or t == last: time.sleep(0.01); continue
        last = t
        lm, npx = landmark(bgr)
        if lm is not None and lm >= a.min_valid: CAM['lm'], CAM['lm_t'] = lm, t
        CAM['npx'], CAM['t'] = npx, t; CAM['n'] += 1
threading.Thread(target=cam_loop, daemon=True).start()

def finish(code=0, msg=None):
    RUN['cam'] = False; cc.stop()
    if msg: print(msg)
    sys.exit(code)
def cmd(lin_, ang=0.0):
    m = Twist(); m.linear.x, m.angular.z = float(lin_), float(ang); pub.publish(m)
def spin(dt):
    e = time.monotonic() + dt
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.01)
def lm_str():
    return f"{CAM['lm']:.2f} m" if CAM['lm'] is not None else 'none'

t0 = time.monotonic()
while not all(k in S for k in ('st', 'yaw', 'drum_pts')) or CAM['n'] < 6 or (CAM['lm'] is None and a.absent_ok_s <= 0):
    spin(0.1)
    if time.monotonic() - t0 > 12: finish(2, f"RESULT fail: missing inputs {sorted(S)} cam {CAM['n']} landmark {lm_str()} ({CAM['npx']} px)")
st = S['st']; drum0 = S['drum_pts']; lm0 = CAM['lm']
print(f"start: landmark {lm_str()} ({CAM['npx']} px) | target {a.stop_at:.2f} | wheel {st['steer_angle_deg']:+.1f} | dir {st.get('direction')} | drum pts {drum0}")
if a.watch_drum and drum0 < 15: finish(2, f'RESULT fail: only {drum0} rear points — drum not gripped?')
if lm0 is not None and ((sign > 0 and lm0 <= a.stop_at + a.coast) or (sign < 0 and lm0 >= a.stop_at - a.coast)):
    finish(2 if a.must_move else 0, ('RESULT fail: already at the target before moving — wrong landmark?' if a.must_move else 'RESULT ok: already at the target'))
if a.dry_run: finish(0, 'RESULT dry-run')

want = 'forward' if sign > 0 else 'reverse'
if st.get('direction') != want:
    print(f'relay prime: {want} 0.5 s + 2.5 s idle')
    e = time.monotonic() + 0.5
    while time.monotonic() < e: cmd(sign * 0.5); spin(0.05)
    e = time.monotonic() + 2.5
    while time.monotonic() < e: cmd(0.0); spin(0.05)

yaw0 = S['yaw'] if a.hold_yaw is None else a.hold_yaw; why, ok, holding, lp, streak = '', False, False, 0.0, 0
t0 = time.monotonic(); last_lm, last_change = CAM['lm'], time.monotonic()
try:
    while True:
        spin(0.05); now = time.monotonic(); st = S['st']; lm = CAM['lm']
        if st.get('estopped'): why = 'E-stopped'; break
        if now - S.get('st_t', 0) > 1 or now - S.get('yaw_t', 0) > 1: why = 'status/IMU stale'; break
        if now - CAM['t'] > 1.5: why = 'camera stale'; break
        if now - t0 > a.max_s: why = 'time limit'; break
        dy = -((S['yaw'] - yaw0 + 180) % 360 - 180)                      # + = left
        if abs(dy) > a.max_yaw: why = f'heading drifted {dy:+.1f}'; break
        if a.watch_drum and S['drum_pts'] < 0.5 * drum0: why = f"drum leaving the jaws ({S['drum_pts']} vs {drum0})"; break
        if lm is None:
            if now - t0 > a.absent_ok_s: why = f"landmark never seen in {a.absent_ok_s:.0f} s"; break
        else:
            if sign > 0 and now - CAM['lm_t'] > 0.4 and lm <= a.stop_at + a.coast + a.lost_near:
                why, ok = f'landmark lost at {lm:.2f} m (under the near edge) = reached', True; break
            if now - CAM['lm_t'] > a.lost_s: why = f"landmark lost ({CAM['npx']} px)"; break
            if last_lm is None or abs(lm - last_lm) > 0.02: last_lm, last_change = lm, now
            if now - last_change > 4.0 and now - t0 > 5: why = f'landmark stuck at {lm:.2f} for 4 s (stalled?)'; break
            hit = (sign > 0 and lm <= a.stop_at + a.coast) or (sign < 0 and lm >= a.stop_at - a.coast)
            streak = streak + 1 if hit else 0
            if streak >= 2: why, ok = f'landmark {lm:.2f} m reached', True; break
        tgt = a.trim + max(-a.clip, min(a.clip, -sign * 2.0 * dy))
        ang, holding = steer_cmd(tgt, st['steer_angle_deg'], st.get('steer_rate_dps') or 0.0, holding, 2.0, 4.0)
        cmd(sign * lin, ang)
        if now - lp > 0.5:
            lp = now
            print(f"{now-t0:5.1f}s landmark {lm_str()} ({CAM['npx']} px) yaw {dy:+.1f} wheel {st['steer_angle_deg']:+.1f} V {st.get('throttle_v')} drum {S['drum_pts']}")
finally:
    for _ in range(40): cmd(0.0); spin(0.05)
    spin(2.5)
    dyf = -((S['yaw'] - yaw0 + 180) % 360 - 180) if 'yaw0' in dir() else 0.0
    print(f"STOP ({why}) | landmark now {lm_str()} | yaw(+left) {dyf:+.1f}")
    print('RESULT ' + ('ok' if ok else 'fail: ' + why))
    RUN['cam'] = False; cc.stop()
