#!/usr/bin/env python3
"""Stall entry turn (2026-11-20). Camera = rpicam on the AGV front, lens 0.85 m ahead of the rear axle.
The 'top line' is the stall's far tape, roughly perpendicular to the AGV at the start.

  stall_turn.py status                       no motion: wheel, yaw, top-line distance/angle
  stall_turn.py straight --stop-at D         forward, IMU heading hold, stop when the camera distance
                                             lens->top line reaches D (+ --coast allowance). Logs wheel reading
                                             while holding heading = straight trim.
  stall_turn.py steer DEG                    standing steer to a wheel READING (bridge limit 45)
  stall_turn.py arc --yaw DEG                forward with the wheel held at full left, stop at DEG of left yaw
                                             (minus --coast-yaw). Halts if the camera puts the front-right corner
                                             within --min-clear of the top line.
Every mode halts on: E-stop, front obstacle (front lidar, ignore < 0.6 m), stall, time limit, lost inputs."""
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
ap.add_argument('mode', choices=['status', 'straight', 'steer', 'arc', 'revarc'])
ap.add_argument('value', nargs='?', type=float)
ap.add_argument('--stop-at', type=float)
ap.add_argument('--coast', type=float, default=0.30, help='straight: stop this much early, m')
ap.add_argument('--yaw', type=float, default=90.0)
ap.add_argument('--coast-yaw', type=float, default=12.0)
ap.add_argument('--min-clear', type=float, default=0.05)
ap.add_argument('--front-half', type=float, default=0.355, help='half the FRONT width (71 cm front, user 2026-11-20)')
ap.add_argument('--clear-bias', type=float, default=0.10, help='camera near-range under-read: guard said ~0.02, tape 0.12 (2026-11-20)')
ap.add_argument('--trim', type=float, default=3.0, help='wheel reading for straight (start guess)')
ap.add_argument('--steer-max', type=float, default=44.0, help='arc wheel reading target')
ap.add_argument('--lin', type=float, default=0.5)
ap.add_argument('--stop-dist', type=float, default=0.8)
ap.add_argument('--front-ignore', type=float, default=0.6)
ap.add_argument('--no-prime', action='store_true')
ap.add_argument('--rear-stop', type=float, default=0.8, help='revarc: halt if rear lidar sees >=5 pts at 0.3..this m within |y|<0.7')
ap.add_argument('--max-s', type=float, default=20.0)
a = ap.parse_args()
HALF_W = a.front_half

rclpy.init(); n = rclpy.create_node('stall_turn')
pub = n.create_publisher(Twist, 'cmd_vel', 10)
brake = n.create_publisher(String, 'agv/brake', 10)
S = {}
def front_cb(m):
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, a.front_ignore, 10.0)
    s = (x > 0) & (np.abs(y) < 0.6)
    S['front'] = float(np.sort(x[s])[2]) if s.sum() >= 3 else 99.0
n.create_subscription(LaserScan, '/scan', front_cb, qos_profile_sensor_data)
def rear_cb(m):
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, 0.05, 3.0)
    S['rear_n'] = int(((x > 0.3) & (x < a.rear_stop) & (np.abs(y) < 0.7)).sum())
n.create_subscription(LaserScan, '/scan_rear', rear_cb, qos_profile_sensor_data)
n.create_subscription(String, 'agv/status', lambda m: S.update(st=json.loads(m.data), st_t=time.monotonic()), 10)
def imu(m):
    s = json.loads(m.data)
    if s.get('ok') and s.get('yaw_deg') is not None: S['yaw'] = float(s['yaw_deg']); S['yaw_t'] = time.monotonic()
n.create_subscription(String, 'agv/imu', imu, 10)

# camera thread: latest top line (the most perpendicular long line) in lens coords
CAM = {'line': None, 't': 0.0, 'n': 0}
cc = ColourCam(); cc.start(); stop_cam = False
def cam_loop():
    last = None
    while not stop_cam:
        t, bgr = cc.frame()
        if bgr is None or t == last: time.sleep(0.01); continue
        last = t
        try: L = floor_lines(bgr)
        except Exception: L = []
        # the far tape: long, and not a ray through the camera (fan pole etc. give dist < 0.3)
        cand = [l for l in L if l['dist'] > 0.3 and l['n'] > 150 and (l['x_range'][1] - l['x_range'][0] + l['y_range'][1] - l['y_range'][0]) > 0.8]
        if cand:
            CAM['lines'] = cand
            if a.mode in ('arc', 'revarc'):
                # the far tape stays ahead/right through a left turn: its normal (lens -> line) points +x or -y
                cand = [l for l in cand if l['normal'][0] - l['normal'][1] > 0.3]
                top = max(cand, key=lambda l: l['n']) if cand else None
            else:
                top = min(cand, key=lambda l: abs(abs(l['angle']) - 90))
            if top is not None:
                CAM['line'], CAM['t'] = top, t
        CAM['n'] += 1
threading.Thread(target=cam_loop, daemon=True).start()

def cmd(lin, ang=0.0):
    t = Twist(); t.linear.x, t.angular.z = float(lin), float(ang); pub.publish(t)
def spin(dt):
    e = time.monotonic() + dt
    while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=0.01)
def dyaw_left(y0): return -((S['yaw'] - y0 + 180) % 360 - 180)      # IMU yaw + = RIGHT
def corner_clear(line, corner):
    """distance from a lens-frame point to the line (positive = line still beyond the point)"""
    nv = np.array(line['normal']); return line['dist'] - float(np.dot(corner, nv)) + a.clear_bias
def front_clear(line):
    return min(corner_clear(line, np.array([0.0, -HALF_W])), corner_clear(line, np.array([0.0, HALF_W])))

t0 = time.monotonic()
while not all(k in S for k in ('st', 'yaw', 'front')) or CAM['n'] < 3 or (a.mode in ('straight', 'status') and CAM['line'] is None and time.monotonic() - t0 < 8):
    spin(0.1)
    if time.monotonic() - t0 > 12: cc.stop(); sys.exit(f'missing inputs: {sorted(S)} cam frames {CAM["n"]}')
st = S['st']; yaw0 = S['yaw']; L = CAM['line']
print(f"start: wheel {st['steer_angle_deg']:+.1f} | yaw {yaw0:.1f} | front {S['front']:.2f} m | brake {st.get('brake')} | dir {st.get('direction')} | estop {st.get('estopped')}")
if L: print(f"top line: {L['dist']:.3f} m from lens, dir {L['angle']:+.1f} deg, front-corner clearance {front_clear(L):.3f} m")
else: print('top line: NOT SEEN')
for l in CAM.get('lines', []): print(f"  line {l['n']} px dir {l['angle']:+.1f} dist {l['dist']:.3f}")
if a.mode == 'status': stop_cam = True; cc.stop(); sys.exit(0)

def release_brake():
    for _ in range(5): brake.publish(String(data='release')); spin(0.1)

def prime():
    if a.no_prime: return
    sg = -1.0 if a.mode == 'revarc' else 1.0
    print('relay prime: %s 0.5 s + 2.5 s idle' % ('reverse' if sg < 0 else 'forward'))
    e = time.monotonic() + 0.5
    while time.monotonic() < e: cmd(0.5 * sg); spin(0.05)
    e = time.monotonic() + 2.5
    while time.monotonic() < e: cmd(0.0); spin(0.05)

why, log, holding = 'done', [], False
t0 = time.monotonic(); lp = 0
try:
    if a.mode == 'steer':
        tgt = a.value
        while True:
            spin(0.03); st = S['st']; ang_now = st['steer_angle_deg']
            if abs(ang_now) > 55: why = f'wheel reading {ang_now:+.1f} past 55'; break
            if time.monotonic() - t0 > 12: why = 'steer timeout'; break
            ang, holding = steer_cmd(tgt, ang_now, st.get('steer_rate_dps') or 0.0, holding, 1.5, 3.0)
            if holding and abs(tgt - ang_now) <= 2.5: break
            cmd(0.0, ang)
    else:
        if L is None and a.mode == 'straight': sys.exit('no top line — refusing')
        release_brake(); prime()
        yaw0 = S['yaw']; last_move = time.monotonic(); last_yaw = yaw0
        while True:
            spin(0.05); now = time.monotonic(); st = S['st']
            if st.get('estopped'): why = 'E-stopped'; break
            if now - S.get('st_t', 0) > 1.0 or now - S.get('yaw_t', 0) > 1.0: why = 'status/IMU stale'; break
            if a.mode == 'revarc' and S.get('rear_n', 0) >= 5: why = f"rear obstacle ({S['rear_n']} pts 0.3..{a.rear_stop} m)"; break
            if a.mode != 'revarc' and S['front'] < a.stop_dist: why = f"obstacle {S['front']:.2f} m ahead"; break
            if now - t0 > a.max_s: why = 'time limit'; break
            dy = dyaw_left(yaw0); w = st['steer_angle_deg']
            if abs(w) > 55: why = f'wheel reading {w:+.1f} past 55'; break
            L = CAM['line']; cam_age = time.monotonic() - CAM['t']
            if a.mode == 'straight':
                if cam_age > 1.0: why = f'camera lost the top line ({cam_age:.1f} s)'; break
                if abs(dy) > 8: why = f'heading drifted {dy:+.1f}'; break
                if L['dist'] <= a.stop_at + a.coast: why = f"camera {L['dist']:.3f} m <= {a.stop_at}+{a.coast}"; break
                tgt = a.trim + max(-8.0, min(8.0, -2.0 * dy))
                log.append((now - t0, w, dy))
            elif a.mode == 'revarc':   # reverse with the wheel full LEFT -> heading turns RIGHT
                dr = -dy
                if dr >= a.yaw - a.coast_yaw: why = f'yaw right {dr:+.1f} reached'; break
                if dr < -5: why = f'turning the wrong way ({dr:+.1f})'; break
                if L is not None and cam_age < 0.6:
                    c = corner_clear(L, np.array([0.0, -HALF_W]))
                    if c < a.min_clear: why = f'front-right corner {c:.3f} m from the top tape'; break
                tgt = a.steer_max
                if abs(dr - last_yaw) > 0.5: last_move, last_yaw = now, dr
                if now - last_move > 4.0 and now - t0 > 6: why = 'no yaw change for 4 s (stalled?)'; break
            else:   # arc
                if dy >= a.yaw - a.coast_yaw: why = f'yaw {dy:+.1f} reached'; break
                if dy < -5: why = f'turning the wrong way ({dy:+.1f})'; break
                if L is not None and cam_age < 0.6:
                    c = corner_clear(L, np.array([0.0, -HALF_W]))
                    if c < a.min_clear: why = f'front-right corner {c:.3f} m from the top tape'; break
                tgt = a.steer_max
                if abs(dy - last_yaw) > 0.5: last_move, last_yaw = now, dy
                if now - last_move > 4.0 and now - t0 > 6: why = 'no yaw change for 4 s (stalled?)'; break
            ang, holding = steer_cmd(tgt, w, st.get('steer_rate_dps') or 0.0, holding, 2.0, 4.0)
            cmd(-a.lin if a.mode == 'revarc' else a.lin, ang)
            if now - lp > 0.4:
                lp = now
                extra = f"line {L['dist']:.3f} dir {L['angle']:+.1f} FRclear {corner_clear(L, np.array([0.0, -HALF_W])):.3f}" if L else 'no line'
                print(f"{now-t0:5.1f}s yaw {dy:+5.1f} wheel {w:+5.1f} V {st.get('throttle_v')} front {S['front']:.2f} | {extra} (age {cam_age:.1f})")
finally:
    for _ in range(40): cmd(0.0); spin(0.05)
    spin(2.0)
    st = S['st']; L = CAM['line']
    print(f"STOP ({why}) | yaw(+left) {dyaw_left(yaw0):+.1f} | wheel {st['steer_angle_deg']:+.1f}")
    if L: print(f"top line after: {L['dist']:.3f} m from lens, dir {L['angle']:+.1f}, FR corner clear {corner_clear(L, np.array([0.0, -HALF_W])):.3f}")
    for l in CAM.get('lines', []): print(f"  line {l['n']} px dir {l['angle']:+.1f} dist {l['dist']:.3f}")
    if a.mode == 'straight' and log:
        hold = [w for t, w, dy in log if t > 1.0]
        if hold: print(f"wheel while holding heading: median {np.median(hold):+.1f} (n {len(hold)})")
    stop_cam = True; cc.stop()
