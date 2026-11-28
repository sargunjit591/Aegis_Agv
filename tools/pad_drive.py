#!/usr/bin/env python3
"""Drive straight forward/reverse a set distance counted on the wheel
proximity sensor (GPIO26, rear-right wheel, HIGH on a pad). N evenly spaced
pads per turn, rolling circumference 1.541 m -> 1.541/N m per pad.
Between pads: time since the last pad x speed from the last pad interval,
capped at one pad pitch. Written 2026-11-06 (halls not counting).

usage: pad_drive.py reverse|forward METRES --pads N [--dry-run]

Halts (zero cmd) on: no pad for --pad-timeout s of drive voltage, heading
drift > 10 deg (IMU), obstacle in the travel corridor (front lidar going
forward, rear lidar reversing), time limit, E-stop."""
import sys, json, time, math, argparse, threading
import numpy as np, rclpy, lgpio
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
sys.path.insert(0, '/home/sargunjit/aegis_agv/ubuntu_ros2')
from agv_roam import scan_xy, steer_cmd
from hall_odometry import find_header_chip

REV_PIN, DEBOUNCE_US, CIRC = 26, 1000, 1.541

p = argparse.ArgumentParser()
p.add_argument('direction', choices=['reverse', 'forward'])
p.add_argument('metres', type=float)
p.add_argument('--pads', type=int, required=True)
p.add_argument('--trim', type=float, default=4.5, help='AS5600 reading for straight')
p.add_argument('--gain', type=float, default=2.0, help='wheel deg per deg heading error')
p.add_argument('--lead', type=float, default=0.35, help='stop early for coast, m')
p.add_argument('--pad-timeout', type=float, default=4.0)
p.add_argument('--stop-dist', type=float, default=0.8, help='obstacle stop, m')
p.add_argument('--max-rev-v', type=float, default=1.33)
p.add_argument('--swerve', action='store_true', help='forward only: shift up to 0.5 m sideways (<= 8 deg heading) around objects partly in the path')
p.add_argument('--front-ignore', type=float, default=0.25, help='front lidar returns closer than this are ignored, m (user: 0.4)')
p.add_argument('--force-prime', action='store_true', help='always do the relay prime pulse (e.g. after a bridge restart)')
p.add_argument('--rear-ignore', type=float, default=0.25, help='rear lidar returns closer than this are ours (jaw / gripped drum ~0.7)')
p.add_argument('--yaw-offset', type=float, default=0.0, help='hold this heading change, deg, + = left')
p.add_argument('--watch-drum', action='store_true', help='halt if the gripped drum leaves the jaws (rear lidar)')
p.add_argument('--until-front', type=float, default=None,
               help='reverse only: stop when the front lidar corridor range reaches this, m (user 2026-11-09: '
                    'place the drum by the wall distance; pads disagreed). METRES becomes a pad backstop that HALTS')
p.add_argument('--front-lead', type=float, default=0.03, help='--until-front coast allowance, m')
p.add_argument('--dry-run', action='store_true')
a = p.parse_args()
if a.until_front is not None and a.direction != 'reverse':
    sys.exit('--until-front is for reverse only')
sign = -1.0 if a.direction == 'reverse' else 1.0
pitch = CIRC / a.pads

h = lgpio.gpiochip_open(find_header_chip())
lgpio.gpio_claim_alert(h, REV_PIN, lgpio.RISING_EDGE)
lgpio.gpio_set_debounce_micros(h, REV_PIN, DEBOUNCE_US)
P = {'n': 0, 'times': []}
lock = threading.Lock()

def on_pad(_c, _g, level, _t):
    if level == 1:
        with lock:
            if P['times'] and time.monotonic() - P['times'][-1] < 0.2:
                return                    # double trigger on one pad (0.08 s seen 2026-11-06)
            P['n'] += 1; P['times'].append(time.monotonic())
cb = lgpio.callback(h, REV_PIN, lgpio.RISING_EDGE, on_pad)

rclpy.init(); n = rclpy.create_node('pad_drive')
pub = n.create_publisher(Twist, 'cmd_vel', 10)
S = {}
WH = []   # recent valid wall ranges

def corridor(m, key, ignore):
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, ignore, 10.0)
    s = (x > 0) & (np.abs(y) < 0.5)
    S[key] = float(np.sort(x[s])[2]) if s.sum() >= 3 else 99.0

# rear lidar: ignore < 0.25 m (open jaw at ~0.08 m)
def front_cb(m):
    corridor(m, 'front', a.front_ignore)
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, a.front_ignore, 3.0)
    s = (x > 0.3) & (x < 2.5) & (np.abs(y) < 1.2)
    S['fpts'] = (x[s], y[s])
    # wall range for --until-front: the corridor is too sparse at 5-6 m (0-2 points), so use
    # the 20th-percentile range of front points within +-1.2 m (>= 8 points), else 99
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, a.front_ignore, 12.0)
    w = x[(x > 0) & (np.abs(y) < 1.2)]
    if w.size >= 8:                      # sparse scans are skipped, never read as 'far'
        WH.append(float(np.percentile(w, 20))); del WH[:-5]
    if len(WH) >= 3:
        S['wall'] = float(np.median(WH))
n.create_subscription(LaserScan, '/scan', front_cb, qos_profile_sensor_data)
def rear_cb(m):
    corridor(m, 'rear', a.rear_ignore)
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, 0.05, 0.75)
    S['drum_pts'] = int(((x > 0) & (np.abs(y) < 0.5)).sum())   # gripped drum: centre ~0.36 m behind
n.create_subscription(LaserScan, '/scan_rear', rear_cb, qos_profile_sensor_data)
n.create_subscription(String, 'agv/status', lambda m: S.update(st=json.loads(m.data)), 10)

def imu(m):
    s = json.loads(m.data)
    if s.get('ok') and s.get('yaw_deg') is not None:
        S['yaw'] = float(s['yaw_deg'])
n.create_subscription(String, 'agv/imu', imu, 10)

def cmd(lin, ang=0.0):
    t = Twist(); t.linear.x, t.angular.z = float(lin), float(ang); pub.publish(t)

def spin(dt):
    e = time.monotonic() + dt
    while time.monotonic() < e:
        rclpy.spin_once(n, timeout_sec=0.01)

def distance(now):
    with lock:
        k, ts = P['n'], list(P['times'])
    if k == 0:
        return 0.0, k
    v = pitch / (ts[-1] - ts[-2]) if k >= 2 else 0.3
    return k * pitch + min(pitch, (now - ts[-1]) * v), k   # first pad counts as one pitch (conservative: stops early)

t0 = time.monotonic()
while not all(k in S for k in ('st', 'yaw', 'front', 'rear') + (('wall',) if a.until_front is not None else ())):
    spin(0.1)
    if time.monotonic() - t0 > 10:
        sys.exit(f'missing inputs: {sorted(S)}')
t1 = time.monotonic()
while 'wall' not in S and time.monotonic() - t1 < 3.0:   # wall median needs 3 valid scans
    spin(0.1)
st = S['st']; yaw0 = S['yaw']
if st['drive_v_reverse'] > a.max_rev_v + 1e-6:
    sys.exit(f"bridge reverse {st['drive_v_reverse']} V > {a.max_rev_v} — refusing")
print(f"start: {a.pads} pads -> {pitch:.3f} m/pad, {a.metres / pitch:.1f} pads for {a.metres} m | GPIO26 now "
      f"{lgpio.gpio_read(h, REV_PIN)} | front {S['front']:.2f} rear {S['rear']:.2f} m | wheel "
      f"{st['steer_angle_deg']:+.1f} | wall {S.get('wall', 99.0):.2f} m | brake {st.get('brake')} ({st.get('brake_mode')}) | rev {st['drive_v_reverse']} V")
if a.dry_run:
    sys.exit(0)

# The motor controller ignores the first throttle after the direction relay
# changes (every failed start on 2026-11-06). Same fix as agv_drum_pickup.py:
# 0.5 s pulse in the new direction, then 2.5 s idle.
drum_pts0 = S.get('drum_pts', 0)
if a.watch_drum and drum_pts0 < 15:
    sys.exit(f'--watch-drum: only {drum_pts0} rear points within 0.75 m — is the drum gripped?')
want = 'forward' if sign > 0 else 'reverse'
if a.force_prime or st.get('direction') != want:
    print(f"relay prime: {want} pulse 0.5 s + 2.5 s idle (relay was {st.get('direction')})")
    e = time.monotonic() + 0.5
    while time.monotonic() < e:
        cmd(sign * 0.5); spin(0.05)
    e = time.monotonic() + 2.5
    while time.monotonic() < e:
        cmd(0.0); spin(0.05)

why, holding, drive_s, last_pad_drive_s, lp, t0 = 'done', False, 0.0, 0.0, 0.0, time.monotonic()
# swerve state: lat = sideways offset from the start line (m, + = left), integrated from pads x heading
HALF, MARGIN, MAX_LAT, PASS_M = 0.45, 0.10, 0.5, 1.5
lat, lat_tgt, d_prev, d_seen, swerve_note = 0.0, 0.0, 0.0, -99.0, ''
try:
    while True:
        spin(0.05)
        now = time.monotonic(); st = S['st']
        d, k = distance(now)
        if (st.get('throttle_v') or 0) > 1.0:
            drive_s += 0.05
        if k and P['times'][-1] > now - 0.06:
            last_pad_drive_s = drive_s
        dyaw = -((S['yaw'] - yaw0 + 180) % 360 - 180)   # IMU yaw + = RIGHT (agv_drive_distance --imu-sign right); dyaw + = left
        dyaw -= a.yaw_offset                              # error from the wanted heading
        ahead = S['front'] if sign > 0 else S['rear']
        if a.watch_drum and S.get('drum_pts', 0) < 0.5 * drum_pts0:
            why = f"drum leaving the gripper ({S.get('drum_pts')} rear points vs {drum_pts0} at start)"; break
        if ahead < a.stop_dist: why = f'obstacle {ahead:.2f} m in the path'; break
        if abs(dyaw) > 10: why = f'heading drifted {dyaw:+.1f}'; break
        if drive_s - last_pad_drive_s > a.pad_timeout:
            why = f'no pad for {a.pad_timeout} s of drive (stalled, or sensor/pads)'; break
        if now - t0 > a.metres / 0.15 + 15: why = 'time limit'; break
        if st.get('estopped'): why = 'E-stopped'; break
        if a.until_front is not None:
            if S.get('wall', 0.0) >= a.until_front - a.front_lead:
                break
            if d >= a.metres:
                why = f"pad backstop {a.metres:.2f} m before the wall reached {a.until_front:.2f} m (wall {S.get('wall', 99.0):.2f})"; break
        elif d >= a.metres - a.lead: break
        head_tgt = 0.0
        if a.swerve and sign > 0:
            yaw_now = dyaw + a.yaw_offset
            lat += (d - d_prev) * math.sin(math.radians(yaw_now)); d_prev = d
            fx, fy = S.get('fpts', (np.array([]), np.array([])))
            inpath = np.abs(fy) < HALF + MARGIN
            if inpath.sum() >= 3:
                oy = fy[inpath]
                # body frame: shift right past an object on the left, and vice versa
                need = (oy.min() - (HALF + MARGIN)) if np.median(oy) > 0 else (oy.max() + HALF + MARGIN)
                cand = lat + need
                if abs(cand) <= MAX_LAT:
                    lat_tgt, d_seen = cand, d
                    swerve_note = f'swerve to {lat_tgt:+.2f} m'
            elif d - d_seen > PASS_M:
                lat_tgt = 0.0                          # object passed: back to the line
            head_tgt = max(-6.0, min(6.0, 20.0 * (lat_tgt - lat)))   # deg, + = left
        # forward: yaw + (left) -> steer right; reversing flips it
        tgt = a.trim + max(-8.0, min(8.0, -sign * a.gain * (dyaw - head_tgt)))
        ang, holding = steer_cmd(tgt, st['steer_angle_deg'], st.get('steer_rate_dps') or 0.0, holding, 2.0, 4.0)
        cmd(sign * 0.5, ang)
        if now - lp > 0.5:
            lp = now
            print(f"{now-t0:5.1f}s  pads {k}  d {d:4.2f} m  yaw {dyaw:+5.1f}  wheel {st['steer_angle_deg']:+5.1f}  "
                  f"V {st.get('throttle_v')}  {'front' if sign > 0 else 'rear'} {ahead:.2f}"
                  + (f"  wall {S.get('wall', 99.0):.2f}->{a.until_front:.2f}" if a.until_front is not None else '') + (f"  lat {lat:+.2f}->{lat_tgt:+.2f}" if a.swerve else ''))
finally:
    for _ in range(40):
        cmd(0.0); spin(0.05)
    spin(2.5)
    d, k = distance(time.monotonic() - 99)   # pads only, no interpolation
    ts = P['times']
    gaps = [round(b - a_, 2) for a_, b in zip(ts, ts[1:])]
    print(f"WALL_END {S.get('wall', 99.0):.3f}")
    print(f"STOP ({why}) | pads {k} = {k * pitch:.2f} m (incl. coast) of {a.metres} | "
          f"yaw(+left) {-((S['yaw'] - yaw0 + 180) % 360 - 180):+.1f} | pad gaps s {gaps}")
    cb.cancel(); lgpio.gpiochip_close(h)
