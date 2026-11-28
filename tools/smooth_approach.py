#!/usr/bin/env python3
"""Smooth reverse onto the drum (plan step 2, 2026-11-09).

One continuous reverse instead of the stop-and-go pickup steps:
  * relay prime if needed (0.5 s reverse pulse + 2.5 s idle, drum tracked)
  * kick at --kick-v until the drum range starts closing, then --hold-v;
    hold is nudged up if it stalls, down if it runs faster than --vmax
  * wheel trims (<= --wheel-max, from agv_drum_pickup.plan_step) ONLY while rolling
  * stop when the drum centre is at --grip-back behind the rear lidar,
    minus a coast allowance; then optionally close the gripper (--grip)

Halts (zero cmd_vel, reverse volts restored) on: drum lost 0.5 s, overrun, plan
'miss', wheel |angle| > 20, steering reading not following, stall, timeout.

usage: smooth_approach.py --dry-run            (no motion; prints live plan)
       smooth_approach.py --yes [--grip]
"""
import argparse, json, math, sys, threading, time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

sys.path.insert(0, '/home/sargunjit/aegis_agv/ubuntu_ros2')
import agv_drum_pickup as P  # noqa: E402
import agv_roam as R  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--dry-run', action='store_true')
ap.add_argument('--sim', action='store_true', help='refuse to run if a real AGV node is visible')
ap.add_argument('--yes', action='store_true')
ap.add_argument('--grip', action='store_true', help='close the gripper --grip-s once in tolerance')
ap.add_argument('--grip-s', type=float, default=6.0)
ap.add_argument('--kick-v', type=float, default=1.33)
ap.add_argument('--hold-v', type=float, default=1.30)
ap.add_argument('--hold-min', type=float, default=1.25)
ap.add_argument('--kick-max-s', type=float, default=1.5, help='halt if no motion after this kick')
ap.add_argument('--vmax', type=float, default=0.20, help='m/s; above this lower the hold volts')
ap.add_argument('--stall-s', type=float, default=1.0)
ap.add_argument('--coast-s', type=float, default=0.35, help='stop this many seconds of travel early')
ap.add_argument('--lookahead', type=float, default=0.30)
ap.add_argument('--steer-tol', type=float, default=2.0, help='look-ahead stop band, deg')
ap.add_argument('--steer-rearm', type=float, default=4.0, help='re-steer only past this error, deg')
ap.add_argument('--coast-allow-s', type=float, default=0.8, help='wheel coast time after a steer stop, s')
ap.add_argument('--uncmd-rate', type=float, default=15.0, help='halt if the wheel turns faster than this uncommanded, deg/s')
ap.add_argument('--max-s', type=float, default=40.0)
ap.add_argument('--rev-default-v', type=float, default=1.33, help='reverse volts restored at exit')
ap.add_argument('--log', default=None, help='per-cycle CSV log file')
ap.add_argument('--grip-back', type=float, default=0.362)
ap.add_argument('--grip-left', type=float, default=-0.006)
ap.add_argument('--tol-x', type=float, default=0.03)
ap.add_argument('--tol-y', type=float, default=0.03)
ap.add_argument('--track-gate', type=float, default=0.15, help='max drum-fix jump per scan, m (drum moves ~3 cm/scan)')
ap.add_argument('--max-ey', type=float, default=0.6, help='refuse to start if the drum is this far off centre, m (17:28: locked onto an object 2.4 m to the side)')
ap.add_argument('--ey-grow', type=float, default=0.25, help='halt if |lateral error| grows this far past its start, m')
a = ap.parse_args()


def refuse_if_real_agv(node, wait_s=3.0):
    """Sim safety: abort if any real AGV node is on this ROS domain (2026-11-09 incident)."""
    import time as _t
    real = ('agv_motor_bridge', 'sllidar_rear', 'sllidar_node', 'agv_imu')
    t_end = _t.monotonic() + wait_s
    while _t.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
        seen = [x for x in node.get_node_names() if x in real]
        if seen:
            raise SystemExit(f'REFUSING: real AGV nodes on this domain: {seen}')

# pickup defaults (geometry, planner gains, wheel trim) + our overrides
pa = P.build_parser().parse_args([])
pa.grip_back, pa.grip_left, pa.tol_x, pa.tol_y = a.grip_back, a.grip_left, a.tol_x, a.tol_y
X_T = pa.grip_back - pa.axle_behind_lidar


def log(m):
    print(time.strftime('%H:%M:%S'), m, flush=True)


class Halt(Exception):
    pass


rclpy.init()
n = rclpy.create_node('smooth_approach')
if a.sim:
    refuse_if_real_agv(n)
lock = threading.Lock()
S = {'scan': None, 'scan_t': 0.0, 'st': {}, 'st_t': 0.0}


def on_scan(m):
    x, y = P.rear_points(m.ranges, m.angle_min, m.angle_increment, pa.rear_yaw_deg)
    with lock:
        S['scan'], S['scan_t'] = (x, y), time.monotonic()


def on_st(m):
    try:
        d = json.loads(m.data)
    except Exception:
        return
    with lock:
        S['st'], S['st_t'] = d, time.monotonic()


n.create_subscription(LaserScan, '/scan_rear', on_scan, qos_profile_sensor_data)
n.create_subscription(String, '/agv/status', on_st, 10)
cmd_pub = n.create_publisher(Twist, '/cmd_vel', 10)
volt_pub = n.create_publisher(Float32, '/agv/drive_volts_reverse', 10)
grip_pub = n.create_publisher(String, '/agv/gripper_cmd', 10)
brake_pub = n.create_publisher(String, '/agv/brake', 10)
stop_spin = threading.Event()


def _spin():
    while not stop_spin.is_set():
        rclpy.spin_once(n, timeout_sec=0.05)


spin_thread = threading.Thread(target=_spin, daemon=True)
spin_thread.start()


def shutdown_ros():
    stop_spin.set()
    spin_thread.join(timeout=1.0)
    n.destroy_node()
    rclpy.shutdown()


def cmd(lin=0.0, ang=0.0):
    t = Twist()
    if not a.dry_run:
        t.linear.x, t.angular.z = float(lin), float(ang)
    cmd_pub.publish(t)


def volts(v):
    if not a.dry_run:
        volt_pub.publish(Float32(data=float(v)))


def snap():
    with lock:
        return S['scan'], S['scan_t'], dict(S['st']), S['st_t']


def drum_near(near, gate=0.35):
    scan, t, *_ = snap()
    if scan is None:
        return None, t
    d = P.find_drum(scan[0], scan[1], pa.drum_dia, pa.dia_tol, near, gate=gate)
    return d, t


def plan(cx, cy):
    xd, yd = cx - pa.axle_behind_lidar, cy - pa.lidar_left
    pa.step_max = pa.step_min = min(a.lookahead, max(0.04, xd - X_T))
    return P.plan_step(xd, yd, pa)


# ---------- startup ----------
t0 = time.monotonic()
while True:
    scan, rt, st, stt = snap()
    now = time.monotonic()
    if scan is not None and now - rt < 0.6 and now - stt < 0.6:
        break
    if now - t0 > 15:
        sys.exit('missing /scan_rear or /agv/status')
    time.sleep(0.1)

got = []
for _ in range(40):
    d, _ = drum_near(None)
    if d:
        got.append(d[:2])
    if len(got) >= 8:
        break
    time.sleep(0.1)
if len(got) < 5:
    sys.exit(f'drum not found ({len(got)} scans)')
cx, cy = np.median(np.array(got), axis=0)
st = snap()[2]
p0 = plan(cx, cy)
log(f'DRUM {cx:.3f} m behind lidar, {cy - pa.lidar_left:+.3f} m right of centreline | '
    f'rem {p0["rem_m"]:.3f} m, ey {p0["ey_m"]*1000:+.0f} mm -> {p0["state"]} wheel {p0["delta_deg"]:+.0f} '
    f'(target reading {p0["delta_deg"] + pa.wheel_trim:+.1f}) | wheel now {st.get("steer_angle_deg"):+.1f} | '
    f'grip {st.get("grip")} relay {st.get("direction")} brake {st.get("brake")}')
if not a.dry_run and abs(p0['ey_m']) > a.max_ey:
    shutdown_ros()
    print('=' * 60 + f"\nRESULT: HALT: drum {p0['ey_m']:+.2f} m off centre > {a.max_ey} — wrong object?\n" + '=' * 60, flush=True)
    sys.exit(1)
if a.dry_run:
    log('dry run: no motion')
    shutdown_ros()
    sys.exit(0)
if not a.yes and input('Area behind clear, gripper OPEN, E-stop in reach? (yes/no): ').strip() != 'yes':
    sys.exit('aborted')

near = (cx, cy)
EY0 = abs(p0['ey_m'])
LOGF = open(a.log, "w", buffering=1) if a.log else None
seen = time.monotonic()
hist = []                    # (t, rem)
steering = 0.0               # current ang command
holding = True
steer_since = (0.0, 0.0, 0.0)  # (t, deg, ang)
result = 'halt'


def track():
    """Update the drum fix from the newest scan; returns (cx, cy, rem, ey, plan) or raises."""
    global near, seen
    d, t = drum_near(near, gate=a.track_gate)
    now = time.monotonic()
    if LOGF:
        LOGF.write(f'{now:.3f},{t:.3f},{d[0] if d else float("nan"):.4f},{d[1] if d else float("nan"):.4f},'
                   f'{near[0]:.4f},{near[1]:.4f}\n')
    if d is not None:
        near, seen = (d[0], d[1]), now
    elif now - seen > 0.5:
        raise Halt(f'drum lost for {now - seen:.1f} s near {near[0]:.2f} m / {near[1]:+.2f} m')
    p = plan(*near)
    rem = p['rem_m']
    # 2026-11-09 17:02: the fix crept 2.5 m sideways onto another object and the
    # approach steered after it. A drum we are steering toward never drifts away.
    if abs(p['ey_m']) > EY0 + a.ey_grow:
        raise Halt(f"drum fix walking sideways: ey {p['ey_m']*1000:+.0f} mm vs {EY0*1000:.0f} mm at start "
                   f"(fix at {near[0]:.2f} m / {near[1]:+.2f} m) — locked onto something else?")
    if not hist or hist[-1][1] != rem:
        hist.append((now, rem))
    del hist[:-30]
    if near[0] < pa.grip_back - pa.overrun:
        raise Halt(f'OVERRUN: drum {near[0]:.3f} m behind lidar (grip {pa.grip_back:.3f})')
    return p


def speed(window=0.5):
    """Closing speed from the rem history, m/s (+ = approaching)."""
    now = time.monotonic()
    h = [x for x in hist if now - x[0] <= window]
    if len(h) < 3 or h[-1][0] - h[0][0] < 0.2:
        return 0.0
    tt = np.array([x[0] for x in h]); rr = np.array([x[1] for x in h])
    return float(-np.polyfit(tt - tt[0], rr, 1)[0])


def steer_cmd(p, st, rolling):
    """Wheel trim with the bridge-rate look-ahead (agv_roam.steer_cmd, as the pickup
    uses), hysteresis tol/rearm, only while rolling. Halts on uncommanded wheel motion."""
    global steering, steer_since, holding
    deg, rate = st.get('steer_angle_deg'), st.get('steer_rate_dps') or 0.0
    if deg is None or abs(deg) > 20:
        raise Halt(f'wheel angle {deg}')
    target = (p['delta_deg'] if p['state'] == 'move' else 0.0) + pa.wheel_trim
    if rolling:
        ang, holding = R.steer_cmd(target, deg, rate, holding, a.steer_tol, a.steer_rearm)
        steering = 0.5 * ang                     # + = left
    else:
        steering = 0.0
    now = time.monotonic()
    if steering != steer_since[2]:
        steer_since = (now, deg, steering)
    elif steering != 0.0 and now - steer_since[0] > 1.0:
        r = abs(deg - steer_since[1]) / (now - steer_since[0])
        if r < pa.min_steer_rate:
            raise Halt(f'wheel reading moved {r:.1f} deg/s while steering — AS5600 not following?')
    elif steering == 0.0 and now - steer_since[0] > a.coast_allow_s and abs(rate) > a.uncmd_rate:
        raise Halt(f'wheel moving {rate:+.0f} deg/s with no steer command (at {deg:+.1f}) — '
                   f'back-driven or AS5600 slipping? Check by eye')
    return steering, target, deg


try:
    brake_pub.publish(String(data='release'))
    volts(a.kick_v)
    time.sleep(0.3)
    st = snap()[2]
    if st.get('direction') != 'reverse':
        log('relay prime: 0.5 s reverse + 2.5 s idle')
        t1 = time.monotonic()
        while time.monotonic() - t1 < 0.5:
            cmd(-0.5); track(); time.sleep(0.05)
        while time.monotonic() - t1 < 3.0:
            cmd(0.0); track(); time.sleep(0.05)
        log(f'after prime: drum {near[0]:.3f} m')
    phase, v_hold = 'kick', a.hold_v
    t_start = t_phase = time.monotonic()
    t_progress, best_rem = t_start, None
    last_log = 0.0
    while True:
        now = time.monotonic()
        if now - t_start > a.max_s:
            raise Halt('timeout')
        p = track()
        st = snap()[2]
        rem, v = p['rem_m'], speed()
        if best_rem is None or rem < best_rem - 0.01:
            best_rem, t_progress = rem, now
        if p['state'] == 'miss':
            raise Halt(f"would miss: ey {p['ey_m']*1000:+.0f} mm with {rem:.2f} m left")
        if rem <= max(0.0, v * a.coast_s):
            cmd(0.0)
            log(f'STOP at rem {rem:+.3f} m, speed {v:.2f} m/s')
            result = 'stopped'
            break
        if phase == 'kick':
            if v > 0.05:
                phase, t_phase = 'hold', now
                volts(v_hold)
                log(f'rolling at {v:.2f} m/s, rem {rem:.2f} -> hold {v_hold:.2f} V')
            elif now - t_phase > a.kick_max_s:
                raise Halt(f'no motion after {a.kick_max_s:.1f} s kick at {a.kick_v:.2f} V')
        else:
            if now - t_progress > a.stall_s:
                if v_hold >= a.kick_v - 1e-6:
                    raise Halt(f'stalled at {v_hold:.2f} V')
                v_hold = min(a.kick_v, v_hold + 0.03); volts(v_hold); t_progress = now
                log(f'stall -> hold {v_hold:.2f} V')
            elif v > a.vmax and v_hold > a.hold_min and now - t_phase > 0.5:
                v_hold = max(a.hold_min, v_hold - 0.02); volts(v_hold); t_phase = now
                log(f'fast {v:.2f} m/s -> hold {v_hold:.2f} V')
        ang, target, deg = steer_cmd(p, st, rolling=v > 0.03)
        cmd(-0.5, ang)
        if now - last_log > 0.5:
            last_log = now
            log(f'rem {rem:5.2f} ey {p["ey_m"]*1000:+4.0f}mm v {v:.2f} | wheel {deg:+5.1f}->{target:+5.1f} '
                f'{"L" if ang > 0 else "R" if ang < 0 else "-"} | {st.get("throttle_v")} V')
        time.sleep(0.05)
    # coast + settle, keep tracking
    t1 = time.monotonic()
    while time.monotonic() - t1 < 2.5:
        cmd(0.0); p = track(); time.sleep(0.05)
    ey = p['ey_m']
    log(f'SETTLED: drum {near[0]:.3f} m behind lidar ({near[0] - pa.grip_back:+.3f} vs grip), '
        f'{near[1] - pa.lidar_left:+.3f} m right of centreline, ey {ey*1000:+.0f} mm')
    inside = abs(near[0] - pa.grip_back) <= a.tol_x and abs(ey) <= a.tol_y
    result = 'in tolerance' if inside else 'OUT of tolerance'
    if inside and a.grip:
        log(f'closing gripper {a.grip_s:.0f} s')
        grip_pub.publish(String(data='close'))
        time.sleep(a.grip_s)
        grip_pub.publish(String(data='stop'))
        result = 'gripped'
except Halt as e:
    result = f'HALT: {e}'
except KeyboardInterrupt:
    result = 'interrupted'
finally:
    for _ in range(10):
        cmd(0.0); time.sleep(0.03)
    volts(a.rev_default_v)
    time.sleep(0.2)
    print('=' * 60 + f'\nRESULT: {result}\n' + '=' * 60, flush=True)
    shutdown_ros()
