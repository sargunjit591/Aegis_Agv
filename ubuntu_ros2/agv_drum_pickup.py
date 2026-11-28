#!/usr/bin/env python3
"""
============================================================
PROJECT AEGIS — REVERSE ONTO A DRUM, GRIP IT, DRIVE FORWARD
============================================================
The gripper is at the REAR. The rear lidar (/scan_rear) finds the drum
(circle fit, must be ~20 in across) and the AGV backs onto it in short
stop-measure-steer-reverse steps (steering only works standing, so every
correction is made with the AGV still). Then the gripper closes and
agv_drive_distance.py drives forward --forward m while this script watches
that the drum stays in the gripper (E-stop if it doesn't).

Geometry (2026-10-31, from the user):
  rear axle            0.133 m behind the rear lidar (axle base_link x -0.900,
                       rear lidar -0.767)
  rear lidar           0.110 m LEFT of the AGV centreline
  OAK lens             0.076 m behind the rear lidar, 0.241 m right
  gripped drum         front face ~5 in (0.127 m) behind the OAK lens,
                       centre ~1 in (0.025 m) left of the centreline
                       -> centre 0.457 m behind the rear lidar
  jaws                 right jaw fixed, left jaw on the linear actuator;
                       open = drum + ~1.5 in, so the open gap is centred
                       0.75 in (0.019 m) left of the gripped position
                       -> aim the drum at 0.044 m left, +-0.019 m of play

Frame used below ("B", rear-axle frame): x = metres BEHIND the rear axle,
y = metres to the RIGHT of the AGV centreline (lidar y minus --lidar-left). Reversing with the wheel at +delta (left)
turns the heading right: dtheta = -tan(delta)/L per metre reversed.

SEQUENCE
  1  wait for /scan_rear, /scan, /agv/status, halls
  2  find the drum (median of several scans; diameter check)
  3  loop: stand still -> measure drum -> plan wheel angle + step length
     (wheel angle that removes --gain of the sideways error this step) -> steer standing -> reverse pulse
     (relay primed first if the bridge is not in reverse) -> settle
  4  drum centre within --tol-x of the grip point and within --tol-y
     sideways -> close the gripper (standing), check the drum is held
  5  prime the relay forward, run agv_drive_distance.py --distance --forward
     while watching the drum on the rear lidar

SAFETY
  * never moves in --dry-run (only zero commands on /cmd_vel, no gripper commands)
  * halts on: anything other than the drum within --rear-stop behind;
    anything within --side-clear of the front lidar; drum closer than the
    grip point by --overrun; wheels turning forward while reversing;
    wheels not turning in a pulse; stale scans / status; bridge E-stop or
    steering fault; wheel not reaching its angle standing; lateral error
    still > --tol-y inside --straight-zone (would hit a jaw); --max-steps;
    drum lost or diameter wrong
  * reverse pulses are short (adaptive, <= --pulse-max s) and the AGV is
    stopped and settled before every measurement
  * during the forward drive: drum leaves the gripper -> /agv/estop
  E-stop: ros2 topic pub --once /agv/estop std_msgs/msg/Bool "{data: true}"
  Claims GPIO 17/27/22 (halls) until step 5, then releases them.

PREREQUISITES (running)
  agv_motor_bridge.py, agv_imu_node.py (for agv_drive_distance.py),
  front lidar  /dev/lidar_front -> /scan
  rear lidar   ros2 run sllidar_ros2 sllidar_node --ros-args -r __node:=sllidar_rear
               -r scan:=/scan_rear -p serial_port:=/dev/lidar_rear
               -p serial_baudrate:=460800 -p frame_id:=laser_rear -p angle_compensate:=true

USAGE
  python3 agv_drum_pickup.py --dry-run
  python3 agv_drum_pickup.py --yes --forward 4
============================================================
"""

import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time

import numpy as np

WHEELBASE_M = 0.9
HALL_M_PER_COUNT = 0.0096315
DRUM_DIA_M = 0.507              # 20 in, measured by the rear lidar 2026-10-31
PRIME_S, PRIME_PAUSE_S = 0.5, 2.5


# ================= pure logic (simulated in tests/test_drum_pickup.py) =================
def rear_points(ranges, angle_min, angle_inc, yaw_deg, lo=0.05, hi=12.0):
    """Rear-lidar scan -> points in the rear-LIDAR frame: x behind, y right (m).
    Raw bearing 180 deg = straight back; yaw_deg = the lidar's mounting yaw
    (TF base_link -> laser_rear)."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(r.size) * angle_inc + math.radians(yaw_deg)
    ok = np.isfinite(r) & (r >= lo) & (r <= hi)
    r, a = r[ok], a[ok]
    # base frame: x fwd = r cos a, y left = r sin a  ->  behind = -x, right = -y
    return -r * np.cos(a), -r * np.sin(a)


def fit_circle(x, y):
    """Algebraic least-squares circle: (cx, cy, diameter, rms residual)."""
    A = np.c_[2 * x, 2 * y, np.ones_like(x)]
    c = np.linalg.lstsq(A, x * x + y * y, rcond=None)[0]
    R = math.sqrt(max(c[2] + c[0] ** 2 + c[1] ** 2, 0.0))
    res = np.hypot(x - c[0], y - c[1]) - R
    return float(c[0]), float(c[1]), 2.0 * R, float(np.sqrt(np.mean(res ** 2)))


def clusters(x, y, gap=0.08, min_pts=6):
    """Split points (in scan order) where consecutive points are > gap apart."""
    if x.size == 0:
        return []
    d = np.hypot(np.diff(x), np.diff(y))
    cuts = np.where(d > gap)[0] + 1
    out = [(x[s], y[s]) for s in np.split(np.arange(x.size), cuts) if s.size >= min_pts]
    # the scan wraps at +-180 deg: join the first and last cluster if they touch
    if len(out) > 1 and math.hypot(x[0] - x[-1], y[0] - y[-1]) <= gap:
        lx, ly = out.pop()
        fx, fy = out[0]
        out[0] = (np.r_[lx, fx], np.r_[ly, fy])
    return out


def find_drum(x, y, dia=DRUM_DIA_M, dia_tol=0.10, near=None, gate=0.5, max_rms=0.015,
              side=None):
    """Best drum candidate (cx, cy, dia, rms, n) behind the AGV, or None.
    near = last known centre: only clusters within `gate` of it count."""
    best = None
    for cx_, cy_ in drum_windows(clusters(x, y), dia):
        if cx_.size < 6 or np.mean(cx_) <= 0.0:
            continue
        if near is not None and math.hypot(np.mean(cx_) - near[0], np.mean(cy_) - near[1]) > gate + dia:
            continue
        c = fit_circle(cx_, cy_)
        # loose free-fit size check: at ~4 m the C1 range comes in 3-4 cm steps
        # and the free fit of a 45-deg arc wanders (0.37-0.53 m seen on the drum)
        if abs(c[2] - dia) > 2.5 * dia_tol:
            continue
        # the arc must face the lidar: centre further away than the points
        if math.hypot(c[0], c[1]) <= float(np.median(np.hypot(cx_, cy_))):
            continue
        if near is not None and math.hypot(c[0] - near[0], c[1] - near[1]) > gate:
            continue
        # centre again with the radius fixed at the known drum: far more stable
        # than the free fit on a short arc (a 0.5 m drum at 3.7 m is ~45 deg of arc)
        fx, fy = fit_circle_fixed(cx_, cy_, dia / 2.0, c[0], c[1])
        # the real test: residual against a circle of the KNOWN size
        rms = float(np.sqrt(np.mean((np.hypot(cx_ - fx, cy_ - fy) - dia / 2.0) ** 2)))
        if rms > max_rms:
            continue
        if math.hypot(fx, fy) <= float(np.median(np.hypot(cx_, cy_))):
            continue
        if near is not None and math.hypot(fx - near[0], fy - near[1]) > gate:
            continue
        if side is not None and not side[0] <= fy <= side[1]:
            continue
        score = rms + 0.1 * abs(c[2] - dia)
        if best is None or score < best[0]:
            best = (score, (fx, fy, c[2], rms, int(cx_.size)))
    return None if best is None else best[1]


def drum_windows(cls, dia):
    """Candidate point sets for a drum: each cluster no wider than a drum, and for
    wider clusters (the drum's arc joined to whatever is behind or beside it)
    every run of consecutive points spanning at most one drum width."""
    out = []
    for x, y in cls:
        n = x.size
        if math.hypot(x[0] - x[-1], y[0] - y[-1]) <= 1.15 * dia:
            out.append((x, y))
            continue
        for i in range(0, n - 7, 2):
            j = i + 1
            while j < n and math.hypot(x[j] - x[i], y[j] - y[i]) <= 1.05 * dia:
                j += 1
            if j - i >= 8:
                out.append((x[i:j], y[i:j]))
    return out


def fit_circle_fixed(x, y, r, cx, cy, iters=15):
    """Centre of a circle of known radius r through the points (Gauss-Newton)."""
    for _ in range(iters):
        dx, dy = x - cx, y - cy
        d = np.hypot(dx, dy)
        d[d < 1e-9] = 1e-9
        res = d - r
        J = np.c_[-dx / d, -dy / d]
        step = np.linalg.lstsq(J, -res, rcond=None)[0]
        cx, cy = cx + step[0], cy + step[1]
        if abs(step[0]) + abs(step[1]) < 1e-6:
            break
    return float(cx), float(cy)


def plan_step(xd, yd, a):
    """One step from the drum centre (xd behind, yd right) in the rear-AXLE frame.
    Returns dict(state, delta_deg, step_m, rem_m, ey_m):
      state 'grip'  — at the grip point and inside the lateral play
            'miss'  — too close to still fix the lateral error
            'move'  — steer to delta_deg, reverse step_m"""
    x_t = a.grip_back - a.axle_behind_lidar        # drum centre at grip, axle frame
    ey = yd + a.grip_left                          # lateral error of the aim point
    rem = xd - x_t
    out = dict(rem_m=rem, ey_m=ey, delta_deg=0.0, step_m=0.0)
    if rem <= a.tol_x:
        out['state'] = 'grip' if abs(ey) <= a.tol_y else 'miss'
        return out
    step = min(a.step_max, max(a.step_min, a.step_frac * rem))
    step = min(step, rem)               # never plan past the grip point
    if rem <= a.straight_zone:
        # too close for a wheel correction to act: straight in, or give up
        if abs(ey) > a.tol_y:
            out['state'] = 'miss'
            return out
        delta = 0.0
    else:
        # Reversing straight keeps the drum's sideways offset, so ey is the
        # final error. Pick the wheel angle that removes a share (--gain) of
        # it by the end of this step (exact kinematics, searched on a grid).
        goal = yd - a.gain * ey
        best = None
        for d in np.arange(-a.wheel_max, a.wheel_max + 1e-9, 0.5):
            pose = reverse_kinematics((0.0, 0.0, 0.0), d, step, n=10)
            _, y_new = drum_in_axle_frame(pose, (-xd, -yd))
            err = abs(y_new - goal)
            if best is None or err < best[0]:
                best = (err, d)
        delta = float(round(best[1]))
        if abs(delta) < a.wheel_min:
            delta = 0.0
    out.update(state='move', delta_deg=float(delta), step_m=step)
    return out


def reverse_kinematics(pose, delta_deg, ds, n=20):
    """Rear-axle pose (X, Y, th) in a world frame (x fwd, y left at start)
    after reversing ds metres with the wheel at delta_deg."""
    X, Y, th = pose
    k = math.tan(math.radians(delta_deg)) / WHEELBASE_M
    h = ds / n
    for _ in range(n):
        th -= k * h
        X -= math.cos(th) * h
        Y -= math.sin(th) * h
    return X, Y, th


def drum_in_axle_frame(pose, drum):
    """World drum centre -> (behind, right) of the rear axle at pose."""
    X, Y, th = pose
    vx, vy = drum[0] - X, drum[1] - Y
    fwd = vx * math.cos(th) + vy * math.sin(th)
    left = -vx * math.sin(th) + vy * math.cos(th)
    return -fwd, -left


# ================= ROS node =================
def build_parser():
    p = argparse.ArgumentParser(description='AGV: reverse onto a drum, grip it, drive forward')
    p.add_argument('--grip-back', type=float, default=0.457,
                   help='drum centre behind the rear lidar when gripped, m')
    p.add_argument('--grip-left', type=float, default=0.044,
                   help='aim the drum centre this far LEFT of the centreline (open-gap centre), m')
    p.add_argument('--axle-behind-lidar', type=float, default=0.133)
    p.add_argument('--lidar-left', type=float, default=0.110,
                   help='rear lidar sits this far LEFT of the AGV centreline, m (user, 2026-10-31)')
    p.add_argument('--rear-yaw-deg', type=float, default=-1.0, help='TF yaw of laser_rear')
    p.add_argument('--drum-dia', type=float, default=DRUM_DIA_M)
    p.add_argument('--search-side', type=float, default=1.0,
                   help='first detection: drum centre within this of the AGV centreline, m')
    p.add_argument('--dia-tol', type=float, default=0.10)
    p.add_argument('--tol-x', type=float, default=0.03, help='grip when this close to the grip point, m')
    p.add_argument('--tol-y', type=float, default=0.015, help='allowed sideways error at grip, m')
    p.add_argument('--straight-zone', type=float, default=0.12,
                   help='last metres reversed with the wheel straight, m')
    p.add_argument('--gain', type=float, default=0.8,
                   help='share of the sideways error each step removes')
    p.add_argument('--overrun', type=float, default=0.04,
                   help='halt if the drum gets this much closer than the grip point, m')
    p.add_argument('--step-max', type=float, default=0.30)
    p.add_argument('--step-min', type=float, default=0.04)
    p.add_argument('--step-frac', type=float, default=0.4)
    p.add_argument('--wheel-max', type=float, default=10.0,
                   help='largest wheel angle the approach may use, deg (small trims only)')
    p.add_argument('--wheel-min', type=float, default=1.5, help='smaller wheel angles -> 0')
    p.add_argument('--steer-tol', type=float, default=2.0)
    p.add_argument('--min-steer-rate', type=float, default=5.0,
                   help='halt if the wheel READING turns slower than this while steering, deg/s '
                        '(standing on the floor the wheel turns ~12-13 deg/s)')
    p.add_argument('--rate-check-s', type=float, default=0.6,
                   help='continuous steering time before the rate check, s')
    p.add_argument('--pulse-init', type=float, default=0.15,
                   help='first reverse pulse, s (0.5 s rolled 1.37 m on 2026-10-31)')
    p.add_argument('--pulse-min', type=float, default=0.08)
    p.add_argument('--pulse-max', type=float, default=0.40)
    p.add_argument('--wheel-trim', type=float, default=4.5,
                   help='AS5600 reading at which the wheel is truly straight, deg (AGV curves '
                        '~4-5 deg/m at a reading of 0)')
    p.add_argument('--reverse-lin', type=float, default=-0.5)
    p.add_argument('--rear-stop', type=float, default=0.35,
                   help='halt if a non-drum return is this close behind (corridor), m')
    p.add_argument('--rear-half-width', type=float, default=0.55)
    p.add_argument('--side-clear', type=float, default=0.30,
                   help='halt if the front lidar sees anything this close (body swing), m')
    p.add_argument('--front-ignore', type=float, default=0.20,
                   help='front lidar returns closer than this are the AGV itself, m')
    p.add_argument('--max-steps', type=int, default=40)
    p.add_argument('--grip-s', type=float, default=9.0, help='close command time, s')
    p.add_argument('--hold-tol', type=float, default=0.05,
                   help='drum may shift this much while the jaws close, m')
    p.add_argument('--forward', type=float, default=4.0, help='drive forward after the grip, m (0 = skip)')
    p.add_argument('--watch-tol', type=float, default=0.10,
                   help='forward drive: drum further than this from where it was gripped -> E-stop')
    p.add_argument('--gpiochip', type=int, default=-1)
    p.add_argument('--yes', action='store_true')
    p.add_argument('--dry-run', action='store_true')
    return p


def main():
    a = build_parser().parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String, Bool
    from agv_roam import steer_cmd, scan_xy

    class Pickup(Node):
        def __init__(self):
            super().__init__('agv_drum_pickup')
            self.lock = threading.Lock()
            self.rear = None
            self.rear_t = 0.0
            self.front = None
            self.front_t = 0.0
            self.st = {}
            self.st_t = 0.0
            self.create_subscription(LaserScan, '/scan_rear', self.on_rear, qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan', self.on_front, qos_profile_sensor_data)
            self.create_subscription(String, '/agv/status', self.on_status, 10)
            self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
            self.grip_pub = self.create_publisher(String, '/agv/gripper_cmd', 10)
            self.estop_pub = self.create_publisher(Bool, '/agv/estop', 10)

        def on_rear(self, m):
            x, y = rear_points(m.ranges, m.angle_min, m.angle_increment, a.rear_yaw_deg)
            with self.lock:
                self.rear, self.rear_t = (x, y), time.monotonic()

        def on_front(self, m):
            # ahead of and beside the front lidar only: behind it is the AGV's own body
            x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0,
                           max(m.range_min, a.front_ignore), m.range_max)
            # x > 0: the AGV's own structure sits right beside the lidar (raw +80 deg at
            # 0.21-0.25 m and 0.44 m, measured 2026-11-06) and tripped side-clear at x ~ -0.08
            keep = x > 0.0
            with self.lock:
                self.front = float(np.min(np.hypot(x[keep], y[keep]))) if keep.any() else 99.0
                self.front_t = time.monotonic()

        def on_status(self, m):
            try:
                s = json.loads(m.data)
            except Exception:
                return
            with self.lock:
                self.st, self.st_t = s, time.monotonic()

        def cmd(self, lin, ang=0.0):
            t = Twist()
            if not a.dry_run:
                t.linear.x, t.angular.z = float(lin), float(ang)
            self.pub.publish(t)

        def grip(self, what):
            if not a.dry_run:
                self.grip_pub.publish(String(data=what))

    class Halt(Exception):
        pass

    rclpy.init()
    node = Pickup()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_stop = threading.Event()

    def spin():
        while not spin_stop.is_set() and rclpy.ok():
            ex.spin_once(timeout_sec=0.05)
    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()
    log = node.get_logger()

    h = None
    hc = None
    if not a.dry_run:
        import lgpio
        from hall_odometry import HALL_A, HALL_B, HALL_C, HallCounterBC, find_header_chip
        chip = a.gpiochip if a.gpiochip >= 0 else find_header_chip()
        h = lgpio.gpiochip_open(chip)
        hc = HallCounterBC(h, [HALL_A, HALL_B, HALL_C])

    def hall():
        return hc.snapshot()[0] if hc is not None else 0

    def snap():
        with node.lock:
            return node.rear, node.rear_t, node.front, node.front_t, dict(node.st), node.st_t

    def guard(moving):
        rear, rt, front, ft, st, stt = snap()
        now = time.monotonic()
        if now - rt > 0.6:
            raise Halt('rear scan stale')
        if now - stt > 0.6:
            raise Halt('bridge status stale')
        if st.get('estopped'):
            raise Halt('bridge is E-stopped')
        if st.get('steer_fault'):
            raise Halt(f"steering fault: {st.get('steer_fault')}")
        if moving:
            if now - ft > 0.6:
                raise Halt('front scan stale')
            if front is not None and front < a.side_clear:
                raise Halt(f'front lidar: something {front:.2f} m from the AGV')
        return rear, st

    def wait(seconds, lin=0.0, ang=0.0, moving=False, check=None):
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            guard(moving)
            if check is not None:
                check()
            node.cmd(lin, ang)
            time.sleep(0.05)

    def measure(near=None, n=6):
        """Median drum centre in the rear-lidar frame from n fresh scans."""
        got, t_last, t0 = [], 0.0, time.monotonic()
        while len(got) < n and time.monotonic() - t0 < 4.0:
            node.cmd(0.0)
            rear, rt, *_ = snap()
            if rear is not None and rt != t_last:
                t_last = rt
                d = find_drum(rear[0], rear[1], a.drum_dia, a.dia_tol, near,
                              side=None if near is not None else
                              (a.lidar_left - a.search_side, a.lidar_left + a.search_side))
                if d is not None:
                    got.append(d)
            time.sleep(0.03)
        if len(got) < max(3, n // 2):
            raise Halt(f'drum not found ({len(got)} of {n} scans)' + ('' if near is None else
                       f' near {near[0]:.2f} m behind, {near[1]:+.2f} m right'))
        g = np.array([d[:4] for d in got])
        cx, cy, dia, rms = np.median(g, axis=0)
        if np.ptp(g[:, 0]) > 0.03 or np.ptp(g[:, 1]) > 0.03:
            raise Halt(f'drum position unsteady over {len(got)} scans (spread '
                       f'{np.ptp(g[:, 0]):.3f} / {np.ptp(g[:, 1]):.3f} m)')
        return float(cx), float(cy), float(dia), float(rms)

    def rear_obstacle(rear, drum):
        """Nearest non-drum return in the corridor behind (rear-lidar frame)."""
        x, y = rear
        keep = (x > 0.0) & (np.abs(y - a.lidar_left) < a.rear_half_width)
        if drum is not None:
            keep &= np.hypot(x - drum[0], y - drum[1]) > a.drum_dia / 2 + 0.10
        return float(np.min(x[keep])) if keep.any() else None

    def settle(check=None):
        """Wait until the wheels have stopped (halls still 0.5 s), at least 1.5 s."""
        t0 = time.monotonic()
        last, since = hall(), time.monotonic()
        while True:
            wait(0.05, check=check)
            now = time.monotonic()
            c = hall()
            if c != last:
                last, since = c, now
            if now - t0 >= 1.5 and now - since >= 0.5:
                return
            if now - t0 > 8.0:
                raise Halt('still rolling 8 s after the stop')

    def steer_to(target):
        """Turn the wheel standing still."""
        t0 = time.monotonic()
        holding = False
        _, st = guard(False)
        start = st.get('steer_angle_deg')
        drive_dir = [0.0, t0, start]        # current motor direction, since, angle then
        while True:
            _, st = guard(False)
            deg = st.get('steer_angle_deg')
            if deg is None or abs(deg) > 60:
                raise Halt(f'wheel angle {deg} — re-home')
            ang, holding = steer_cmd(target, deg, st.get('steer_rate_dps') or 0.0, holding,
                                     a.steer_tol, a.steer_tol + 2.0)
            if ang == 0.0 and abs(deg - target) <= a.steer_tol + 1.0:
                node.cmd(0.0)
                return deg
            if time.monotonic() - t0 > 1.5 and abs(deg - start) < 1.0 and ang != 0.0:
                raise Halt(f'wheel not moving standing: {deg:+.1f}, wanted {target:+.0f}')
            # AS5600 sanity: standing on the floor the wheel turns ~12-13 deg/s. A
            # reading that barely moves while the motor has run continuously means
            # the sensor is not following the wheel (2026-10-31: a slipping coupling
            # let the wheel swing to ~90 deg while it read ~20).
            if ang != 0.0 and ang == drive_dir[0]:
                if time.monotonic() - drive_dir[1] > a.rate_check_s:
                    rate = (deg - drive_dir[2]) / (time.monotonic() - drive_dir[1])
                    if abs(rate) < a.min_steer_rate:
                        node.cmd(0.0)
                        raise Halt(f'wheel reading moves only {abs(rate):.0f} deg/s while '
                                   f'steering (expect ~12): AS5600 not following the wheel? '
                                   f'Reads {deg:+.1f} — check the wheel by eye')
            else:
                drive_dir[:] = [ang, time.monotonic(), deg]
            if time.monotonic() - t0 > 6.0:
                raise Halt(f'wheel {deg:+.1f}, wanted {target:+.0f} after 6 s')
            node.cmd(0.0, ang)
            time.sleep(0.05)

    result = 'shutdown'
    try:
        # ---------- 1 inputs ----------
        t0 = time.monotonic()
        while True:
            rear, rt, front, ft, st, stt = snap()
            now = time.monotonic()
            missing = [n for n, ok in (('/scan_rear', now - rt < 0.6), ('/scan', now - ft < 0.6),
                                       ('/agv/status', now - stt < 0.6)) if not ok]
            if not missing:
                break
            if now - t0 > 20:
                raise Halt('missing: ' + ', '.join(missing))
            log.warn('waiting for: ' + ', '.join(missing), throttle_duration_sec=2.0)
            node.cmd(0.0)
            time.sleep(0.1)

        # ---------- 2 find the drum ----------
        cx, cy, dia, rms = measure(n=10)
        log.info(f'DRUM {cx:.3f} m behind the rear lidar, {cy:+.3f} m right of it = '
                 f'{cy - a.lidar_left:+.3f} m right of the AGV centreline | diameter '
                 f'{dia:.3f} m ({dia / 0.0254:.1f} in), fit rms {rms * 1000:.1f} mm')
        log.info(f"gripper: {st.get('grip')} (must be fully OPEN) | wheel "
                 f"{st.get('steer_angle_deg'):+.1f} deg | relay {st.get('direction')}")

        # dry run: simulate the whole approach with ideal kinematics
        pose, drum_w = (0.0, 0.0, 0.0), None
        xd, yd = cx - a.axle_behind_lidar, cy - a.lidar_left
        drum_w = (-xd, -yd)
        log.info(f'plan (ideal kinematics) to drum centre {a.grip_back:.3f} m behind the lidar, '
                 f'{a.grip_left:.3f} m left, +-{a.tol_y * 1000:.0f} mm:')
        for i in range(a.max_steps):
            xb, yb = drum_in_axle_frame(pose, drum_w)
            p = plan_step(xb, yb, a)
            if p['state'] != 'move':
                log.info(f"  -> {p['state']}  rem {p['rem_m']:+.3f} m  ey {p['ey_m'] * 1000:+.0f} mm")
                break
            log.info(f"  step {i + 1:2d}: wheel {p['delta_deg']:+3.0f} deg, reverse {p['step_m']:.2f} m"
                     f"  (rem {p['rem_m']:.2f} m, ey {p['ey_m'] * 1000:+.0f} mm)")
            pose = reverse_kinematics(pose, p['delta_deg'], p['step_m'])
        else:
            log.warn('  plan did not converge in --max-steps')
        if a.dry_run:
            raise Halt('dry run — drum found, plan printed, no motion')
        if st.get('grip') != 'stop':
            raise Halt(f"gripper actuator is running ({st.get('grip')}) — wait for it to stop")
        if a.wheel_max <= 0.0:
            ey0 = cy - a.lidar_left + a.grip_left
            if abs(ey0) > a.tol_y:
                raise Halt(f'straight-only (--wheel-max 0) but the drum is {ey0 * 1000:+.0f} mm '
                           f'sideways of the open gap (+ = to the AGV right), allowed '
                           f'+-{a.tol_y * 1000:.0f} — line it up first')
        if not a.yes and input('Area behind clear, gripper OPEN, E-stop in reach? (yes/no): '
                               ).strip().lower() != 'yes':
            raise Halt('aborted by operator')

        # ---------- 3 approach ----------
        pulse = a.pulse_init
        near = (cx, cy)
        for step_i in range(1, a.max_steps + 1):
            cx, cy, dia, rms = measure(near)
            near = (cx, cy)
            p = plan_step(cx - a.axle_behind_lidar, cy - a.lidar_left, a)
            log.info(f"STEP {step_i}: drum {cx:.3f} m behind, {cy:+.3f} m right (dia {dia:.3f}) | "
                     f"rem {p['rem_m']:+.3f} m, ey {p['ey_m'] * 1000:+.0f} mm -> {p['state']}"
                     + (f", wheel {p['delta_deg']:+.0f}, reverse {p['step_m']:.2f} m"
                        if p['state'] == 'move' else ''))
            if p['state'] == 'grip':
                break
            if p['state'] == 'miss':
                raise Halt(f"would miss the jaws: {p['ey_m'] * 1000:+.0f} mm sideways with only "
                           f"{p['rem_m']:.2f} m left — pull forward ~1 m and run again")
            steer_to(p['delta_deg'] + a.wheel_trim)
            _, st = guard(False)
            if st.get('direction') != 'reverse':
                log.info('relay prime: reverse pulse + idle')
                wait(PRIME_S, a.reverse_lin, moving=True)
                wait(PRIME_PAUSE_S)
                settle()
                continue                      # re-measure: the prime may have moved it
            # reverse pulse. The drum is TRACKED scan by scan through the pulse AND
            # the coast after it (2026-10-31: a 0.5 s pulse rolled 1.37 m, which
            # carried the drum out of a fixed gate and silently disarmed the
            # overrun check).
            x_stop = a.grip_back - a.overrun
            c0 = hall()
            t_p = max(a.pulse_min, min(a.pulse_max, pulse))
            t_start = time.monotonic()
            track = {'pos': near, 'seen': time.monotonic(), 'scan_t': 0.0, 'low': c0}
            too_far = 2.0 * p['step_m'] + 0.15

            def check():
                rear, rt, *_ = snap()
                now = time.monotonic()
                if rt != track['scan_t']:
                    track['scan_t'] = rt
                    d = find_drum(rear[0], rear[1], a.drum_dia, a.dia_tol, track['pos'], gate=0.3)
                    if d is not None:
                        track['pos'], track['seen'] = (d[0], d[1]), now
                        if d[0] < x_stop:
                            raise Halt(f'overrun: drum centre {d[0]:.3f} m behind the lidar')
                    ob = rear_obstacle(rear, track['pos'])
                    if ob is not None and ob < a.rear_stop:
                        raise Halt(f'something other than the drum {ob:.2f} m behind')
                if now - track['seen'] > 0.5:
                    raise Halt('lost the drum for 0.5 s while moving')
                c = hall()
                track['low'] = min(track['low'], c)
                if c - track['low'] > 8:
                    raise Halt(f'wheels turned FORWARD {(c - track["low"]) * HALL_M_PER_COUNT:.2f} m '
                               f'during a reverse step (halls {c0} -> {c})')
                if (c0 - c) * HALL_M_PER_COUNT > too_far:
                    raise Halt(f'pulse ran away: {(c0 - c) * HALL_M_PER_COUNT:.2f} m for a planned '
                               f"{p['step_m']:.2f} m")
            wait(t_p, a.reverse_lin, moving=True, check=check)
            node.cmd(0.0)
            settle(check=check)
            moved_h = (c0 - hall()) * HALL_M_PER_COUNT
            cx2, cy2, _, _ = measure(track['pos'])
            near = (cx2, cy2)
            moved_l = cx - cx2
            log.info(f'  pulse {t_p:.2f} s: reversed {moved_l:.3f} m (lidar) / {moved_h:.3f} m '
                     f'(halls {c0} -> {hall()}), {time.monotonic() - t_start:.1f} s incl. settle')
            if moved_l < 0.01 and moved_h < 0.01:
                if t_p >= a.pulse_max:
                    raise Halt('reverse pulse at maximum length did not move the AGV')
                pulse = min(a.pulse_max, t_p * 1.4)
                continue
            pulse = t_p * p['step_m'] / max(moved_l, 0.01)
        else:
            raise Halt(f'not at the grip point after {a.max_steps} steps')

        # ---------- 4 grip ----------
        held_before = (cx, cy)
        log.info('GRIP: closing')
        node.grip('close')
        t_g = time.monotonic()
        while time.monotonic() - t_g < a.grip_s:
            _, st = guard(False)
            node.cmd(0.0)
            if time.monotonic() - t_g > 1.0 and st.get('grip') == 'stop':
                break                         # bridge auto-stop / limit reached
            time.sleep(0.05)
        node.grip('stop')
        time.sleep(0.5)
        cx, cy, dia, _ = measure(near)
        shift = math.hypot(cx - held_before[0], cy - held_before[1])
        log.info(f'gripped: drum {cx:.3f} m behind, {cy:+.3f} m right (moved {shift * 1000:.0f} mm '
                 f'while closing, {time.monotonic() - t_g:.1f} s)')
        if shift > a.hold_tol:
            raise Halt(f'drum moved {shift * 1000:.0f} mm while closing — check the grip by eye')
        held = (cx, cy)

        if a.forward <= 0:
            result = 'DONE — drum gripped (no forward drive asked)'
            raise Halt(result)

        # ---------- 5 forward ----------
        log.info('relay prime: forward pulse + idle')
        wait(PRIME_S, 0.5, moving=True)
        wait(PRIME_PAUSE_S)
        node.cmd(0.0)
        if hc is not None:
            hc.cancel()
            lgpio.gpiochip_close(h)
            h = hc = None
        stop_watch = threading.Event()
        lost = []

        def watcher():
            bad_since = None
            while not stop_watch.is_set():
                rear, rt, *_ = snap()
                d = find_drum(rear[0], rear[1], a.drum_dia, a.dia_tol, held, gate=0.4) if rear else None
                off = None if d is None else math.hypot(d[0] - held[0], d[1] - held[1])
                if off is None or off > a.watch_tol:
                    bad_since = bad_since or time.monotonic()
                    if time.monotonic() - bad_since > 0.5:
                        node.estop_pub.publish(Bool(data=True))
                        lost.append('drum lost' if off is None else f'drum {off:.2f} m from the grip')
                        return
                else:
                    bad_since = None
                time.sleep(0.05)
        threading.Thread(target=watcher, daemon=True).start()
        here = os.path.dirname(os.path.abspath(__file__))
        cmd = [sys.executable, os.path.join(here, 'agv_drive_distance.py'), '--distance',
               f'{a.forward:g}', '--ignore-closer-than', f'{a.front_ignore:g}', '--yes']
        log.info('FORWARD: ' + ' '.join(cmd[1:]))
        rc = subprocess.call(cmd)
        stop_watch.set()
        if lost:
            raise Halt(f'E-STOP sent during the forward drive: {lost[0]}')
        result = f'DONE — drum gripped and carried forward (agv_drive_distance exit {rc})'
    except Halt as e:
        result = str(e)
    except KeyboardInterrupt:
        result = 'user abort'
    finally:
        for _ in range(10):
            node.cmd(0.0)
            time.sleep(0.03)
        if hc is not None:
            hc.cancel()
            lgpio.gpiochip_close(h)
        print('\n' + '=' * 70)
        print(f'RESULT: {result}')
        print('=' * 70, flush=True)
        spin_stop.set()
        spin_thread.join(timeout=1.0)
        try:
            ex.remove_node(node)
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
