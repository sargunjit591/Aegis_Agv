#!/usr/bin/env python3
"""
============================================================
PROJECT AEGIS — ROAM (lidar wander, reverses to make room)
============================================================
Wanders the room: cruises forward and steers away from whatever is
ahead. Whenever it cannot go forward any more — something inside
the stop distance, or the drive is commanded and the AGV is not
moving — it straightens the wheel, backs up to make room, turns
the wheel to one side and goes forward again; the next attempt
tries the other side. If it cannot back up either (not moving in
reverse = something behind), it goes forward a little on the new
wheel angle with a shorter stop distance, and so on.

  !! THE REVERSE IS BLIND !!
  Reverse is verified on hardware (2026-10-03): the bridge's fixed
  1.28 V reverse moves the AGV backwards with the wheel straight.
  The lidar's rear arc is filled by the AGV's own structure, so
  nothing sees behind. It reverses from a standing start and the
  only thing that ends a reverse early is the AGV not moving
  (judged from the front half of the scan) — it CAN touch whatever
  is behind it. Operator's decision, 2026-10-03. Keep people out
  from behind it.

SENSOR SPLIT
  obstacles, front half  raw /scan, as x/y points in the body frame
  motion (moving or not) front half of /scan, compared over time
  wheel angle            AS5600 via /agv/status
  wheel motion           drive-motor halls (hall_odometry.HallCounterBC,
                         B/C only, 0.0096315 m/count, calibrated
                         2026-10-03, HAND-PUSHED): signed distance.
                         Hall A drops pulses under motor power, so it
                         is not used for the count. Used IN ADDITION to
                         the scan for stall and wrong-direction; the scan
                         checks are unchanged. --halls log = report only.

  No SLAM, no TF, no IMU needed.

STATES
  WAIT     until scan and status (and camera, if on) are fresh
  CRUISE   forward; wheel to 0 or +/-lock depending on what is ahead
  BLOCKED  zero command; back to CRUISE once the path has been clear
           for --resume-s, else ALIGN + REVERSE after --reverse-after
  ALIGN    standing still, wheel to 0 (also at start if it is off-centre)
  REVERSE  straight back, timed
  TURN     standing still, wheel to lock on the chosen side

SAFETY
  * stop corridor (vehicle width, --stop-distance long) checked every
    tick; the turn-side front quadrant is checked while steering
  * forward stall: commanded forward for --stall-s with the scan not
    changing -> stop the throttle and treat it as blocked
  * reverse: wheel straight, timed (--reverse-s), ends early if the
    scan is not changing (something behind), limited attempts in a
    row; halts if the range ahead SHRINKS on two scans in a row,
    measured against the nearest reading of the last 1.5 s (relay
    did not switch)
  * reverse PRIME: the drive controller ignores a reverse command
    given in the same instant the direction relay switches (measured
    2026-10-03: 5 of 5 such reverses did not move, 2 of 2 with the
    relay already in reverse did). If the bridge is not already in
    reverse, a short reverse pulse switches the relay, then it waits
    at idle before the timed reverse
  * the shorter --escape-stop distance applies only to the forward
    leg after a reverse that could not move
  * halls (--halls on): forward or reverse commanded and the wheel
    not turning -> stalled (same handling as the scan stall); wheel
    turning FORWARD during a reverse, or BACKWARD during a forward leg,
    by more than HALL_WRONG_M -> halt
  * halts if scan or bridge status (or camera, if on) goes stale
  * halts on bridge steer_fault / E-stop / wheel angle out of range
  * halts if the bridge targets more than its fixed drive voltage
    (bridge started with fixed_speed:=false -> --speed would be 2.5 V)
  * halts if the wheel does not move when steered (no 24 V, driver fault)
  * hard --max-run time limit
  * Ctrl+C stops; if this node dies the bridge watchdog stops the AGV
    within 0.5 s

PREREQUISITES (all running)
  sllidar_ros2, agv_motor_bridge.py (defaults = fixed-speed; NOT
  fixed_speed:=false). depthai_ros_driver (RGBD) only with
  --camera required.

USAGE
  python3 agv_roam.py --dry-run
  python3 agv_roam.py --max-run 300
  python3 agv_roam.py --camera required   # lidar + OAK-D depth
  python3 agv_roam.py --reverse-s 0       # forward only, never reverses
============================================================
"""

import argparse
import json
import math
import signal
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String

STEER_LEAD_S = 0.12         # same look-ahead the bridge uses at its limits
OAK_FX_PER_WIDTH = 909.708 / 1280.0   # RGB-aligned depth intrinsics
REVERSE_MIN_GAIN_M = 0.05   # range ahead shrinking this much in reverse = going forward
MOVE_MIN_M = 0.04           # front-scan change below this over the window = not moving
REVERSE_BAD_SCANS = 2       # ... on this many scans in a row
FRONT_HIST_S = 1.5          # reverse baseline = nearest range ahead over this long
PRIME_S = 0.5               # reverse pulse that switches the direction relay ...
PRIME_PAUSE_S = 2.5         # ... then idle this long (outlasts the 2 s brake pulse)
TURN_SETTLE_S = 2.2         # stand still this long after reversing (outlasts the 2 s brake pulse)
TURN_MAX_S = 4.0            # matches the bridge's steer_max_run_s backstop
ESCAPE_RESET_S = 5.0        # a forward leg this long counts as progress
START_ALIGN_DEG = 15.0      # wheel further off-centre than this at start: straighten first
STEER_DEAD_S = 1.5          # commanded this long (wheel does ~100 deg/s) ...
STEER_DEAD_DEG = 3.0        # ... and moved less than this = steering is dead
OVERDRIVE_MARGIN_V = 0.05   # bridge target above its fixed drive voltage by this
HALL_M_PER_COUNT = 0.0096315    # halls B/C quadrature: 0.006421 m x 6/4 (hall_odometry.py)
HALL_WRONG_M = 0.15         # wheel travel against the commanded direction = halt


# ---------------- pure logic (tested in tests/test_roam_logic.py) ----------------
def scan_xy(ranges, angle_min, angle_inc, forward_bearing_deg, lo, hi):
    """Valid returns as body-frame points: x forward, y left (metres)."""
    r = np.asarray(ranges, dtype=np.float32)
    ang = angle_min + np.arange(r.size) * angle_inc - math.radians(forward_bearing_deg)
    ok = np.isfinite(r) & (r >= lo) & (r <= hi)
    return r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])


def corridor_min(x, y, half_width, noise_reject=2):
    """Nearest point straight ahead inside the vehicle-width corridor.
    k-th smallest, so one noisy return cannot trigger a stop.
    None = nothing in the corridor."""
    d = x[(x > 0.0) & (np.abs(y) < half_width)]
    if d.size == 0:
        return None
    d = np.sort(d)
    return float(d[min(noise_reject, d.size - 1)])


def side_min(x, y, side, noise_reject=2):
    """Nearest return in the front quadrant on one side (+1 left, -1 right),
    bearings 10..80 deg. This is where the nose sweeps on an arc."""
    r = np.hypot(x, y)
    b = np.degrees(np.arctan2(y, x)) * side
    r = r[(b > 10.0) & (b < 80.0)]
    if r.size == 0:
        return None
    r = np.sort(r)
    return float(r[min(noise_reject, r.size - 1)])


def side_space(x, y, side, clip=4.0):
    """Mean clipped range over the front quadrant on one side — how open it is."""
    r = np.hypot(x, y)
    b = np.degrees(np.arctan2(y, x)) * side
    r = r[(b > 10.0) & (b < 90.0)]
    return float(np.minimum(r, clip).mean()) if r.size else 0.0


def front_profile(x, y, bin_deg=2.0, max_range=10.0):
    """Nearest range per bearing bin over the front half (+/-90 deg), NaN where
    empty. The rear half is the AGV's own structure and never changes; ranges
    past max_range are too noisy on the C1 to judge motion from."""
    r = np.hypot(x, y)
    b = np.degrees(np.arctan2(y, x))
    n = int(180.0 / bin_deg)
    prof = np.full(n, np.nan, dtype=np.float32)
    ok = (np.abs(b) < 90.0) & (r <= max_range)
    idx = np.clip(((b[ok] + 90.0) / bin_deg).astype(int), 0, n - 1)
    np.fmin.at(prof, idx, r[ok].astype(np.float32))
    return prof


def profile_shift(p0, p1, min_bins=15):
    """Median range change between two front profiles (m). Small = the AGV
    has not moved. None = too few bins in common to tell."""
    ok = np.isfinite(p0) & np.isfinite(p1)
    if int(ok.sum()) < min_bins:
        return None
    return float(np.median(np.abs(p1[ok] - p0[ok])))


def depth_front(depth_mm, half_width, row_lo=0.25, row_hi=0.90, step=8, kth=150):
    """Nearest thing in the vehicle-width corridor as the camera sees it.
    Rows below row_hi are the floor (measured: floor enters the corridor
    at row 0.90, 4.9 m out). kth is in subsampled pixels: 150 is about a
    13 cm square at 1.2 m. Anything smaller is left to the lidar — the
    stereo throws false ~0.7 m blobs of ~30 samples on ribbed/striped
    surfaces (measured), and kth=150 rejects all of them.
    Returns (distance_m or None, valid_fraction)."""
    h, w = depth_mm.shape
    z = depth_mm[int(h * row_lo):int(h * row_hi):step, ::step].astype(np.float32) / 1000.0
    u = np.arange(0, w, step, dtype=np.float32)
    y = (u - w / 2.0) / (OAK_FX_PER_WIDTH * w) * z
    valid = (z > 0.35) & (z < 8.0)
    zc = z[valid & (np.abs(y) < half_width)]
    frac = float(valid.mean()) if valid.size else 0.0
    if zc.size <= kth:
        return None, frac
    return float(np.partition(zc, kth)[kth]), frac


def steer_cmd(target, deg, rate_dps, holding, tol, rearm):
    """Bang-bang wheel-angle control with look-ahead and hysteresis.
    Returns (angular.z in {-1, 0, +1}, holding). + = left."""
    if holding and abs(target - deg) <= rearm:
        return 0.0, True
    err = target - (deg + rate_dps * STEER_LEAD_S)
    if abs(err) <= tol:
        return 0.0, True
    return (1.0 if err > 0 else -1.0), False


def escape_side(freer, last, escapes):
    """Side to try after backing up (+1 left, -1 right): the more open one
    first, then the opposite of whatever was tried last."""
    return -last if escapes > 0 and last else freer


def travel_over(hist, now, window):
    """Signed wheel travel (m) over the last `window` s from a history of
    (time, distance). None = no sample that old yet."""
    old = None
    for t, d in hist:
        if t <= now - window:
            old = d
        else:
            break
    if old is None:
        return None
    return hist[-1][1] - old


def overdriven(target_v, v_fwd, v_rev):
    """True if the bridge is targeting more than its fixed drive voltage —
    it is in proportional mode and linear.x is being scaled to volts."""
    if target_v is None or v_fwd is None or v_rev is None:
        return False
    return target_v > max(v_fwd, v_rev) + OVERDRIVE_MARGIN_V


# ---------------- node ----------------
class Roam(Node):

    def __init__(self, a):
        super().__init__('agv_roam')
        self.a = a
        self.state = 'WAIT'
        self.result = None
        self.t_state = time.monotonic()
        self.t_start = None

        self.xy = None
        self.scan_t = 0.0
        self.prof_t = 0.0           # scan time of the newest stored profile
        self.profiles = deque()     # (time, front profile), last few seconds
        self.fronts = deque()       # (time, range ahead), last FRONT_HIST_S
        self.cam = None             # median of the last 3 frames, or None
        self.cam_hist = deque(maxlen=3)
        self.cam_t = 0.0
        self.steer_deg = None
        self.steer_rate = 0.0
        self.steer_fault = None
        self.estopped = False
        self.direction = None       # bridge direction relay state
        self.target_v = self.v_fwd = self.v_rev = None
        self.status_t = 0.0

        self.turn = 0.0             # latched avoid direction: +1 left, -1 right
        self.target = 0.0           # wheel target, deg
        self.holding = False
        self.steer_ang = 0.0        # last steering command sent
        self.steer_since = 0.0      # when it began ...
        self.steer_from = 0.0       # ... and the wheel angle then
        self.clear_since = None
        self.n_stops = 0
        self.n_stalls = 0

        self.after_align = 'CRUISE' # state that follows ALIGN
        self.fwd_stalled = False    # blocked because forward drive did not move it
        self.squeezed = False       # last reverse could not move: something behind
        self.rev_front0 = None      # nearest lidar range ahead just before the reverse
        self.rev_bad = 0            # scans in a row with the range ahead shrunk
        self.rev_prime = False      # relay still has to be switched to reverse
        self.escapes = 0            # reverse attempts since the last real progress
        self.last_side = 0.0        # side tried on the last attempt
        self.n_reverses = 0

        self.hall = None            # HallCounter, or None with --halls off
        self.hall_act = a.halls == 'on'   # halls may stall / halt (else report only)
        self.hall_chip = None
        self.hall_hist = deque()    # (time, signed wheel distance m), last 6 s
        self.hall_d = 0.0           # signed wheel distance since start, m
        self.hall_d0 = 0.0          # ... when the current CRUISE / REVERSE began
        self.dist_fwd = 0.0
        self.dist_rev = 0.0
        self.v_peak = 0.0
        if a.halls != 'off':
            import lgpio
            from hall_odometry import HallCounterBC, find_header_chip
            self.hall_chip = lgpio.gpiochip_open(find_header_chip())
            self.hall = HallCounterBC(self.hall_chip, [17, 27, 22])
            if a.hall_log:
                self.hall.log = []

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos)
        self.create_subscription(String, '/agv/status', self.on_status, 10)
        if a.camera != 'off':
            cam_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 history=HistoryPolicy.KEEP_LAST)
            self.create_subscription(Image, a.depth_topic, self.on_depth, cam_qos)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(1.0 / 20.0, self.tick)

    # ================= inputs =================
    def on_scan(self, msg):
        self.xy = scan_xy(msg.ranges, msg.angle_min, msg.angle_increment,
                          self.a.forward_bearing,
                          max(msg.range_min, self.a.ignore_closer_than),
                          msg.range_max)
        self.scan_t = time.monotonic()

    def on_status(self, msg):
        try:
            s = json.loads(msg.data)
        except Exception:
            return
        self.steer_deg = s.get('steer_angle_deg')
        self.steer_rate = s.get('steer_rate_dps') or 0.0
        self.steer_fault = s.get('steer_fault')
        self.estopped = bool(s.get('estopped'))
        self.direction = s.get('direction')
        self.target_v = s.get('target_v')
        self.v_fwd = s.get('drive_v_forward')
        self.v_rev = s.get('drive_v_reverse')
        self.status_t = time.monotonic()

    def on_depth(self, msg):
        if msg.encoding not in ('16UC1', 'mono16'):
            self.get_logger().error(f'depth encoding {msg.encoding!r}, need 16UC1',
                                    throttle_duration_sec=5.0)
            return
        d = np.frombuffer(msg.data, dtype=np.uint16).reshape(
            msg.height, msg.step // 2)[:, :msg.width]
        # median of 3 frames: one bad stereo frame cannot stop the AGV
        self.cam_hist.append(depth_front(d, self.a.half_width)[0] or 99.0)
        m = float(np.median(self.cam_hist))
        self.cam = m if m < 99.0 else None
        self.cam_t = time.monotonic()

    # ================= output =================
    def drive(self, lin, ang=0.0):
        m = Twist()
        if not self.a.dry_run:
            m.linear.x = float(lin)
            m.angular.z = float(ang)
        self.pub.publish(m)

    def halt(self, result):
        if self.result is None:
            self.result = result
            self.get_logger().warn(f'HALT: {result}')
        self.state = 'DONE'
        for _ in range(6):
            self.drive(0.0, 0.0)
            time.sleep(0.02)

    def goto(self, state):
        self.state = state
        self.t_state = time.monotonic()
        self.holding = False
        self.clear_since = None
        self.hall_d0 = self.hall_d
        self.get_logger().info(f'--> {state}')

    def steer(self, target):
        """angular.z that moves the wheel toward target (deg)."""
        if target != self.target:
            self.target = target
            self.holding = False
        ang, self.holding = steer_cmd(target, self.steer_deg, self.steer_rate,
                                      self.holding, self.a.steer_tol_deg,
                                      self.a.steer_rearm_deg)
        if ang == 0.0 or ang != self.steer_ang:
            self.steer_since = time.monotonic()
            self.steer_from = self.steer_deg
        self.steer_ang = ang
        return ang

    def freer_side(self, x, y):
        return 1.0 if side_space(x, y, +1.0) >= side_space(x, y, -1.0) else -1.0

    def shift_over(self, now, window):
        """How much the front scan changed over the last `window` s (m).
        None = no profile that old yet, or too little in view to tell."""
        old = None
        for t, p in self.profiles:
            if t <= now - window:
                old = p
            else:
                break
        if old is None:
            return None
        return profile_shift(old, self.profiles[-1][1])

    def hall_update(self, now):
        """Sample the hall counter: distance, per-direction totals, peak speed."""
        d = self.hall.snapshot()[0] * self.a.m_per_count
        step = d - self.hall_d
        if step > 0:
            self.dist_fwd += step
        else:
            self.dist_rev -= step
        self.hall_d = d
        self.hall_hist.append((now, d))
        while self.hall_hist and self.hall_hist[0][0] < now - 6.0:
            self.hall_hist.popleft()
        v = travel_over(self.hall_hist, now, 0.5)
        if v is not None:
            self.v_peak = max(self.v_peak, abs(v) / 0.5)

    def hall_stalled(self, now, window):
        """True if the wheel turned less than MOVE_MIN_M over `window` s."""
        if self.hall is None or not self.hall_act:
            return False
        moved = travel_over(self.hall_hist, now, window)
        return moved is not None and abs(moved) < MOVE_MIN_M

    def hall_close(self):
        if self.hall is None:
            return
        self.hall.cancel()
        try:
            import lgpio
            lgpio.gpiochip_close(self.hall_chip)
        except Exception:
            pass

    # ================= loop =================
    def tick(self):
        if self.state == 'DONE':
            self.drive(0.0, 0.0)
            return

        a = self.a
        now = time.monotonic()
        cam_on = a.camera != 'off'
        if self.hall is not None:
            self.hall_update(now)

        # ---------- wait for every source ----------
        if self.state == 'WAIT':
            self.drive(0.0, 0.0)
            missing = []
            if now - self.scan_t > 0.5:
                missing.append('/scan (sllidar_ros2)')
            if now - self.status_t > 0.5 or self.steer_deg is None:
                missing.append('/agv/status steering angle (agv_motor_bridge.py)')
            if cam_on and now - self.cam_t > a.cam_stale_s:
                missing.append(f'{a.depth_topic} (depthai_ros_driver)')
            if missing:
                self.get_logger().warn('waiting for: ' + ', '.join(missing),
                                       throttle_duration_sec=2.0)
                if now - self.t_state > 30.0:
                    self.halt('missing: ' + ', '.join(missing))
                return
            self.t_start = now
            if abs(self.steer_deg) > START_ALIGN_DEG and not a.dry_run:
                self.get_logger().info(
                    f'wheel is at {self.steer_deg:+.1f} deg — straightening first')
                self.after_align = 'CRUISE'
                self.goto('ALIGN')
            else:
                self.goto('CRUISE')
            return

        # ---------- guards, every tick, every state ----------
        if now - self.t_start > a.max_run:
            self.halt(f'time limit {a.max_run:.0f} s'); return
        if now - self.scan_t > 0.5:
            self.halt('scan stale'); return
        if now - self.status_t > 0.5:
            self.halt('bridge status stale'); return
        if self.estopped:
            self.halt('bridge is E-stopped'); return
        if self.steer_fault:
            self.halt(f'steering fault: {self.steer_fault}'); return
        if overdriven(self.target_v, self.v_fwd, self.v_rev):
            self.halt(f'bridge is targeting {self.target_v:.2f} V, above its fixed '
                      f'drive voltage — it is in proportional mode. Restart '
                      f'agv_motor_bridge.py without fixed_speed:=false'); return
        if self.steer_deg is None:
            self.halt('no wheel angle from the bridge'); return
        if abs(self.steer_deg) > a.steer_lock_deg + 25.0:
            self.halt(f'wheel at {self.steer_deg:+.1f} deg — outside the '
                      f'steering range, re-home'); return
        if cam_on and now - self.cam_t > a.cam_stale_s:
            self.halt('camera depth stale'); return
        if (self.steer_ang and not a.dry_run
                and now - self.steer_since > STEER_DEAD_S
                and abs(self.steer_deg - self.steer_from) < STEER_DEAD_DEG):
            self.halt(f'steering not responding — commanded '
                      f'{"left" if self.steer_ang > 0 else "right"} for '
                      f'{STEER_DEAD_S:.1f} s, wheel still at {self.steer_deg:+.1f} deg. '
                      f'Check the 24 V supply and the steering BTS7960.'); return

        x, y = self.xy
        front = corridor_min(x, y, a.half_width, a.noise_reject)
        new_scan = self.scan_t != self.prof_t
        if new_scan:                            # one profile per new scan
            self.prof_t = self.scan_t
            self.profiles.append((self.scan_t, front_profile(x, y)))
            while self.profiles and self.profiles[0][0] < now - 6.0:
                self.profiles.popleft()
            if self.state != 'REVERSE':
                self.fronts.append((self.scan_t, front))
            while self.fronts and self.fronts[0][0] < now - FRONT_HIST_S:
                self.fronts.popleft()
        cam = self.cam if cam_on else None
        ahead = min(v for v in (front, cam, 99.0) if v is not None)
        sweep = side_min(x, y, self.turn, a.noise_reject) if self.turn else None
        pinched = sweep is not None and sweep <= a.side_clear
        fs = lambda v: '  -- ' if v is None else f'{v:5.2f}'
        seen = f'lidar {fs(front)} cam {fs(cam)} side {fs(sweep)}'
        if self.hall is not None:
            seen += f' odo {self.hall_d:+7.2f}'
        t_in = now - self.t_state

        # ---------- blocked: hold still; resume on a clear path, else back up ----------
        if self.state == 'BLOCKED':
            self.drive(0.0, 0.0)
            if (not self.fwd_stalled and not pinched
                    and ahead > a.stop_distance + a.resume_margin):
                if self.clear_since is None:
                    self.clear_since = now
                if now - self.clear_since >= a.resume_s:
                    self.goto('CRUISE')
                    return
            else:
                self.clear_since = None
            if a.reverse_s > 0.0 and t_in > a.reverse_after and self.clear_since is None:
                if self.escapes >= a.max_escapes:
                    self.halt(f'still stuck after {self.escapes} reverse attempts — '
                              f'{seen} m. Move the AGV by hand.'); return
                self.after_align = 'REVERSE'
                self.goto('ALIGN')
                return
            if t_in > a.blocked_timeout:
                self.halt(f'blocked and not allowed to reverse — {seen} m. '
                          f'Move the AGV by hand.'); return
            self.get_logger().info(f'BLOCKED {seen}', throttle_duration_sec=1.0)
            return

        # ---------- align: standing still, wheel to 0 ----------
        if self.state == 'ALIGN':
            ang = self.steer(0.0)
            self.drive(0.0, ang)
            if self.holding or t_in > TURN_MAX_S:
                if self.after_align == 'REVERSE':
                    near = [f for _, f in self.fronts if f is not None]
                    self.rev_front0 = min(near) if near else None
                    self.rev_bad = 0
                    self.rev_prime = self.direction != 'reverse'
                    self.fwd_stalled = False
                    self.squeezed = False
                    self.n_reverses += 1
                    self.get_logger().warn(
                        f'backing up {a.reverse_s:.1f} s (BLIND'
                        f'{", relay prime first" if self.rev_prime else ""}) — wheel '
                        f'{self.steer_deg:+.1f} deg, {seen}')
                self.goto(self.after_align)
            return

        # ---------- reverse: straight back, timed, ends early if it is not moving ----------
        if self.state == 'REVERSE':
            if new_scan:
                shrunk = (self.rev_front0 is not None and front is not None
                          and self.rev_front0 - front > REVERSE_MIN_GAIN_M)
                self.rev_bad = self.rev_bad + 1 if shrunk else 0
            if self.rev_bad >= REVERSE_BAD_SCANS:
                self.halt(f'moving FORWARD while commanding reverse (range ahead '
                          f'{self.rev_front0:.2f} -> {front:.2f} m) — the direction '
                          f'relay is not switching'); return
            if self.hall_act and self.hall_d - self.hall_d0 > HALL_WRONG_M:
                self.halt(f'wheel turned FORWARD {self.hall_d - self.hall_d0:.2f} m '
                          f'while commanding reverse (halls) — the direction '
                          f'relay is not switching'); return
            if self.rev_prime:
                self.steer_ang = 0.0
                if t_in < PRIME_S:
                    self.drive(-a.speed, 0.0)       # switches the relay
                    return
                if t_in < PRIME_S + PRIME_PAUSE_S:
                    self.drive(0.0, 0.0)
                    return
                self.rev_prime = False
                self.t_state = now                  # the timed reverse starts here
                t_in = 0.0
            shift = (self.shift_over(now, a.reverse_check_s)
                     if t_in >= a.reverse_check_s + 0.3 else None)
            stalled = shift is not None and shift < MOVE_MIN_M
            wheel_still = (t_in >= a.reverse_check_s + 0.3
                           and self.hall_stalled(now, a.reverse_check_s))
            if stalled:
                self.get_logger().warn(
                    f'not moving back (scan changed {shift:.2f} m in '
                    f'{a.reverse_check_s:.1f} s) — something behind; going forward instead')
            elif wheel_still:
                stalled = True
                self.get_logger().warn(
                    f'not moving back (wheel did not turn in '
                    f'{a.reverse_check_s:.1f} s, halls) — going forward instead')
            if stalled or t_in >= a.reverse_s:
                self.drive(0.0, 0.0)
                self.squeezed = stalled
                self.turn = escape_side(self.freer_side(x, y), self.last_side,
                                        self.escapes)
                self.last_side = self.turn
                self.escapes += 1
                self.get_logger().info(
                    f'attempt {self.escapes}/{a.max_escapes}: trying '
                    f'{"left" if self.turn > 0 else "right"} — {seen}')
                self.goto('TURN')
                return
            self.steer_ang = 0.0
            self.drive(-a.speed, 0.0)
            self.get_logger().info(f'REVERSE {seen}', throttle_duration_sec=0.5)
            return

        # ---------- turn: standing still, wheel to lock on the chosen side ----------
        if self.state == 'TURN':
            ang = self.steer(self.turn * a.steer_lock_deg)
            self.drive(0.0, ang)
            if (self.holding and t_in >= TURN_SETTLE_S) or t_in > TURN_MAX_S:
                self.goto('CRUISE')
            return

        # ---------- cruise ----------
        if t_in > ESCAPE_RESET_S:
            self.escapes = 0
            self.squeezed = False
        stop_d = a.escape_stop if self.squeezed else a.stop_distance
        if ahead <= stop_d or pinched:
            src = ('turn side' if ahead > stop_d else
                   'camera' if front is None or (cam is not None and cam < front)
                   else 'lidar')
            self.get_logger().warn(f'STOP ({src}) — {seen}')
            self.drive(0.0, 0.0)
            self.n_stops += 1
            if not self.turn:
                self.turn = self.freer_side(x, y)
            if not a.dry_run:
                self.goto('BLOCKED')
            return

        if (self.hall_act and not a.dry_run
                and self.hall_d - self.hall_d0 < -HALL_WRONG_M):
            self.halt(f'wheel turned BACKWARD {self.hall_d0 - self.hall_d:.2f} m '
                      f'while commanding forward (halls)'); return

        if not a.dry_run and t_in >= a.stall_s + 0.5:
            shift = self.shift_over(now, a.stall_s)
            scan_still = shift is not None and shift < MOVE_MIN_M
            if scan_still or self.hall_stalled(now, a.stall_s):
                why = (f'scan changed {shift:.2f} m' if scan_still
                       else 'wheel did not turn (halls)')
                self.get_logger().warn(
                    f'not moving forward ({why} in '
                    f'{a.stall_s:.1f} s, wheel {self.steer_deg:+.1f} deg) — {seen}')
                self.drive(0.0, 0.0)
                self.n_stalls += 1
                self.fwd_stalled = True
                if not self.turn:
                    self.turn = self.freer_side(x, y)
                self.goto('BLOCKED')
                return

        if ahead <= a.avoid_distance:
            self.clear_since = None
            if not self.turn:
                self.turn = self.freer_side(x, y)
                self.get_logger().info(
                    f'avoiding {"left" if self.turn > 0 else "right"} — {seen}')
        else:
            if self.clear_since is None:
                self.clear_since = now
            if now - self.clear_since > a.clear_s:
                self.turn = 0.0

        self.drive(a.speed, self.steer(self.turn * a.steer_lock_deg))
        self.get_logger().info(
            f'CRUISE {seen} | wheel {self.steer_deg:+5.1f} -> {self.target:+.0f}',
            throttle_duration_sec=0.5)


# ================= main =================
def main():
    p = argparse.ArgumentParser(description='AGV: wander the room, avoiding obstacles')
    p.add_argument('--max-run', type=float, default=120.0, help='hard time limit, s')
    p.add_argument('--stop-distance', type=float, default=1.2,
                   help='stop if anything is this close ahead (m, from the lidar; '
                        'must include coasting distance)')
    p.add_argument('--escape-stop', type=float, default=0.7,
                   help='stop distance for the forward leg after a reverse that '
                        'could not move (m)')
    p.add_argument('--avoid-distance', type=float, default=2.5,
                   help='start steering away at this range (m)')
    p.add_argument('--side-clear', type=float, default=0.8,
                   help='stop if the turn-side front quadrant is closer than this (m)')
    p.add_argument('--half-width', type=float, default=0.55,
                   help='half the corridor width (0.8 m track + margin)')
    p.add_argument('--steer-lock-deg', type=float, default=35.0,
                   help='keep below the bridge steer_max_deg (45)')
    p.add_argument('--steer-tol-deg', type=float, default=5.0)
    p.add_argument('--steer-rearm-deg', type=float, default=10.0,
                   help='once on target, do not correct again inside this band')
    p.add_argument('--speed', type=float, default=0.5,
                   help='linear.x magnitude (bridge is fixed-speed)')
    p.add_argument('--clear-s', type=float, default=1.0,
                   help='path must stay clear this long before straightening')
    p.add_argument('--resume-s', type=float, default=2.0,
                   help='blocked path must stay clear this long before moving again')
    p.add_argument('--resume-margin', type=float, default=0.4,
                   help='extra clearance beyond stop-distance needed to resume (m)')
    p.add_argument('--blocked-timeout', type=float, default=15.0,
                   help='with --reverse-s 0: end the run after being blocked this long (s)')
    p.add_argument('--stall-s', type=float, default=2.5,
                   help='commanded forward this long with the scan unchanged = stalled (s)')
    p.add_argument('--reverse-s', type=float, default=3.0,
                   help='length of a reverse move, s. 0 = never reverse')
    p.add_argument('--reverse-after', type=float, default=3.0,
                   help='stay blocked this long before backing up (s; outlasts the '
                        '2 s brake pulse)')
    p.add_argument('--reverse-check-s', type=float, default=1.5,
                   help='a reverse with the scan unchanged over this long is ended (s)')
    p.add_argument('--max-escapes', type=int, default=4,
                   help='reverse attempts in a row before giving up')
    p.add_argument('--forward-bearing', type=float, default=-180.0)
    p.add_argument('--ignore-closer-than', type=float, default=0.12)
    p.add_argument('--noise-reject', type=int, default=2)
    p.add_argument('--camera', choices=('required', 'off'), default='off')
    p.add_argument('--depth-topic', default='/oak/stereo/image_raw')
    p.add_argument('--cam-stale-s', type=float, default=1.5)
    p.add_argument('--halls', choices=('on', 'log', 'off'), default='on',
                   help='drive-motor halls on GPIO17/27/22: on = decide stall / '
                        'wrong-direction (in addition to the scan); log = count '
                        'and report only')
    p.add_argument('--hall-log', default=None, metavar='FILE',
                   help='write every raw hall edge (tick_ns,gpio,level) to a CSV')
    p.add_argument('--m-per-count', type=float, default=HALL_M_PER_COUNT)
    p.add_argument('--yes', action='store_true', help='skip the confirmation prompt')
    p.add_argument('--dry-run', action='store_true')
    a = p.parse_args()

    print('=' * 70)
    print('  AGV ROAM  ' + ('(reverses BLIND from a standing start — keep clear behind)'
                           if a.reverse_s > 0 else '(forward only — never reverses)'))
    print(f'  stop <= {a.stop_distance:.2f} m ahead ({a.escape_stop:.2f} m when boxed in) | '
          f'avoid <= {a.avoid_distance:.2f} m | turn-side clear > {a.side_clear:.2f} m')
    print(f'  corridor +/-{a.half_width:.2f} m | lock {a.steer_lock_deg:.0f} deg | '
          f'camera {a.camera} | limit {a.max_run:.0f} s')
    print(f'  reverse {a.reverse_s:.1f} s after {a.reverse_after:.1f} s blocked | '
          f'{a.max_escapes} attempts | forward stall {a.stall_s:.1f} s')
    print(f'  halls {a.halls}' + (f' ({a.m_per_count * 1000:.3f} mm/count)'
                                  if a.halls != 'off' else ''))
    if a.dry_run:
        print('  *** DRY RUN — reports sensors, commands no motion ***')
    print('=' * 70, flush=True)

    rclpy.init()

    if not a.dry_run:
        if not a.yes and input('Room clear of people (BEHIND too) and power within '
                               'reach? (yes/no): ').strip().lower() != 'yes':
            print('Aborting.')
            if rclpy.ok():
                rclpy.shutdown()
            return
        for i in (3, 2, 1):
            print(f'  starting in {i} …', flush=True)
            time.sleep(1.0)

    node = Roam(a)

    def on_sig(_s, _f):
        print('\nstop signal — stopping AGV')
        node.halt('user abort')
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    try:
        while rclpy.ok() and node.state != 'DONE':
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.halt('shutdown')
        print(f'\nRESULT: {node.result or "shutdown"}  '
              f'({node.n_stops} stops, {node.n_stalls} stalls, '
              f'{node.n_reverses} reverses)', flush=True)
        if node.hall is not None:
            cnt, tr, inv, mis, rate, st = node.hall.snapshot()
            print(f'HALLS: forward {node.dist_fwd:.2f} m, reverse {node.dist_rev:.2f} m, '
                  f'net {node.hall_d:+.2f} m, peak {node.v_peak:.2f} m/s | '
                  f'edges {tr}, invalid {inv}, missed {mis}, '
                  f'peak rate {rate:.0f} Hz', flush=True)
            if a.hall_log:
                with node.hall.lock:
                    rows = list(node.hall.log)
                with open(a.hall_log, 'w') as f:
                    f.write(f'# pins 17,27,22 start_state '
                            f'{node.hall.start_state:03b}\n')
                    for t, g, lv in rows:
                        f.write(f'{t},{g},{lv}\n')
                print(f'  [{len(rows)} raw hall edges written to {a.hall_log}]')
            node.hall_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
