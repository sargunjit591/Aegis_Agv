#!/usr/bin/env python3
"""
============================================================
PROJECT AEGIS — COLUMN LAP (out, round a column, back to start)
============================================================
Finds a column ahead with the lidar AND the camera, drives out to
it, goes round it on a circle, and drives back to the point it
started from. When it cannot go forward — something inside the stop
distance, or drive commanded and the wheel not turning — it backs up,
swings to the more open side and re-joins the path.

  !! THE REVERSE IS BLIND !!
  Nothing sees behind (the lidar's rear arc is the AGV's own
  structure). It reverses from a standing start and only stops early
  if the wheel stops turning — it CAN touch whatever is behind it.
  Operator's decision for roam, 2026-10-03; same rule here.
  --reverse-s 0 = never reverse (hold, then give up).

SENSOR SPLIT
  column, lidar     raw /scan: a narrow cluster standing clear of
                    whatever is behind it (lidar_columns)
  column, camera    OAK-D depth: a narrow vertical surface nearer
                    than both its flanks (camera_columns). A column
                    counts only if both sensors agree on its bearing
                    and range. --camera off = lidar alone.
  obstacles         lidar stop corridor + turn-side check, and the
                    camera depth corridor (same checks as agv_roam.py)
  distance          drive-motor halls B/C (0.0096315 m/count)
  heading           BNO085 via /agv/imu. Its sign is not documented,
                    so the first 10 deg of turn are steered on the
                    bicycle model (halls + AS5600) and the IMU sign
                    is taken from that; after that the IMU is used.
  wheel angle       AS5600 via /agv/status

  No SLAM, no TF. Position is dead-reckoned from the start point,
  so "back at the start" is as good as the halls and the heading.

STATES
  WAIT    until scan, status, IMU (and camera) are fresh
  ALIGN   standing still, wheel to 0 if it starts off-centre
  FIND    standing still: same column seen on --find-scans scans in a row
  FOLLOW  pure pursuit along: start -> tangent -> arc round the
          column -> tangent -> start
  HOLD    something inside the stop distance: zero command, resume
          when clear for --resume-s, else back up after --reverse-after
  ALIGN   (again) standing still, wheel to 0 before a reverse
  REVERSE straight back, timed, relay primed first (as agv_roam.py)
  TURN    standing still: the path is re-drawn to pass the obstacle
          --detour-m to one side (the side away from the column first,
          then alternating) and to re-join --skip-m past it; the wheel
          is turned onto the new path, then FOLLOW again

SAFETY
  * the planned path is checked against the scan before moving
  * stop corridor (lidar and camera) and turn-side check every tick
  * halts if it is more than --max-xte off the path (--detour-xte more
    while getting round an obstacle)
  * halts if the wheel turns backward during a forward leg, or
    forward during a reverse (halls; relay not switching)
  * drive commanded for --stall-s with the wheel not turning = blocked
    (throttle cut, then the reverse sequence)
  * reverse: wheel straight, timed (--reverse-s), ends early if the
    wheel is not turning (something behind), at most --max-escapes
    attempts without progress along the path, then it halts
  * the shorter --escape-stop distance applies only to the forward
    leg after a reverse that could not move
  * halts if the IMU does not follow a turn the bicycle model sees
  * halts if scan, bridge status, IMU or camera goes stale
  * halts on bridge steer_fault / E-stop / wheel angle out of range,
    on a bridge in proportional mode, and on dead steering
  * hard --max-run time limit
  * Ctrl+C stops; if this node dies the bridge watchdog stops the AGV
    within 0.5 s

PREREQUISITES (all running)
  sllidar_ros2, agv_motor_bridge.py (defaults = fixed-speed),
  agv_imu_node.py, depthai_ros_driver (RGBD) unless --camera off.

USAGE
  python3 agv_column_lap.py --dry-run     # find + plan, commands no motion
  python3 agv_column_lap.py
  python3 agv_column_lap.py --camera off  # lidar only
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

from agv_roam import (scan_xy, corridor_min, side_min, depth_front,
                      steer_cmd, escape_side, overdriven, travel_over,
                      OAK_FX_PER_WIDTH, HALL_M_PER_COUNT, HALL_WRONG_M, MOVE_MIN_M,
                      START_ALIGN_DEG, STEER_DEAD_S, STEER_DEAD_DEG, TURN_MAX_S,
                      TURN_SETTLE_S, PRIME_S, PRIME_PAUSE_S)
from agv_wheel_odom import WheelOdometry

OAK_CX_PER_WIDTH = 664.835 / 1280.0
WHEELBASE_M = 0.9
STEER_STEP_DEG = 5.0        # pursuit wheel target is quantised to this
IMU_SIGN_BIKE_DEG = 10.0    # bicycle-model turn needed before the IMU sign is taken
IMU_SIGN_MIN_DEG = 4.0      # ... and the IMU must have moved at least this
IMU_DEAD_BIKE_DEG = 25.0    # bicycle model turned this far and the IMU did not: halt
ESCAPE_RESET_PTS = 40       # this many path points (2 m) past a reverse = progress


def wrap_pi(a):
    return math.remainder(a, 2.0 * math.pi)


# ---------------- pure logic (tested in tests/test_column_lap.py) ----------------
def front_sweep(ranges, angle_min, angle_inc, forward_bearing_deg, lo, hi, fov_deg=60.0):
    """Rays of the front sector in order of body bearing (+ = left).
    Returns (bearing_deg, range_m); invalid rays are inf."""
    r = np.asarray(ranges, dtype=np.float32).copy()
    r[~(np.isfinite(r) & (r >= lo) & (r <= hi))] = np.inf
    b = np.degrees(angle_min + np.arange(r.size) * angle_inc) - forward_bearing_deg
    b = (b + 180.0) % 360.0 - 180.0
    keep = np.abs(b) <= fov_deg
    order = np.argsort(b[keep])
    return b[keep][order], r[keep][order]


def _runs(z, max_step):
    """(start, end) index pairs of consecutive finite values that differ by
    less than max_step from their neighbour. end is exclusive."""
    out, i, n = [], 0, len(z)
    while i < n:
        if not np.isfinite(z[i]):
            i += 1
            continue
        j = i + 1
        while j < n and np.isfinite(z[j]) and abs(z[j] - z[j - 1]) < max_step:
            j += 1
        out.append((i, j))
        i = j
    return out


def _stands_clear(z, i, j, near, gap, look):
    """True if what is just left and right of z[i:j] is at least `gap`
    farther than `near` (or not there at all). A run touching the edge of
    the view cannot be judged."""
    if i == 0 or j == len(z):
        return False
    for side in (z[max(0, i - look):i], z[j:j + look]):
        side = side[np.isfinite(side)]
        if side.size and float(side.min()) < near + gap:
            return False
    return True


def lidar_columns(bearing_deg, r, min_w=0.15, max_w=1.0, gap=0.6,
                  r_min=1.5, r_max=6.0, min_pts=3):
    """Narrow clusters standing clear of the background.
    Returns [(bearing_deg, range to centre m, width m)], nearest first."""
    out = []
    for i, j in _runs(r, 0.3):
        if j - i < min_pts:
            continue
        seg = r[i:j]
        rc = float(seg.mean())
        if not (r_min <= rc <= r_max):
            continue
        b0, b1 = math.radians(bearing_deg[i]), math.radians(bearing_deg[j - 1])
        w = math.hypot(seg[-1] * math.cos(b1) - seg[0] * math.cos(b0),
                       seg[-1] * math.sin(b1) - seg[0] * math.sin(b0))
        if not (min_w <= w <= max_w):
            continue
        if not _stands_clear(r, i, j, rc, gap, 3):
            continue
        out.append((float(bearing_deg[i:j].mean()), rc + 0.5 * w, w))
    return sorted(out, key=lambda c: c[1])


def camera_columns(depth_mm, min_w=0.15, max_w=1.0, gap=0.6, r_min=1.5, r_max=6.0,
                   row_lo=0.25, row_hi=0.75, step=8, flat=0.7):
    """Narrow vertical surfaces nearer than both flanks, from a depth image.
    A pixel column is 'vertical' if most of its valid depths between row_lo
    and row_hi sit at one distance (a floor or a sloping thing does not).
    Returns [(bearing_deg + = left, range to centre m, width m)], nearest first."""
    h, w = depth_mm.shape
    z = depth_mm[int(h * row_lo):int(h * row_hi):step, ::step].astype(np.float32) / 1000.0
    valid = (z > 0.4) & (z < 8.0)
    n_valid = valid.sum(axis=0)
    zc = np.full(z.shape[1], np.nan, dtype=np.float32)
    for u in range(z.shape[1]):
        if n_valid[u] < 0.5 * z.shape[0]:
            continue
        col = z[valid[:, u], u]
        med = float(np.median(col))
        # stereo depth is quantised: one disparity step is ~0.035 z^2 on the OAK-D Lite
        if float((np.abs(col - med) < max(0.25, 0.035 * med * med)).mean()) >= flat:
            zc[u] = med
    fx = OAK_FX_PER_WIDTH * w
    out = []
    for i, j in _runs(zc, 0.65):                 # one disparity step at ~4.5 m
        zr = float(np.median(zc[i:j]))
        wm = (j - i) * step / fx * zr
        if not (min_w <= wm <= max_w):
            continue
        if not _stands_clear(zc, i, j, zr, gap, 5):
            continue
        u_mid = 0.5 * (i + j - 1) * step
        bearing = -math.atan((u_mid - OAK_CX_PER_WIDTH * w) / fx)
        rng = zr / math.cos(bearing) + 0.5 * wm
        if r_min <= rng <= r_max:
            out.append((math.degrees(bearing), rng, wm))
    return sorted(out, key=lambda c: c[1])


def match_columns(lidar, cam, bearing_tol=12.0, range_tol=0.25):
    """Lidar columns the camera also sees: bearing within bearing_tol deg,
    range within range_tol (fraction, at least 0.5 m). Lidar geometry is kept.
    The tolerance is wide because the two sensors' bearings disagree by about
    9 deg on the AGV (same column: lidar +30, camera +21, 2026-10-03) — the
    camera's mounting yaw / offset is not calibrated."""
    out = []
    for lb, lr, lw in lidar:
        for cb, cr, _ in cam:
            if abs(lb - cb) <= bearing_tol and abs(lr - cr) <= max(0.5, range_tol * lr):
                out.append((lb, lr, lw))
                break
    return out


def lap_path(cx, cy, radius, ccw, spacing=0.05):
    """Polyline from the origin: straight to the tangent point, round the
    circle (centre cx, cy) the long way, straight back to the origin.
    Returns Nx2, or None if the origin is inside or too near the circle."""
    d = math.hypot(cx, cy)
    if d <= radius * 1.05:
        return None
    beta = math.atan2(cy, cx)
    alpha = math.asin(radius / d)
    t = math.sqrt(d * d - radius * radius)
    s = 1.0 if ccw else -1.0
    a1, a2 = beta - s * alpha, beta + s * alpha           # out and back tangent directions
    phi1 = a1 - s * math.pi / 2.0                         # centre -> first tangent point
    sweep = math.pi + 2.0 * alpha
    n1 = max(2, int(t / spacing))
    na = max(2, int(sweep * radius / spacing))
    out_leg = np.outer(np.linspace(0.0, t, n1, endpoint=False), [math.cos(a1), math.sin(a1)])
    ang = phi1 + s * np.linspace(0.0, sweep, na, endpoint=False)
    arc = np.stack([cx + radius * np.cos(ang), cy + radius * np.sin(ang)], axis=1)
    back = np.outer(np.linspace(t, 0.0, n1 + 1), [math.cos(a2), math.sin(a2)])
    return np.vstack([out_leg, arc, back])


def path_clearance(path, x, y, cx, cy, col_r):
    """Smallest distance from the path to any scan point that is not the
    column itself. None = no other points."""
    keep = np.hypot(x - cx, y - cy) > col_r
    if not keep.any():
        return None
    pts = np.stack([x[keep], y[keep]], axis=1)
    best = np.inf
    for k in range(0, len(path), 4):
        best = min(best, float(np.hypot(pts[:, 0] - path[k, 0], pts[:, 1] - path[k, 1]).min()))
    return best


def pursuit(path, idx, x, y, yaw, lookahead, wheelbase=WHEELBASE_M, window=60, back_to=None):
    """Pure pursuit. Returns (new index, wheel angle deg + = left,
    cross-track m, path length left m). The index only moves forward.
    Cross-track is the distance to the nearest path point from back_to
    (default: the current index) onward, so backing up along the path or
    re-joining it further on does not count as being off it."""
    lo = idx if back_to is None else min(back_to, idx)
    seg = path[idx:idx + window]
    idx = idx + int(np.argmin(np.hypot(seg[:, 0] - x, seg[:, 1] - y)))
    near = path[lo:idx + window]
    xte = float(np.hypot(near[:, 0] - x, near[:, 1] - y).min())
    tgt = idx
    while tgt < len(path) - 1 and math.hypot(path[tgt, 0] - x, path[tgt, 1] - y) < lookahead:
        tgt += 1
    dx, dy = path[tgt, 0] - x, path[tgt, 1] - y
    ld = max(math.hypot(dx, dy), 0.3)
    eta = wrap_pi(math.atan2(dy, dx) - yaw)
    delta = math.degrees(math.atan2(2.0 * wheelbase * math.sin(eta), ld))
    left = float(np.hypot(*np.diff(path[idx:], axis=0).T).sum()) if idx < len(path) - 1 else 0.0
    return idx, delta, xte, left


def detour_path(path, idx, x, y, bx, by, side, offset, skip_m, spacing=0.05, window=200,
                lead=0.8):
    """Path that leaves (x, y), runs past the block (bx, by) `offset` m to
    one side (+1 left, -1 right of the direction of travel), parallel to the
    old path from `lead` m before the block to `lead` m after it, and
    re-joins the old path where it is skip_m past the block.
    Returns (new path, points in the detour part), or None if the block is
    not on the path ahead or the path ends before it gets clear of it."""
    seg = path[idx:idx + window]
    d = np.hypot(seg[:, 0] - bx, seg[:, 1] - by)
    k = int(np.argmin(d))
    if d[k] >= skip_m:
        return None
    k += idx
    a, b = path[max(k - 1, 0)], path[min(k + 1, len(path) - 1)]
    t = (b - a) / max(float(np.hypot(*(b - a))), 1e-6)
    mid = np.array([bx - side * offset * t[1], by + side * offset * t[0]])
    pts = [np.array([x, y], dtype=float)]
    # get alongside before the block if there is room, else straight out sideways
    pts.append(mid - lead * t if float(np.dot(mid - lead * t - pts[0], t)) > 0.3 else mid)
    pts.append(mid + lead * t)
    while k < len(path) and math.hypot(path[k, 0] - bx, path[k, 1] - by) < skip_m:
        k += 1
    if k >= len(path) - 1:
        return None
    pts.append(path[k])
    legs = []
    for p0, p1 in zip(pts[:-1], pts[1:]):
        n = max(2, int(float(np.hypot(*(p1 - p0))) / spacing))
        legs.append(p0 + np.outer(np.linspace(0.0, 1.0, n, endpoint=False), p1 - p0))
    return np.vstack(legs + [path[k:]]), sum(len(g) for g in legs)


def imu_sign(bike_deg, imu_deg):
    """+1 / -1 once the bicycle model and the IMU have both turned enough to
    compare, 0 if the IMU has not followed a clear turn, None = not yet."""
    if abs(bike_deg) >= IMU_SIGN_BIKE_DEG and abs(imu_deg) >= IMU_SIGN_MIN_DEG:
        return 1.0 if bike_deg * imu_deg > 0 else -1.0
    if abs(bike_deg) >= IMU_DEAD_BIKE_DEG:
        return 0
    return None


# ---------------- node ----------------
class Lap(Node):

    def __init__(self, a):
        super().__init__('agv_column_lap')
        self.a = a
        self.state = 'WAIT'
        self.result = None
        self.t_state = time.monotonic()
        self.t_start = None

        self.scan = None            # (ranges, angle_min, angle_inc, range_min, range_max)
        self.xy = None
        self.scan_t = 0.0
        self.find_t = 0.0           # scan time of the last FIND evaluation
        self.cam = None             # corridor distance: median of the last 3 frames, or None
        self.cam_hist = deque(maxlen=3)
        self.cam_cols = []          # columns in the newest depth frame
        self.cam_t = 0.0
        self.steer_deg = None
        self.steer_rate = 0.0
        self.steer_fault = None
        self.estopped = False
        self.direction = None       # bridge direction relay state
        self.target_v = self.v_fwd = self.v_rev = None
        self.status_t = 0.0
        self.imu_yaw = None         # deg, as published
        self.imu_t = 0.0

        self.target = 0.0           # wheel target, deg
        self.holding = False
        self.steer_ang = 0.0
        self.steer_since = 0.0
        self.steer_from = 0.0
        self.clear_since = None
        self.n_stops = 0

        self.after_align = 'FIND'   # state that follows ALIGN
        self.fwd_stalled = False    # blocked because forward drive did not move it
        self.squeezed = False       # last reverse could not move: something behind
        self.rev_prime = False      # relay still has to be switched to reverse
        self.turn = 0.0             # detour side: +1 left, -1 right
        self.ccw = True             # lap direction: True = column on the left
        self.last_side = 0.0
        self.escapes = 0            # reverse attempts since the last progress
        self.esc_idx = 0            # path index at the last reverse
        self.xte_from = None        # path index cross-track is measured from while escaping
        self.block = None           # where the thing that stopped it is (start frame)
        self.n_reverses = 0
        self.n_stalls = 0

        self.hits = []              # consecutive matching column fixes (x, y, w)
        self.col = None             # (x, y, width) in the start frame
        self.path = None
        self.idx = 0
        self.x = self.y = self.yaw = 0.0
        self.bike = WheelOdometry(a.m_per_count, WHEELBASE_M)
        self.imu0 = None            # IMU yaw when FOLLOW began
        self.sign = None            # IMU sign: +1 if + = left, -1 if + = right
        self.count = None
        self.dist = 0.0
        self.hall_hist = deque()
        self.leg_d0 = 0.0
        self.max_xte = 0.0
        self.min_col = None         # nearest the path reference came to the column centre

        import lgpio
        from hall_odometry import HallCounterBC, find_header_chip
        self.hall_chip = lgpio.gpiochip_open(find_header_chip())
        self.hall = HallCounterBC(self.hall_chip, [17, 27, 22])

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos)
        self.create_subscription(String, '/agv/status', self.on_status, 10)
        self.create_subscription(String, '/agv/imu', self.on_imu, 10)
        if a.camera != 'off':
            cam_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 history=HistoryPolicy.KEEP_LAST)
            self.create_subscription(Image, a.depth_topic, self.on_depth, cam_qos)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(1.0 / 20.0, self.tick)

    # ================= inputs =================
    def on_scan(self, msg):
        lo = max(msg.range_min, self.a.ignore_closer_than)
        self.scan = (np.asarray(msg.ranges, dtype=np.float32), msg.angle_min,
                     msg.angle_increment, lo, msg.range_max)
        self.xy = scan_xy(msg.ranges, msg.angle_min, msg.angle_increment,
                          self.a.forward_bearing, lo, msg.range_max)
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

    def on_imu(self, msg):
        try:
            s = json.loads(msg.data)
        except Exception:
            return
        if s.get('ok') and s.get('yaw_deg') is not None:
            self.imu_yaw = float(s['yaw_deg'])
            self.imu_t = time.monotonic()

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
        if self.state in ('WAIT', 'ALIGN', 'FIND'):
            self.cam_cols = camera_columns(d)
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
        self.leg_d0 = self.dist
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

    def close(self):
        self.hall.cancel()
        try:
            import lgpio
            lgpio.gpiochip_close(self.hall_chip)
        except Exception:
            pass

    # ================= pose =================
    def update_pose(self, now):
        """Halls for distance; heading from the IMU once its sign is known,
        from the bicycle model until then. Returns False after a halt."""
        count = self.hall.snapshot()[0]
        d = 0.0 if self.count is None else (count - self.count) * self.a.m_per_count
        self.count = count
        self.dist += d
        self.hall_hist.append((now, self.dist))
        while self.hall_hist and self.hall_hist[0][0] < now - 60.0:
            self.hall_hist.popleft()
        self.bike.update(count, math.radians(self.steer_deg))
        if self.imu0 is None:
            return True
        imu_deg = math.degrees(wrap_pi(math.radians(self.imu_yaw - self.imu0)))
        if self.sign is None:
            s = imu_sign(math.degrees(self.bike.theta), imu_deg)
            if s == 0:
                self.halt(f'IMU not following the turn: bicycle model '
                          f'{math.degrees(self.bike.theta):+.0f} deg, IMU {imu_deg:+.1f} deg')
                return False
            if s is not None:
                self.sign = s
                self.get_logger().info(
                    f'IMU sign: + = {"left" if s > 0 else "right"} (bicycle '
                    f'{math.degrees(self.bike.theta):+.1f} deg, IMU {imu_deg:+.1f} deg)')
        yaw = self.bike.theta if self.sign is None else math.radians(self.sign * imu_deg)
        mid = self.yaw + 0.5 * wrap_pi(yaw - self.yaw)
        self.x += d * math.cos(mid)
        self.y += d * math.sin(mid)
        self.yaw = yaw
        return True

    # ================= find + plan =================
    def find(self):
        """One evaluation per new scan. Returns the fused columns, and logs
        what each sensor saw."""
        a = self.a
        rng, amin, ainc, lo, hi = self.scan
        b, r = front_sweep(rng, amin, ainc, a.forward_bearing, lo, hi,
                           45.0 if a.camera != 'off' else 60.0)
        lid = lidar_columns(b, r, r_max=a.find_range)
        cam = self.cam_cols if a.camera != 'off' else []
        both = match_columns(lid, cam) if a.camera != 'off' else lid
        f = lambda cs: ', '.join(f'{c[0]:+.0f} deg {c[1]:.2f} m w{c[2]:.2f}' for c in cs) or 'none'
        self.get_logger().info(f'FIND lidar [{f(lid)}] | camera [{f(cam)}] | '
                               f'agreed [{f(both)}]', throttle_duration_sec=1.0)
        return both

    def plan(self):
        """Path round the found column. Returns an error string or None."""
        a = self.a
        cx, cy, w = self.col
        d = math.hypot(cx, cy)
        if d < a.radius + 0.8:
            return (f'column is {d:.2f} m away — too close to get onto a '
                    f'{a.radius:.1f} m circle round it (need {a.radius + 0.8:.1f} m)')
        ccw = cy >= 0.0 if a.side == 'auto' else a.side == 'left'
        x, y = self.xy
        front = x > 0.2
        best = None
        for try_ccw in ((ccw, not ccw) if a.side == 'auto' else (ccw,)):
            p = lap_path(cx, cy, a.radius, try_ccw)
            c = path_clearance(p, x[front] + a.lidar_x, y[front], cx, cy, 0.5 * w + 0.35)
            if c is None or c >= a.clearance:
                self.path, self.ccw, best = p, try_ccw, (try_ccw, c)
                break
            self.get_logger().warn(
                f'path going {"left" if try_ccw else "right"}-about comes within '
                f'{c:.2f} m of something (need {a.clearance:.2f} m)')
        if best is None:
            return 'no clear path round the column from here'
        length = float(np.hypot(*np.diff(self.path, axis=0).T).sum())
        self.get_logger().info(
            f'PLAN column at x {cx:+.2f} y {cy:+.2f} m (width {w:.2f}), circle '
            f'{a.radius:.1f} m, turning {"left" if best[0] else "right"}, path '
            f'{length:.1f} m, clearance '
            f'{"--" if best[1] is None else f"{best[1]:.2f} m"}')
        return None

    # ================= loop =================
    def tick(self):
        if self.state == 'DONE':
            self.drive(0.0, 0.0)
            return

        a = self.a
        now = time.monotonic()
        cam_on = a.camera != 'off'

        # ---------- wait for every source ----------
        if self.state == 'WAIT':
            self.drive(0.0, 0.0)
            missing = []
            if now - self.scan_t > 0.5:
                missing.append('/scan (sllidar_ros2)')
            if now - self.status_t > 0.5 or self.steer_deg is None:
                missing.append('/agv/status steering angle (agv_motor_bridge.py)')
            if now - self.imu_t > 0.5:
                missing.append('/agv/imu (agv_imu_node.py)')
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
                self.after_align = 'FIND'
                self.goto('ALIGN')
            else:
                self.goto('FIND')
            return

        # ---------- guards, every tick, every state ----------
        if now - self.t_start > a.max_run:
            self.halt(f'time limit {a.max_run:.0f} s'); return
        if now - self.scan_t > 0.5:
            self.halt('scan stale'); return
        if now - self.status_t > 0.5:
            self.halt('bridge status stale'); return
        if now - self.imu_t > 0.5:
            self.halt('IMU stale'); return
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
        if not self.update_pose(now):
            return

        t_in = now - self.t_state

        # ---------- align: standing still, wheel to 0 ----------
        if self.state == 'ALIGN':
            self.drive(0.0, self.steer(0.0))
            if self.holding or t_in > TURN_MAX_S:
                if self.after_align == 'REVERSE':
                    self.rev_prime = self.direction != 'reverse'
                    self.fwd_stalled = False
                    self.squeezed = False
                    self.n_reverses += 1
                    self.get_logger().warn(
                        f'backing up {a.reverse_s:.1f} s (BLIND'
                        f'{", relay prime first" if self.rev_prime else ""}) — wheel '
                        f'{self.steer_deg:+.1f} deg')
                self.goto(self.after_align)
            return

        # ---------- find: standing still, same column on N scans in a row ----------
        if self.state == 'FIND':
            self.steer_ang = 0.0
            self.drive(0.0, 0.0)
            if self.scan_t != self.find_t:
                self.find_t = self.scan_t
                want = getattr(a, 'column_bearing', None)
                both = [c for c in self.find()
                        if c[1] >= a.radius + 0.8
                        and (want is None or abs(c[0] - want) <= 10.0)]
                if both:
                    b, r, w = both[0]
                    fix = (r * math.cos(math.radians(b)) + a.lidar_x,
                           r * math.sin(math.radians(b)), w)
                    if self.hits and math.hypot(fix[0] - self.hits[-1][0],
                                                fix[1] - self.hits[-1][1]) > 0.3:
                        self.hits = []
                    self.hits.append(fix)
                else:
                    self.hits = []
            if len(self.hits) >= a.find_scans:
                self.col = tuple(float(np.mean([h[k] for h in self.hits])) for k in range(3))
                err = self.plan()
                if err:
                    self.halt(err); return
                if a.dry_run:
                    self.halt('dry run — column found and path planned, no motion'); return
                self.x = self.y = self.yaw = 0.0
                self.bike = WheelOdometry(a.m_per_count, WHEELBASE_M)
                self.imu0 = self.imu_yaw
                self.idx = 0
                self.goto('FOLLOW')
                return
            if t_in > a.find_timeout:
                self.halt(f'no column found in {a.find_timeout:.0f} s that '
                          f'{"both the lidar and the camera" if cam_on else "the lidar"} '
                          f'could see, {a.radius + 0.8:.1f}-{a.find_range:.1f} m ahead')
            return

        # ---------- follow / hold ----------
        x, y = self.xy
        front = corridor_min(x, y, a.half_width, a.noise_reject)
        cam = self.cam if cam_on else None
        ahead = min(v for v in (front, cam, 99.0) if v is not None)
        self.idx, delta, xte, left = pursuit(self.path, self.idx, self.x, self.y,
                                             self.yaw, a.lookahead, back_to=self.xte_from)
        delta = max(-a.steer_lock_deg, min(a.steer_lock_deg, delta))
        target = round(delta / STEER_STEP_DEG) * STEER_STEP_DEG
        side = 1.0 if target > 0 else -1.0
        sweep = side_min(x, y, side, a.noise_reject) if abs(target) >= 10.0 else None
        pinched = sweep is not None and sweep <= a.side_clear
        self.max_xte = max(self.max_xte, xte)
        dc = math.hypot(self.x - self.col[0], self.y - self.col[1])
        self.min_col = dc if self.min_col is None else min(self.min_col, dc)
        fs = lambda v: '  -- ' if v is None else f'{v:5.2f}'
        seen = (f'lidar {fs(front)} cam {fs(cam)} side {fs(sweep)} | pos '
                f'{self.x:+.2f} {self.y:+.2f} yaw {math.degrees(self.yaw):+4.0f} | '
                f'xte {xte:.2f} left {left:.1f} m')

        escaping = self.state != 'FOLLOW' or self.escapes > 0
        xte_max = a.max_xte + (a.detour_xte if escaping else 0.0)
        if xte > xte_max:
            self.halt(f'{xte:.2f} m off the path (limit {xte_max:.1f} m) — {seen}'); return

        # ---------- hold: resume on a clear path, else back up ----------
        if self.state == 'HOLD':
            self.steer_ang = 0.0
            self.drive(0.0, 0.0)
            if (not self.fwd_stalled and not pinched
                    and ahead > a.stop_distance + a.resume_margin):
                if self.clear_since is None:
                    self.clear_since = now
                if now - self.clear_since >= a.resume_s:
                    self.goto('FOLLOW')
                    return
            else:
                self.clear_since = None
            if a.reverse_s > 0.0 and t_in > a.reverse_after and self.clear_since is None:
                if self.escapes >= a.max_escapes:
                    self.halt(f'still stuck after {self.escapes} reverse attempts — '
                              f'{seen}. Move the AGV by hand.'); return
                self.after_align = 'REVERSE'
                self.goto('ALIGN')
                return
            if t_in > a.hold_timeout:
                self.halt(f'blocked for {a.hold_timeout:.0f} s — {seen}'); return
            self.get_logger().info(f'HOLD {seen}', throttle_duration_sec=1.0)
            return

        # ---------- reverse: straight back, timed, ends early if the wheel stops ----------
        if self.state == 'REVERSE':
            self.steer_ang = 0.0
            if self.dist - self.leg_d0 > HALL_WRONG_M:
                self.halt(f'wheel turned FORWARD {self.dist - self.leg_d0:.2f} m while '
                          f'commanding reverse (halls) — the direction relay is not '
                          f'switching'); return
            if self.rev_prime:
                if t_in < PRIME_S:
                    self.drive(-a.speed, 0.0)       # switches the relay
                    return
                if t_in < PRIME_S + PRIME_PAUSE_S:
                    self.drive(0.0, 0.0)
                    return
                self.rev_prime = False
                self.t_state = now                  # the timed reverse starts here
                t_in = 0.0
            moved = (travel_over(self.hall_hist, now, a.reverse_check_s)
                     if t_in >= a.reverse_check_s + 0.3 else None)
            stalled = moved is not None and abs(moved) < MOVE_MIN_M
            if stalled:
                self.get_logger().warn(
                    f'not moving back (wheel did not turn in {a.reverse_check_s:.1f} s) '
                    f'— something behind; going forward instead')
            if stalled or t_in >= a.reverse_s:
                self.drive(0.0, 0.0)
                self.squeezed = stalled
                # away from the column first, then the other side
                self.turn = escape_side(-1.0 if self.ccw else 1.0, self.last_side,
                                        self.escapes)
                self.last_side = self.turn
                self.escapes += 1
                self.esc_idx = self.idx
                new = None
                if self.block is not None:
                    new = detour_path(self.path, self.idx, self.x, self.y, self.block[0],
                                      self.block[1], self.turn, a.detour_m, a.skip_m)
                if new is not None:
                    self.path, self.esc_idx = new
                    self.idx, self.xte_from = 0, 0
                self.get_logger().info(
                    f'attempt {self.escapes}/{a.max_escapes}: '
                    + (f'passing the obstacle at {self.block[0]:+.2f} {self.block[1]:+.2f} '
                       f'on the {"left" if self.turn > 0 else "right"}'
                       if new is not None else 'trying the same path again')
                    + f' — {seen}')
                self.block = None
                self.goto('TURN')
                return
            self.drive(-a.speed, 0.0)
            self.get_logger().info(f'REVERSE {seen}', throttle_duration_sec=0.5)
            return

        # ---------- turn: standing still, wheel onto the (new) path ----------
        if self.state == 'TURN':
            self.drive(0.0, self.steer(target))
            if (self.holding and t_in >= TURN_SETTLE_S) or t_in > TURN_MAX_S:
                self.goto('FOLLOW')
            return

        # ---------- follow: forward ----------
        if self.state == 'FOLLOW' and self.escapes and self.idx - self.esc_idx > ESCAPE_RESET_PTS:
            self.escapes = 0
            self.squeezed = False
            self.xte_from = None

        if left <= a.arrive_m:
            self.drive(0.0, 0.0)
            self.halt(f'lap complete — back at the start, dead-reckoned position '
                      f'{self.x:+.2f} {self.y:+.2f} m, {self.dist:.1f} m driven')
            return

        stop_d = a.escape_stop if self.squeezed else a.stop_distance
        if ahead <= stop_d or pinched:
            src = ('turn side' if ahead > stop_d else
                   'camera' if front is None or (cam is not None and cam < front)
                   else 'lidar')
            self.get_logger().warn(f'STOP ({src}) — {seen}')
            self.drive(0.0, 0.0)
            self.n_stops += 1
            if self.xte_from is None:
                self.xte_from = max(0, self.idx - 80)       # 4 m back along the path
            if ahead <= stop_d:
                r = ahead + a.lidar_x
                self.block = (self.x + r * math.cos(self.yaw), self.y + r * math.sin(self.yaw))
            self.goto('HOLD')
            return

        if self.dist - self.leg_d0 < -HALL_WRONG_M:
            self.halt(f'wheel turned BACKWARD {self.leg_d0 - self.dist:.2f} m '
                      f'while commanding forward (halls)'); return
        if t_in >= a.stall_s + 0.5:
            moved = travel_over(self.hall_hist, now, a.stall_s)
            if moved is not None and abs(moved) < MOVE_MIN_M:
                self.get_logger().warn(
                    f'not moving forward (wheel did not turn in {a.stall_s:.0f} s, '
                    f'wheel {self.steer_deg:+.1f} deg) — {seen}')
                self.drive(0.0, 0.0)
                self.n_stalls += 1
                if self.xte_from is None:
                    self.xte_from = max(0, self.idx - 80)
                if a.reverse_s <= 0.0:
                    self.halt('not moving with drive commanded, and not allowed '
                              'to reverse'); return
                self.fwd_stalled = True
                self.goto('HOLD')
                return

        self.drive(a.speed, self.steer(target))
        self.get_logger().info(
            f'{self.state} {seen} | wheel {self.steer_deg:+5.1f} -> {target:+.0f}',
            throttle_duration_sec=0.5)


# ================= main =================
def main():
    p = argparse.ArgumentParser(description='AGV: out, round a column, back to the start')
    p.add_argument('--max-run', type=float, default=900.0, help='hard time limit, s')
    p.add_argument('--radius', type=float, default=2.0,
                   help='circle round the column centre, m (min turning radius is ~1.3)')
    p.add_argument('--side', choices=('auto', 'left', 'right'), default='auto',
                   help='which way to turn round the column')
    p.add_argument('--find-range', type=float, default=6.0,
                   help='look for a column up to this far ahead (m)')
    p.add_argument('--find-scans', type=int, default=5,
                   help='scans in a row that must show the same column')
    p.add_argument('--find-timeout', type=float, default=15.0)
    p.add_argument('--column-bearing', type=float, default=None, metavar='DEG',
                   help='only take a column within 10 deg of this bearing (+ = left); '
                        'default: the nearest one')
    p.add_argument('--lidar-x', type=float, default=0.6,
                   help='lidar position ahead of the rear axle (m) — MEASURE IT')
    p.add_argument('--clearance', type=float, default=0.75,
                   help='planned path must stay this far from everything else (m)')
    p.add_argument('--lookahead', type=float, default=1.2, help='pure-pursuit look-ahead, m')
    p.add_argument('--max-xte', type=float, default=1.0,
                   help='halt if this far off the path (m)')
    p.add_argument('--arrive-m', type=float, default=0.15,
                   help='stop when this much path is left (m)')
    p.add_argument('--stop-distance', type=float, default=1.2,
                   help='stop if anything is this close ahead (m)')
    p.add_argument('--side-clear', type=float, default=0.8,
                   help='stop if the turn-side front quadrant is closer than this (m)')
    p.add_argument('--half-width', type=float, default=0.55,
                   help='half the corridor width (0.8 m track + margin)')
    p.add_argument('--resume-s', type=float, default=2.0,
                   help='blocked path must stay clear this long before moving again')
    p.add_argument('--resume-margin', type=float, default=0.4)
    p.add_argument('--hold-timeout', type=float, default=30.0,
                   help='with --reverse-s 0: end the run after being blocked this long (s)')
    p.add_argument('--stall-s', type=float, default=5.0,
                   help='drive commanded this long with the wheel not turning = blocked (s)')
    p.add_argument('--reverse-s', type=float, default=3.0,
                   help='length of a reverse move, s. 0 = never reverse')
    p.add_argument('--reverse-after', type=float, default=3.0,
                   help='stay blocked this long before backing up (s; outlasts the '
                        '2 s brake pulse)')
    p.add_argument('--reverse-check-s', type=float, default=1.5,
                   help='a reverse with the wheel not turning over this long is ended (s)')
    p.add_argument('--max-escapes', type=int, default=4,
                   help='reverse attempts without progress before giving up')
    p.add_argument('--escape-stop', type=float, default=0.7,
                   help='stop distance for the forward leg after a reverse that '
                        'could not move (m)')
    p.add_argument('--detour-m', type=float, default=1.3,
                   help='pass an obstacle this far to one side of it (m)')
    p.add_argument('--skip-m', type=float, default=2.0,
                   help='re-join the path where it is this far past the obstacle (m)')
    p.add_argument('--detour-xte', type=float, default=0.5,
                   help='extra off-path allowance while getting round an obstacle (m)')
    p.add_argument('--steer-lock-deg', type=float, default=35.0,
                   help='keep below the bridge steer_max_deg (45)')
    p.add_argument('--steer-tol-deg', type=float, default=3.0)
    p.add_argument('--steer-rearm-deg', type=float, default=5.0)
    p.add_argument('--speed', type=float, default=0.5,
                   help='linear.x magnitude (bridge is fixed-speed)')
    p.add_argument('--m-per-count', type=float, default=HALL_M_PER_COUNT)
    p.add_argument('--forward-bearing', type=float, default=-180.0)
    p.add_argument('--ignore-closer-than', type=float, default=0.12)
    p.add_argument('--noise-reject', type=int, default=2)
    p.add_argument('--camera', choices=('required', 'off'), default='required')
    p.add_argument('--depth-topic', default='/oak/stereo/image_raw')
    p.add_argument('--cam-stale-s', type=float, default=1.5)
    p.add_argument('--yes', action='store_true', help='skip the confirmation prompt')
    p.add_argument('--dry-run', action='store_true')
    a = p.parse_args()

    print('=' * 70)
    print('  AGV COLUMN LAP  ' + ('(reverses BLIND when blocked — keep clear behind)'
                                  if a.reverse_s > 0 else '(forward only — never reverses)'))
    print(f'  circle {a.radius:.1f} m | column {a.radius + 0.8:.1f}-{a.find_range:.1f} m ahead | '
          f'camera {a.camera} | lidar {a.lidar_x:.2f} m ahead of the rear axle')
    print(f'  stop <= {a.stop_distance:.2f} m ahead | turn-side clear > {a.side_clear:.2f} m | '
          f'off-path limit {a.max_xte:.1f} m | limit {a.max_run:.0f} s')
    print(f'  reverse {a.reverse_s:.1f} s after {a.reverse_after:.1f} s blocked | '
          f'{a.max_escapes} attempts | forward stall {a.stall_s:.1f} s')
    if a.dry_run:
        print('  *** DRY RUN — finds the column and plans, commands no motion ***')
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

    node = Lap(a)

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
        cnt, tr, inv, mis, rate, st = node.hall.snapshot()
        print(f'\nRESULT: {node.result or "shutdown"}  ({node.n_stops} stops, '
              f'{node.n_stalls} stalls, {node.n_reverses} reverses)', flush=True)
        print(f'  driven {node.dist:.2f} m | end position {node.x:+.2f} {node.y:+.2f} m | '
              f'max off-path {node.max_xte:.2f} m | nearest to column centre '
              f'{"--" if node.min_col is None else f"{node.min_col:.2f} m"} | IMU sign '
              f'{"not determined" if node.sign is None else ("+ = left" if node.sign > 0 else "+ = right")}'
              f' | halls missed {mis}', flush=True)
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
