#!/usr/bin/env python3
"""
============================================================
PROJECT AEGIS — MAP LAP (round a column on the SLAM map, and back)
============================================================
Drives from where it stands, once round a column at a known map
position (anticlockwise, column on the left), and back to where it
started. Position and heading come from the SLAM map (TF map ->
base_link: slam_toolbox + rf2o, from aegis_mapping.launch.py).
No halls, no IMU, no camera.

PATH (rear-axle point, built at the start)
  1 straight from the start to the tangent point on a circle of
    --radius round the column
  2 anticlockwise arc round the column until the AGV is on the
    column's west side, heading south (the far side first)
  3 right-hand arc of --exit-radius onto a straight ...
  4 ... back to the start. It ends with the front lidar (base_link)
    where it started, facing roughly back the way it came.
  The AGV follows it with pure pursuit (--lookahead) on the map pose.
  It does NOT halt for being off the path: it keeps steering back.

SAFETY (kept on purpose — CLAUDE.md rule 0.2)
  * path checked against the live /map with the AGV's footprint
    before moving; refuses if the footprint would touch a wall
  * refuses to start if the first leg is more than --start-heading-max
    off the AGV's heading (it cannot turn on the spot)
  * anything inside --stop-distance in the corridor ahead (or on the
    turning side): stop, wait, go on when clear; halt after
    --hold-timeout
  * NEVER reverses
  * a stall (map pose still for --stall-s while driving): stop for
    --restart-pause-s, drive off again; halt after --max-restarts
  * halts on: stale scan / bridge status / map pose, map pose jumping
    (localisation fault), the map turning the opposite way to the
    wheel (frame sign wrong),
    bridge E-stop, steering fault or dead steering, bridge in
    proportional mode, --max-run
  * Ctrl-C stops the AGV. E-stop from another terminal:
      ros2 topic pub --once /agv/estop std_msgs/msg/Bool "{data: true}"

PREREQUISITES (all running)
  ros2 launch ~/aegis_agv/launch/aegis_mapping.launch.py
  agv_motor_bridge.py (defaults = fixed-speed)

USAGE
  python3 agv_map_lap.py --dry-run [--plot FILE.png]   # plan + checks, no motion
  python3 agv_map_lap.py
  python3 agv_map_lap.py --col-x 5.30 --col-y 1.64 --radius 1.8
============================================================
"""

import argparse
import json
import math
import signal
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import tf2_ros

from agv_roam import (scan_xy, corridor_min, side_min, steer_cmd, overdriven,
                      START_ALIGN_DEG, STEER_DEAD_S, STEER_DEAD_DEG, TURN_MAX_S)

WHEELBASE_M = 0.9
FOOT_X = (-1.00, 0.12)      # body in base_link x (same box agv_scan_merger.py drops)
FOOT_HALF_W = 0.50
STEER_QUANT_DEG = 2.0       # pure-pursuit wheel target is rounded to this
BRAKE_PULSE_S = 2.2         # stand at least this long in a hold (outlasts the 2 s brake pulse)
WRONG_WAY_M = 0.6           # travel with the wheel over before judging the turn sign
WRONG_WAY_DEG = 8.0         # map heading this far the opposite way to the wheel: halt
JUMP_M = 0.5                # map pose moving this much between two looks: localisation fault
STALL_MOVE_M = 0.10         # moved less than this over --stall-s while driving: halt


# ---------------- pure logic (tested in tests/test_map_lap.py) ----------------
def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _arc(c, r, phi0, sweep, spacing):
    """Points on a circle centre c, radius r, from angle phi0 through sweep (signed,
    + = anticlockwise), end excluded."""
    n = max(2, int(abs(sweep) * r / spacing))
    ang = phi0 + np.linspace(0.0, sweep, n, endpoint=False)
    return c + r * np.stack([np.cos(ang), np.sin(ang)], axis=1)


def _line(p, q, spacing):
    n = max(2, int(np.hypot(*(q - p)) / spacing))
    return p + np.outer(np.linspace(0.0, 1.0, n, endpoint=False), q - p)


def lap_path(p0, col, radius, exit_radius, end, spacing=0.05):
    """Rear-axle path: p0 -> tangent onto an anticlockwise circle round col ->
    round to the column's west side (heading south) -> right-hand arc of
    exit_radius -> straight to end. Returns (Nx2 path, final heading rad)."""
    p0, col, end = (np.asarray(v, dtype=float) for v in (p0, col, end))
    v = p0 - col
    d = float(np.hypot(*v))
    if d <= radius + 0.3:
        raise ValueError(f'start is {d:.2f} m from the column, needs > {radius + 0.3:.2f} m')
    # entry tangent of an anticlockwise circle: centre->point angle = bearing(col->p0) + acos(r/d)
    phi_in = math.atan2(v[1], v[0]) + math.acos(radius / d)
    t1 = col + radius * np.array([math.cos(phi_in), math.sin(phi_in)])
    phi_w = math.pi                                     # west side: heading south
    sweep = (phi_w - phi_in) % (2.0 * math.pi)
    if sweep < math.pi:                                 # always go round the far side
        sweep += 2.0 * math.pi
    w = col + np.array([-radius, 0.0])
    c2 = w + np.array([-exit_radius, 0.0])              # right turn from heading south
    u = end - c2
    d2 = float(np.hypot(*u))
    if d2 <= exit_radius + 0.05:
        raise ValueError('end point is inside the exit turn — move the start further '
                         'from the column')
    # exit tangent of a clockwise circle: centre->point angle = bearing(c2->end) + acos(r/d)
    phi_out = math.atan2(u[1], u[0]) + math.acos(exit_radius / d2)
    sweep2 = -((0.0 - phi_out) % (2.0 * math.pi))       # clockwise from angle 0 (point w)
    t2 = c2 + exit_radius * np.array([math.cos(phi_out), math.sin(phi_out)])
    path = np.vstack([_line(p0, t1, spacing),
                      _arc(col, radius, phi_in, sweep, spacing),
                      _arc(c2, exit_radius, 0.0, sweep2, spacing),
                      _line(t2, end, spacing),
                      end[None, :]])
    h_end = math.atan2(end[1] - t2[1], end[0] - t2[0])
    return path, h_end


def plan(base0, yaw0, col, radius, exit_radius, axle_x, home=None, spacing=0.05):
    """Path for the rear axle from the AGV's base_link pose, ending with base_link
    at home (default: base0). Returns (path, end_rear, final heading)."""
    p0 = np.asarray(base0, dtype=float) + axle_x * np.array([math.cos(yaw0), math.sin(yaw0)])
    b0 = np.asarray(base0 if home is None else home, dtype=float)
    end = p0.copy()
    h = yaw0
    for _ in range(4):                                  # end depends on the final heading
        path, h = lap_path(p0, col, radius, exit_radius, end, spacing)
        end = b0 + axle_x * np.array([math.cos(h), math.sin(h)])
    path, h = lap_path(p0, col, radius, exit_radius, end, spacing)
    return path, end, h


def cumlen(path):
    return np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(path, axis=0).T))])


def headings(path):
    d = np.diff(path, axis=0)
    h = np.arctan2(d[:, 1], d[:, 0])
    return np.concatenate([h, h[-1:]])


def footprint_clearance(path, occ_xy, axle_x, step=2):
    """Smallest distance (m) from any occupied map point to the AGV body box at
    every step-th path pose (rear-axle poses). 0 = overlap. None = no map points."""
    if occ_xy is None or len(occ_xy) == 0:
        return None, None
    x0, x1 = FOOT_X[0] - axle_x, FOOT_X[1] - axle_x     # body box in rear-axle frame
    hs = headings(path)
    best, at = 1e9, None
    for i in range(0, len(path), step):
        p, h = path[i], hs[i]
        rel = occ_xy - p
        near = rel[np.abs(rel).max(axis=1) < 3.0]
        if near.size == 0:
            continue
        c, s = math.cos(h), math.sin(h)
        px = near[:, 0] * c + near[:, 1] * s
        py = -near[:, 0] * s + near[:, 1] * c
        dx = np.maximum(np.maximum(x0 - px, px - x1), 0.0)
        dy = np.maximum(np.abs(py) - FOOT_HALF_W, 0.0)
        m = float(np.hypot(dx, dy).min())
        if m < best:
            best, at = m, i
    return (None, None) if at is None else (best, at)


class Tracker:
    """Pure pursuit along a fixed path with a forward-only progress index, so a
    path that comes back near itself is not short-cut."""

    def __init__(self, path, lookahead, lock_deg, window_m=3.0, arrive_m=0.25):
        self.path = path
        self.s = cumlen(path)
        self.ld = lookahead
        self.lock = lock_deg
        self.window = window_m
        self.arrive = arrive_m
        self.idx = 0
        self.xte = 0.0

    def remaining(self):
        return float(self.s[-1] - self.s[self.idx])

    def update(self, rear, yaw):
        """rear = rear-axle (x, y), yaw rad. Returns (wheel target deg, done)."""
        p, s = self.path, self.s
        hi = int(np.searchsorted(s, s[self.idx] + self.window)) + 1
        seg = p[self.idx:hi]
        d = np.hypot(seg[:, 0] - rear[0], seg[:, 1] - rear[1])
        k = int(np.argmin(d))
        self.idx += k
        self.xte = float(d[k])
        if self.remaining() <= self.arrive:
            return 0.0, True
        j = int(np.searchsorted(s, s[self.idx] + self.ld))
        j = min(j, len(p) - 1)
        dx, dy = p[j, 0] - rear[0], p[j, 1] - rear[1]
        c, sn = math.cos(yaw), math.sin(yaw)
        lx, ly = dx * c + dy * sn, -dx * sn + dy * c
        L = max(math.hypot(lx, ly), 0.3)
        if lx < 0.0 and self.idx >= len(p) - 2:        # past the end
            return 0.0, True
        delta = math.degrees(math.atan2(2.0 * WHEELBASE_M * ly / L, L))
        delta = max(-self.lock, min(self.lock, delta))
        return round(delta / STEER_QUANT_DEG) * STEER_QUANT_DEG, False


# ---------------- node ----------------
class MapLap(Node):

    def __init__(self, a):
        super().__init__('agv_map_lap')
        self.a = a
        self.clock = time.monotonic
        self.state = 'WAIT'
        self.resume = None
        self.result = None
        self.t_state = self.clock()
        self.t_start = None

        self.xy = None
        self.scan_t = 0.0
        self.steer_deg = None
        self.steer_rate = 0.0
        self.steer_fault = None
        self.estopped = False
        self.target_v = self.v_fwd = self.v_rev = None
        self.status_t = 0.0
        self.grid = None

        self.pose = None            # base_link (x, y, yaw) in map
        self.pose_t = 0.0           # monotonic time of the last fresh pose
        self.pose_age = None        # s, TF stamp age
        self.base0 = None
        self.trk = None
        self.dist = 0.0
        self.n_stops = 0
        self.n_restarts = 0
        self.max_xte = 0.0
        self.target = 0.0
        self.holding = False
        self.steer_ang = 0.0
        self.steer_since = 0.0
        self.steer_from = 0.0
        self.clear_since = None
        self.ww = None              # wrong-way window: [sign, metres, yaw0]
        self.stall = []             # (t, x, y) while driving

        self.tfb = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfb, self)
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos)
        self.create_subscription(String, '/agv/status', self.on_status, 10)
        mq = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, mq)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(1.0 / 20.0, self.tick)

    # ================= inputs =================
    def on_scan(self, msg):
        lo = max(msg.range_min, self.a.ignore_closer_than)
        self.xy = scan_xy(msg.ranges, msg.angle_min, msg.angle_increment,
                          self.a.forward_bearing, lo, msg.range_max)
        self.scan_t = self.clock()

    def on_status(self, msg):
        try:
            s = json.loads(msg.data)
        except Exception:
            return
        self.steer_deg = s.get('steer_angle_deg')
        self.steer_rate = s.get('steer_rate_dps') or 0.0
        self.steer_fault = s.get('steer_fault')
        self.estopped = bool(s.get('estopped'))
        self.target_v = s.get('target_v')
        self.v_fwd = s.get('drive_v_forward')
        self.v_rev = s.get('drive_v_reverse')
        self.status_t = self.clock()

    def on_map(self, msg):
        self.grid = msg

    def occupied_xy(self):
        g = self.grid
        if g is None:
            return None
        w, h, res = g.info.width, g.info.height, g.info.resolution
        a = np.asarray(g.data, dtype=np.int16).reshape(h, w)
        r, c = np.nonzero(a >= 65)
        ox, oy = g.info.origin.position.x, g.info.origin.position.y
        return np.stack([ox + (c + 0.5) * res, oy + (r + 0.5) * res], axis=1)

    def read_pose(self):
        """Fresh map -> base_link from TF. Returns False on a localisation fault."""
        try:
            t = self.tfb.lookup_transform('map', 'base_link', Time())
        except Exception:
            return True
        st = Time.from_msg(t.header.stamp)
        self.pose_age = (self.get_clock().now() - st).nanoseconds * 1e-9
        tr, q = t.transform.translation, t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        new = (tr.x, tr.y, yaw)
        if self.pose is not None and new[:2] != self.pose[:2]:
            step = math.hypot(new[0] - self.pose[0], new[1] - self.pose[1])
            if step > JUMP_M and self.state not in ('WAIT',):
                self.halt(f'map pose jumped {step:.2f} m in one update — localisation fault')
                return False
            if self.state in ('FOLLOW',):
                self.dist += step
        if self.pose is None or new != self.pose:
            self.pose_t = self.clock()
        self.pose = new
        return True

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
        self.t_state = self.clock()
        self.holding = False
        self.clear_since = None
        self.stall = []
        self.ww = None
        self.get_logger().info(f'--> {state}')

    def steer(self, target):
        if target != self.target:
            self.target = target
            self.holding = False
        ang, self.holding = steer_cmd(target, self.steer_deg, self.steer_rate,
                                      self.holding, self.a.steer_tol_deg,
                                      self.a.steer_rearm_deg)
        if ang == 0.0 or ang != self.steer_ang:
            self.steer_since = self.clock()
            self.steer_from = self.steer_deg
        self.steer_ang = ang
        return ang

    def rear(self):
        x, y, yaw = self.pose
        return (x + self.a.axle_x * math.cos(yaw), y + self.a.axle_x * math.sin(yaw)), yaw

    def blocked(self, x, y, ahead, margin=0.0):
        if ahead <= self.a.stop_distance + margin:
            return 'ahead'
        if abs(self.target) >= 15.0:
            side = 1.0 if self.target > 0 else -1.0
            s = side_min(x, y, side, self.a.noise_reject)
            if s is not None and s <= self.a.side_clear:
                return 'turn side'
        return None

    # ================= start =================
    def start(self, now):
        a = self.a
        bx, by, yaw = self.pose
        col = np.array([a.col_x, a.col_y])
        try:
            home = None if a.home_x is None else (a.home_x, a.home_y)
            path, end, h_end = plan((bx, by), yaw, col, a.radius, a.exit_radius, a.axle_x,
                                    home)
        except ValueError as e:
            self.halt(f'cannot plan: {e}')
            return
        self.base0 = (bx, by) if a.home_x is None else (a.home_x, a.home_y)
        hs = headings(path)
        off = math.degrees(wrap_pi(hs[0] - yaw))
        c, s = math.cos(yaw), math.sin(yaw)
        rel = col - np.array([bx, by])
        ahead_m, left_m = rel[0] * c + rel[1] * s, -rel[0] * s + rel[1] * c
        occ = self.occupied_xy()
        clr, at = footprint_clearance(path, occ, a.axle_x)
        L = cumlen(path)[-1]
        front = corridor_min(self.xy[0], self.xy[1], a.half_width, a.noise_reject)
        f = lambda v: '--' if v is None else f'{v:.2f} m'
        self.get_logger().info(
            f'START base_link ({bx:+.2f}, {by:+.2f}) heading {math.degrees(yaw):+.0f} deg '
            f'(map) | column ({a.col_x:+.2f}, {a.col_y:+.2f}) = {ahead_m:.2f} m ahead, '
            f'{abs(left_m):.2f} m {"LEFT" if left_m >= 0 else "RIGHT"} of the front lidar')
        self.get_logger().info(
            f'PLAN {L:.1f} m (~{L / a.speed_mps:.0f} s at {a.speed_mps:.2f} m/s): radius '
            f'{a.radius:.1f} m round the column (anticlockwise), exit turn {a.exit_radius:.1f} m, '
            f'ends facing {math.degrees(h_end):+.0f} deg | first leg {off:+.0f} deg off the '
            f'heading | footprint clearance to the map {f(clr)}'
            + ('' if at is None else f' (at {cumlen(path)[at]:.1f} m along)')
            + f' | lidar ahead {f(front)} | wheel {self.steer_deg:+.1f} deg | map pose age '
              f'{self.pose_age:.2f} s')
        if a.plot:
            self.plot(path, occ, col, end)
        if occ is None:
            self.halt('no /map received — cannot check the path against the walls')
            return
        if clr is not None and clr < a.min_clearance:
            self.halt(f'path footprint comes within {clr:.2f} m of the map at '
                      f'{cumlen(path)[at]:.1f} m along (need {a.min_clearance:.2f} m)')
            return
        if abs(off) > a.start_heading_max:
            self.halt(f'first leg is {off:+.0f} deg off the AGV heading (max '
                      f'{a.start_heading_max:.0f}) — point the AGV at the column\'s south side')
            return
        if a.dry_run:
            self.halt('dry run — plan checked, no motion')
            return
        self.trk = Tracker(path, a.lookahead, a.steer_lock_deg)
        self.t_start = now
        self.goto('ALIGN' if abs(self.steer_deg) > START_ALIGN_DEG else 'FOLLOW')

    def plot(self, path, occ, col, end):
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
        except Exception as e:
            self.get_logger().warn(f'no plot: {e}')
            return
        fig, ax = plt.subplots(figsize=(10, 7))
        if occ is not None:
            ax.plot(occ[:, 0], occ[:, 1], 'k.', ms=1)
        ax.plot(path[:, 0], path[:, 1], 'b-', lw=1, label='rear axle path')
        x0, x1 = FOOT_X[0] - self.a.axle_x, FOOT_X[1] - self.a.axle_x
        hs = headings(path)
        for i in range(0, len(path), 20):
            c, s = math.cos(hs[i]), math.sin(hs[i])
            box = np.array([[x0, -FOOT_HALF_W], [x1, -FOOT_HALF_W], [x1, FOOT_HALF_W],
                            [x0, FOOT_HALF_W], [x0, -FOOT_HALF_W]])
            pts = path[i] + box @ np.array([[c, s], [-s, c]])
            ax.plot(pts[:, 0], pts[:, 1], 'c-', lw=0.4)
        ax.plot(*col, 'r+', ms=12, label='column')
        ax.plot(*self.pose[:2], 'go', label='start (front lidar)')
        ax.plot(*self.base0, 'ms', mfc='none', label='home (front lidar)')
        ax.plot(*end, 'mx', label='end (rear axle)')
        ax.set_aspect('equal')
        ax.legend(loc='upper right', fontsize=8)
        ax.grid(True, lw=0.3)
        fig.savefig(self.a.plot, dpi=110, bbox_inches='tight')
        self.get_logger().info(f'plan plotted to {self.a.plot}')

    # ================= loop =================
    def tick(self):
        if self.state == 'DONE':
            self.drive(0.0, 0.0)
            return
        a = self.a
        now = self.clock()
        if not self.read_pose():
            return

        if self.state == 'WAIT':
            self.drive(0.0, 0.0)
            missing = []
            if now - self.scan_t > 0.5:
                missing.append('/scan (scan merger)')
            if now - self.status_t > 0.5 or self.steer_deg is None:
                missing.append('/agv/status (agv_motor_bridge.py)')
            if self.pose is None or self.pose_age is None or self.pose_age > a.pose_stale_s:
                missing.append('map -> base_link TF (slam_toolbox + rf2o)')
            if self.grid is None:
                missing.append('/map')
            if missing:
                self.get_logger().warn('waiting for: ' + ', '.join(missing),
                                       throttle_duration_sec=2.0)
                if now - self.t_state > 30.0:
                    self.halt('missing: ' + ', '.join(missing))
                return
            self.start(now)
            return

        # ---------- guards, every tick ----------
        if now - self.t_start > a.max_run:
            self.halt(f'time limit {a.max_run:.0f} s'); return
        if now - self.scan_t > 0.5:
            self.halt('scan stale'); return
        if now - self.status_t > 0.5:
            self.halt('bridge status stale'); return
        if self.pose_age is None or self.pose_age > a.pose_stale_s:
            self.halt(f'map pose stale ({self.pose_age} s)'); return
        if self.estopped:
            self.halt('bridge is E-stopped'); return
        if self.steer_fault:
            self.halt(f'steering fault: {self.steer_fault}'); return
        if overdriven(self.target_v, self.v_fwd, self.v_rev):
            self.halt(f'bridge is targeting {self.target_v:.2f} V — it is in proportional '
                      f'mode. Restart agv_motor_bridge.py without fixed_speed:=false'); return
        if self.steer_deg is None:
            self.halt('no wheel angle from the bridge'); return
        if abs(self.steer_deg) > a.steer_lock_deg + 25.0:
            self.halt(f'wheel at {self.steer_deg:+.1f} deg — outside the steering range, '
                      f're-home'); return
        if (self.steer_ang and now - self.steer_since > STEER_DEAD_S
                and abs(self.steer_deg - self.steer_from) < STEER_DEAD_DEG):
            self.halt(f'steering not responding — wheel still at {self.steer_deg:+.1f} deg '
                      f'after {STEER_DEAD_S:.1f} s. Check the 24 V supply / BTS7960.'); return

        t_in = now - self.t_state
        x, y = self.xy
        front = corridor_min(x, y, a.half_width, a.noise_reject)
        ahead = 99.0 if front is None else front
        rear, yaw = self.rear()
        trk = self.trk
        seen = (f'pos ({self.pose[0]:+.2f}, {self.pose[1]:+.2f}) hdg '
                f'{math.degrees(yaw):+4.0f} | {trk.s[trk.idx]:4.1f}/{trk.s[-1]:.1f} m along, '
                f'off path {trk.xte:.2f} m | lidar {"  -- " if front is None else f"{front:5.2f}"}'
                f' | wheel {self.steer_deg:+5.1f} -> {self.target:+.0f}')

        if self.state == 'ALIGN':
            self.drive(0.0, self.steer(0.0))
            if self.holding or t_in > TURN_MAX_S:
                self.goto('FOLLOW')
            return

        if self.state == 'RESTART':
            self.steer_ang = 0.0
            self.drive(0.0, 0.0)
            if t_in >= a.restart_pause_s:
                self.goto('FOLLOW')
            return

        if self.state == 'HOLD':
            self.steer_ang = 0.0
            self.drive(0.0, 0.0)
            if self.blocked(x, y, ahead, a.resume_margin) is None:
                if self.clear_since is None:
                    self.clear_since = now
                if now - self.clear_since >= a.resume_s and t_in >= BRAKE_PULSE_S:
                    self.goto('FOLLOW')
                    return
            else:
                self.clear_since = None
            if t_in > a.hold_timeout:
                self.halt(f'blocked for {a.hold_timeout:.0f} s — {seen}'); return
            self.get_logger().info(f'HOLD {seen}', throttle_duration_sec=1.0)
            return

        # ---------- FOLLOW ----------
        target, done = trk.update(rear, yaw)
        self.max_xte = max(self.max_xte, trk.xte)
        if done:
            self.drive(0.0, 0.0)
            bx, by = self.base0
            back = math.hypot(self.pose[0] - bx, self.pose[1] - by)
            self.halt(f'lap complete — front lidar {back:.2f} m from where it started, '
                      f'{self.dist:.1f} m driven')
            return
        why = self.blocked(x, y, ahead)
        if why:
            self.drive(0.0, 0.0)
            self.get_logger().warn(f'STOP ({why}) — {seen}')
            self.n_stops += 1
            self.goto('HOLD')
            return

        # map heading must turn the same way as the wheel
        sgn = 0 if abs(self.steer_deg) < 12.0 else (1 if self.steer_deg > 0 else -1)
        if sgn == 0 or self.ww is None or self.ww[0] != sgn:
            self.ww = [sgn, self.dist, yaw]
        elif self.dist - self.ww[1] >= WRONG_WAY_M:
            turned = math.degrees(wrap_pi(yaw - self.ww[2]))
            if turned * sgn < -WRONG_WAY_DEG:
                self.halt(f'map heading turned {turned:+.0f} deg with the wheel '
                          f'{"left" if sgn > 0 else "right"} — map/TF sign is wrong'); return
            self.ww = [sgn, self.dist, yaw]

        # driving but the map pose is not moving
        self.stall.append((now, self.pose[0], self.pose[1]))
        while len(self.stall) > 1 and now - self.stall[1][0] >= a.stall_s:
            self.stall.pop(0)
        t0, x0, y0 = self.stall[0]
        if now - t0 >= a.stall_s:
            moved = math.hypot(self.pose[0] - x0, self.pose[1] - y0)
            if moved < STALL_MOVE_M:
                if self.n_restarts >= a.max_restarts:
                    self.halt(f'not moving: {moved:.2f} m in {a.stall_s:.0f} s of drive, '
                              f'{self.n_restarts} restarts used — {seen}'); return
                self.n_restarts += 1
                self.drive(0.0, 0.0)
                self.get_logger().warn(f'STALL ({moved:.2f} m in {a.stall_s:.0f} s) — stop '
                                       f'{a.restart_pause_s:.0f} s and drive off again '
                                       f'({self.n_restarts}/{a.max_restarts}) — {seen}')
                self.goto('RESTART')
                return

        self.drive(a.speed, self.steer(target))
        self.get_logger().info(f'FOLLOW {seen}', throttle_duration_sec=0.5)


# ================= main =================
def build_parser():
    p = argparse.ArgumentParser(description='AGV: once round a column on the SLAM map and back')
    p.add_argument('--col-x', type=float, default=5.30, help='column centre, map x (B)')
    p.add_argument('--col-y', type=float, default=1.64, help='column centre, map y (B)')
    p.add_argument('--radius', type=float, default=1.8, help='rear-axle radius round the column, m')
    p.add_argument('--exit-radius', type=float, default=1.5, help='turn back onto the start line, m')
    p.add_argument('--axle-x', type=float, default=-0.9,
                   help='rear axle in base_link x (base_link = front lidar), m')
    p.add_argument('--lookahead', type=float, default=1.2, help='pure-pursuit look-ahead, m')
    p.add_argument('--speed-mps', type=float, default=0.27, help='for the time estimate only')
    p.add_argument('--min-clearance', type=float, default=0.15,
                   help='refuse if the body box passes nearer the map than this, m')
    p.add_argument('--start-heading-max', type=float, default=45.0,
                   help='refuse if the first leg is this far off the heading, deg')
    p.add_argument('--pose-stale-s', type=float, default=0.6)
    p.add_argument('--stall-s', type=float, default=8.0,
                   help='driving this long with the map pose still = halt')
    p.add_argument('--max-restarts', type=int, default=3,
                   help='after a stall: stop, pause, drive off again this many times, then halt')
    p.add_argument('--restart-pause-s', type=float, default=3.0,
                   help='stand this long before driving off after a stall (> the 2 s brake pulse)')
    p.add_argument('--home-x', type=float, default=None,
                   help='end with the front lidar here (map x); default = where it starts')
    p.add_argument('--home-y', type=float, default=None)
    p.add_argument('--max-run', type=float, default=300.0, help='hard time limit, s')
    p.add_argument('--stop-distance', type=float, default=1.0,
                   help='stop for anything this near ahead (lidar), m')
    p.add_argument('--side-clear', type=float, default=0.6,
                   help='the side being turned into must be clearer than this, m')
    p.add_argument('--half-width', type=float, default=0.55, help='half the stop corridor, m')
    p.add_argument('--resume-s', type=float, default=2.0)
    p.add_argument('--resume-margin', type=float, default=0.3)
    p.add_argument('--hold-timeout', type=float, default=60.0)
    p.add_argument('--steer-lock-deg', type=float, default=35.0)
    p.add_argument('--steer-tol-deg', type=float, default=3.0)
    p.add_argument('--steer-rearm-deg', type=float, default=5.0)
    p.add_argument('--speed', type=float, default=0.5,
                   help='cmd_vel linear.x (fixed-speed bridge: only the sign matters)')
    p.add_argument('--forward-bearing', type=float, default=0.0,
                   help='merged /scan is in base_link: forward = 0')
    p.add_argument('--ignore-closer-than', type=float, default=0.12)
    p.add_argument('--noise-reject', type=int, default=2)
    p.add_argument('--plot', default=None, metavar='FILE.png', help='save the plan over the map')
    p.add_argument('--yes', action='store_true', help='skip the confirmation prompt')
    p.add_argument('--dry-run', action='store_true')
    return p


def main():
    p = build_parser()
    a = p.parse_args()
    if a.radius < 1.3 or a.exit_radius < 1.3:
        p.error('radii below 1.3 m need more than the 35 deg steering lock')
    if (a.home_x is None) != (a.home_y is None):
        p.error('give both --home-x and --home-y')
    if a.speed <= 0.0:
        p.error('--speed must be positive (it never reverses)')

    print('=' * 70)
    print('  AGV MAP LAP  (SLAM pose, forward only — never reverses)')
    print(f'  column ({a.col_x:+.2f}, {a.col_y:+.2f}) map | radius {a.radius:.1f} m '
          f'anticlockwise | exit {a.exit_radius:.1f} m | back to the start')
    print(f'  stop <= {a.stop_distance:.2f} m ahead | no off-path halt | limit {a.max_run:.0f} s')
    if a.dry_run:
        print('  *** DRY RUN — plans and checks, commands no motion ***')
    print('=' * 70, flush=True)

    rclpy.init()
    if not a.dry_run:
        if not a.yes and input('Room clear of people and power within reach? '
                               '(yes/no): ').strip().lower() != 'yes':
            print('Aborting.')
            rclpy.shutdown()
            return
        for i in (3, 2, 1):
            print(f'  starting in {i} …', flush=True)
            time.sleep(1.0)

    node = MapLap(a)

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
        print(f'\nRESULT: {node.result or "shutdown"}  ({node.n_stops} stops, '
              f'{node.n_restarts} stall restarts)', flush=True)
        if node.pose is not None:
            print(f'  end pose ({node.pose[0]:+.2f}, {node.pose[1]:+.2f}) heading '
                  f'{math.degrees(node.pose[2]):+.0f} deg | driven {node.dist:.1f} m | max off '
                  f'path {node.max_xte:.2f} m', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
