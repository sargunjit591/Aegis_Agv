#!/usr/bin/env python3
"""
============================================================
PROJECT AEGIS — KEEP BESIDE A WHITE STRIP, U-TURN AWAY, DO IT AGAIN
============================================================
Image-reference lane keeping: no camera calibration needed.

    TEACH1  standing: find the strip in the Pi camera image (the operator
            parked the AGV where it should be), remember where it crosses
            image row Y_REF.
    LEG1    --leg m. Keep the strip at that image position: if the AGV
            slides toward the strip, the strip slides inward in the image
            -> heading reference turns away from it; the IMU heading
            change is subtracted first (a pure yaw shifts the whole image
            by f*tan(yaw)). Inner loop: IMU heading hold, smooth 5-deg
            wheel steps. Strip lost -> hold the IMU heading until it is back.
    STOP    throttle off --coast-lead m early, bridge brake pulse, stand
    STEER   wheel to --wheel-deg RIGHT standing (U-turn away from the strip)
    UTURN   arc until the IMU has turned 180 minus --uturn-coast-deg
    STOP / ALIGN (wheel to 0 standing)
    TEACH2  standing: strongest strip in view becomes the reference; none
            -> leg 2 is IMU-heading only
    LEG2    --leg m like LEG1
    STOP    done

Works with the strip on either side and any roughly forward-facing camera:
moving toward a strip always slides it toward the image centre.

SAFETY (on top of agv_leg_turn_leg.py's)
  * route check before moving: straight, U-turn right, straight back,
    AGV half-width + --route-margin, against the lidar scan
  * strip slid more than --cross-px toward the image centre (about
    --cross-px / 850 m closer at ~1 m) -> halt, do not cross it
  * camera stale > CAM_STALE_S on a leg -> halt
  * lidar --stop-distance ahead; right front quadrant in the U-turn
  * never reverses
  E-stop: ros2 topic pub --once /agv/estop std_msgs/msg/Bool "{data: true}"
  Claims GPIO 17/27/22 (halls) and the camera (/dev/video0).

USAGE
  python3 agv_strip_follow.py --dry-run          # teach + route check, no motion
  python3 agv_strip_follow.py --yes
============================================================
"""

import argparse
import json
import math
import signal
import threading
import time

import cv2
import lgpio
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from agv_roam import (scan_xy, corridor_min, side_min, steer_cmd, overdriven,
                      STEER_DEAD_S, STEER_DEAD_DEG, HALL_M_PER_COUNT)
from agv_timed_route import wrap180, turn_radius
from hall_odometry import HALL_A, HALL_B, HALL_C, HallCounterBC, find_header_chip
from pi_cam import PiCam, Rectifier, F_PX, OUT_W
from strip_vision import detect_strips_img, draw_img

AGV_W = 0.80
OFF_HEADING_DEG = 25.0
WRONG_WAY_DEG = 10.0
SETTLE_MIN_S = 2.4
SETTLE_STILL_S = 0.5
SETTLE_TIMEOUT_S = 12.0
STEER_STAND_S = 1.0
STEER_STAND_DEG = 2.0
STEER_PHASE_MAX_S = 6.0
STEER_DONE_DEG = 3.0
START_OK_DEG = 3.0         # was 8: a +5 deg start wheel ignored small fixes while rolling (run4)
CREEP_MAX_M = 0.4
STALL_S = 1.5
BACKWARD_M = 0.15
CAM_STALE_S = 1.0
TEACH_N = 8                 # sightings averaged standing still
TEACH_MAX_S = 6.0
TEACH_SPREAD_PX = 40        # taught positions must agree within this
Y_REF = 505                 # image row (of 648) the strip position is measured on
MATCH_GATE_PX = 150         # a sighting this close to the expected position is the strip
MATCH_SLOPE = 0.8           # and its slope dx/dy this close
X_ALPHA = 0.4               # smoothing on the measured position
K_LAT = 0.035               # heading reference deg per px of lateral image error
HREF_MAX = 8.0              # most the heading reference leaves the leg heading
K_HEAD = 1.5                # wheel deg per deg heading error
WHEEL_MAX_DEG = 12.0
WHEEL_STEP_DEG = 5.0
LOST_LOG_S = 1.5


class StripFollow(Node):

    def __init__(self, a, h, cam):
        super().__init__('agv_strip_follow')
        self.a = a
        self.cam = cam
        self.clock = time.monotonic
        self.state = 'WAIT'
        self.result = None
        self.t_state = self.clock()
        self.t_last = None
        self.drive_t = 0.0

        self.xy = None
        self.scan_t = 0.0
        self.steer_deg = None
        self.steer_rate = 0.0
        self.steer_fault = None
        self.estopped = False
        self.target_v = self.v_fwd = self.v_rev = None
        self.status_t = 0.0
        self.imu_yaw = None
        self.imu_last = None
        self.imu_t = 0.0
        self.sign = 1.0 if a.imu_sign == 'left' else -1.0
        self.heading = 0.0          # deg, + = left, since start
        self.want = 0.0             # leg heading (line direction)
        self.href = 0.0

        self.target = 0.0
        self.holding = False
        self.steer_ang = 0.0
        self.steer_since = 0.0
        self.steer_from = 0.0
        self.creeping = False

        self.hc = HallCounterBC(h, [HALL_A, HALL_B, HALL_C])
        self.leg_from = 0
        self.last_hall = 0
        self.last_hall_t = 0.0
        self.settle_hall = 0
        self.settle_since = 0.0
        self.after_settle = None
        self.leg_name = None
        self.report = []
        self.phase_heading0 = 0.0

        # strip reference (image space)
        self.teach = []
        self.ref = None             # dict(x, a, side, heading0) or None (IMU only)
        self.x_meas = None
        self.a_meas = None
        self.seen_t = 0.0
        self.sightings = 0
        self.max_toward = 0.0
        self.snaps = []             # (name, grey, strips)

        self.rect = None
        if a.cam_mount != 'none':
            import os
            path = a.cam_mount if os.path.isabs(a.cam_mount) else os.path.join(
                os.path.dirname(os.path.abspath(__file__)), a.cam_mount)
            self.rect = Rectifier(path)
            self.get_logger().info(f'camera rectified via {path}: virtual camera '
                                   f'{self.rect.yaw_deg:+.1f} deg yaw, upright')
        self.vis_lock = threading.Lock()
        self.vis = (None, [], None)
        self.vis_n = 0
        self.vis_stop = False
        threading.Thread(target=self.vision_loop, daemon=True).start()

        self.radius = turn_radius(a.wheel_deg)
        self.uturn_stop = 180.0 - a.uturn_coast_deg

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos)
        self.create_subscription(String, '/agv/status', self.on_status, 10)
        self.create_subscription(String, '/agv/imu', self.on_imu, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(1.0 / 20.0, self.tick)

    # ================= inputs =================
    def vision_loop(self):
        last = None
        while not self.vis_stop:
            t, g = self.cam.latest()
            if t is None or t == last:
                time.sleep(0.01)
                continue
            last = t
            try:
                if self.rect is not None:
                    g = self.rect(g)
                    st = detect_strips_img(g, valid=self.rect.valid)
                else:
                    st = detect_strips_img(g)
            except Exception as e:
                self.get_logger().error(f'strip detection: {e}', throttle_duration_sec=2.0)
                st = []
            with self.vis_lock:
                self.vis = (t, st, g)
                self.vis_n += 1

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

    def on_imu(self, msg):
        try:
            s = json.loads(msg.data)
        except Exception:
            return
        if s.get('ok') and s.get('yaw_deg') is not None:
            self.imu_yaw = float(s['yaw_deg'])
            self.imu_t = self.clock()

    # ================= output =================
    def drive(self, lin, ang=0.0):
        if ang == 0.0:
            self.steer_ang = 0.0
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
        self.creeping = False
        self.steer_ang = 0.0
        self.get_logger().info(f'--> {state}  (heading {self.heading:+.1f}, wheel '
                               f'{self.steer_deg:+.1f})')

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

    def hall(self):
        return self.hc.snapshot()[0]

    def leg_m(self):
        return (self.hall() - self.leg_from) * HALL_M_PER_COUNT

    def start_motion(self, state, name):
        self.leg_from = self.last_hall = self.hall()
        self.last_hall_t = self.clock()
        self.leg_name = name
        self.phase_heading0 = self.heading
        self.goto(state)

    def stop_then(self, nxt):
        for _ in range(3):
            self.drive(0.0, 0.0)
        self.settle_hall = self.hall()
        self.settle_since = self.clock()
        self.after_settle = nxt
        self.goto('SETTLE')

    # ================= strip logic =================
    def route_check(self):
        """Closest lidar return to the planned centre path (lidar frame):
        straight --leg, U-turn right of radius R, straight back."""
        a = self.a
        x, y = self.xy
        rr = np.hypot(x, y)
        keep = ~((rr < 1.0) & (x < 0.0))
        px, py = x[keep], y[keep]
        if px.size == 0:
            return None, None
        R = self.radius
        path = [(t, 0.0) for t in np.arange(0.3, a.leg, 0.2)]
        path += [(a.leg + R * math.sin(q), -R + R * math.cos(q)) for q in np.linspace(0, math.pi, 25)]
        path += [(a.leg - t, -2 * R) for t in np.arange(0.0, a.leg2 + 0.01, 0.2)]
        P = np.array(path)
        d = np.min(np.hypot(P[:, None, 0] - px[None], P[:, None, 1] - py[None]), axis=1)
        i = int(np.argmin(d))
        return float(d[i]), tuple(np.round(P[i], 1))

    def teach_step(self, vt, strips, grey, leg):
        """Collect sightings standing still. Returns 'wait', 'done' or a halt reason."""
        if vt is not None and vt > self.t_state and vt != getattr(self, '_teach_t', None):
            self._teach_t = vt
            pool = strips
            if leg == 1:
                # the operator parked with the strip on the LEFT
                pool = [s for s in strips if s['a'] * Y_REF + s['b'] < OUT_W * 0.6]
            if pool:
                s = pool[0]                     # strongest (sorted by contrast x length)
                self.teach.append((s['a'] * Y_REF + s['b'], s['a']))
                if len(self.snaps) < 4 and len(self.teach) == 1:
                    self.snaps.append((f'teach{leg}', grey, strips))
        if len(self.teach) >= TEACH_N:
            xs = [t[0] for t in self.teach]
            if np.ptp(xs) > TEACH_SPREAD_PX:
                return f'strip position unsteady standing still: {np.round(xs)}'
            x0 = float(np.median(xs))
            a0 = float(np.median([t[1] for t in self.teach]))
            side = 'left' if x0 < OUT_W / 2 else 'right'
            self.ref = dict(x=x0, a=a0, side=side, heading0=self.heading)
            self.x_meas, self.a_meas = x0, a0
            self.seen_t = self.clock()
            self.get_logger().info(f'TEACH{leg}: strip at x {x0:.0f} px on row {Y_REF} '
                                   f'(slope {a0:+.2f}), {side} side')
            return 'done'
        if self.clock() - self.t_state > TEACH_MAX_S:
            if leg == 1:
                return (f'no strip on the left in view standing still ({len(self.teach)} of '
                        f'{TEACH_N} sightings, {self.vis_n} frames)')
            self.ref = None
            self.get_logger().warn('TEACH2: no strip in view — leg 2 on the IMU heading only')
            return 'done'
        return 'wait'

    def lateral_px(self):
        """Image shift of the strip not explained by yaw: + = slid toward the
        image centre for a left strip / away from it for a right one."""
        yaw = self.heading - self.ref['heading0']
        return (self.x_meas - self.ref['x']) - F_PX * math.tan(math.radians(yaw))

    def track(self, vt, strips, grey, now):
        if self.ref is None or vt is None or vt == getattr(self, '_track_t', None):
            return None
        self._track_t = vt
        yaw = self.heading - self.ref['heading0']
        expect = self.x_meas + 0.0
        best, bd = None, 1e9
        for s in strips:
            x = s['a'] * Y_REF + s['b']
            d = abs(x - expect)
            if d < MATCH_GATE_PX and abs(s['a'] - self.a_meas) < MATCH_SLOPE and d < bd:
                best, bd = s, d
        if best is None:
            return None
        x = best['a'] * Y_REF + best['b']
        self.x_meas += X_ALPHA * (x - self.x_meas)
        self.a_meas += X_ALPHA * (best['a'] - self.a_meas)
        self.seen_t = now
        self.sightings += 1
        if self.sightings % 15 == 0 and len(self.snaps) < 8:
            self.snaps.append((f'{self.state.lower()}_{self.sightings}', grey, strips))
        return yaw

    # ================= loop =================
    def tick(self):
        a = self.a
        now = self.clock()
        dt = 0.0 if self.t_last is None else min(now - self.t_last, 0.2)
        self.t_last = now

        if self.state == 'DONE':
            self.drive(0.0, 0.0)
            return

        if self.state == 'WAIT':
            self.drive(0.0, 0.0)
            missing = []
            if now - self.scan_t > 0.5:
                missing.append('/scan')
            if now - self.status_t > 0.5 or self.steer_deg is None:
                missing.append('/agv/status')
            if now - self.imu_t > 0.5:
                missing.append('/agv/imu')
            if missing:
                self.get_logger().warn('waiting for: ' + ', '.join(missing),
                                       throttle_duration_sec=2.0)
                if now - self.t_state > 30.0:
                    self.halt('missing: ' + ', '.join(missing))
                return
            self.imu_last = self.imu_yaw
            self.goto('TEACH1')
            return

        # ---------- guards ----------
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
            self.halt('bridge in proportional mode — restart it with defaults'); return
        if self.steer_deg is None or abs(self.steer_deg) > 60.0:
            self.halt(f'wheel angle {self.steer_deg} — re-home'); return
        if (self.steer_ang and self.state not in ('ALIGN0', 'STEER', 'ALIGN1')
                and now - self.steer_since > STEER_DEAD_S
                and abs(self.steer_deg - self.steer_from) < STEER_DEAD_DEG):
            self.halt('steering not responding while driving'); return
        if self.drive_t > a.max_drive_s:
            self.halt(f'backstop: {a.max_drive_s:.0f} s of driving'); return
        if self.cam.error:
            self.halt(self.cam.error); return

        self.heading += self.sign * wrap180(self.imu_yaw - self.imu_last)
        self.imu_last = self.imu_yaw

        x, y = self.xy
        front = corridor_min(x, y, a.half_width, a.noise_reject)
        ahead = 99.0 if front is None else front
        d = self.leg_m()
        hall = self.hall()
        with self.vis_lock:
            vt, strips, grey = self.vis
        lat = None if self.ref is None else self.lateral_px()
        seen = (f'd {d:5.2f} | lidar {"  -- " if front is None else f"{front:5.2f}"} | heading '
                f'{self.heading:+6.1f} ref {self.href:+5.1f} | strip '
                f'{"--" if self.x_meas is None else f"{self.x_meas:4.0f}"} lat '
                f'{"--" if lat is None else f"{lat:+4.0f}"} px | wheel {self.steer_deg:+5.1f} '
                f'-> {self.target:+.0f}')

        # ---------- TEACH: standing ----------
        if self.state in ('TEACH1', 'TEACH2'):
            self.drive(0.0, 0.0)
            leg = 1 if self.state == 'TEACH1' else 2
            r = self.teach_step(vt, strips, grey, leg)
            if r == 'wait':
                return
            if r != 'done':
                self.halt(r); return
            if leg == 1:
                dist, where = self.route_check()
                self.get_logger().info(
                    f'route: closest lidar return {"--" if dist is None else f"{dist:.2f} m"} '
                    f'from the centre path at {where} (straight {a.leg:g} m, U-turn right '
                    f'R {self.radius:.2f} m, back)')
                if dist is not None and dist < AGV_W / 2 + a.route_margin:
                    self.halt(f'route blocked: lidar return {dist:.2f} m from the centre path at '
                              f'{where} (need {AGV_W / 2 + a.route_margin:.2f})'); return
                if a.dry_run:
                    self.halt('dry run — strip taught, route checked, no motion'); return
                self.want = 0.0
                self.goto('ALIGN0')
            else:
                self.want = self.heading
                self.start_motion('LEG2', 'leg 2')
            return

        moving_states = ('LEG1', 'UTURN', 'LEG2')
        if self.state in moving_states or self.creeping:
            if ahead <= a.stop_distance:
                self.halt(f'object {ahead:.2f} m ahead — {seen}'); return
            if hall != self.last_hall:
                self.last_hall, self.last_hall_t = hall, now
            elif now - self.last_hall_t > STALL_S and now - self.t_state > STALL_S:
                self.halt(f'wheels not turning for {STALL_S:.1f} s while driven — {seen}'); return
            if d < -BACKWARD_M:
                self.halt(f'wheels turning backwards ({d:+.2f} m) — {seen}'); return

        # ---------- SETTLE ----------
        if self.state == 'SETTLE':
            self.drive(0.0, 0.0)
            t_in = now - self.t_state
            if hall != self.settle_hall:
                self.settle_hall, self.settle_since = hall, now
            if t_in > SETTLE_TIMEOUT_S:
                self.halt(f'still rolling {SETTLE_TIMEOUT_S:.0f} s after the stop — {seen}'); return
            if t_in < SETTLE_MIN_S or now - self.settle_since < SETTLE_STILL_S:
                return
            self.report.append((self.leg_name, d, self.heading - self.phase_heading0,
                                self.heading, self.max_toward))
            self.get_logger().info(f'stood: {self.leg_name} {d:.3f} m, heading {self.heading:+.1f}')
            if self.after_settle == 'DONE':
                self.halt(f'DONE — {a.leg:g} m beside the strip, U-turn right, {a.leg2:g} m'); return
            self.goto(self.after_settle)
            return

        # ---------- standing steer phases ----------
        if self.state in ('ALIGN0', 'STEER', 'ALIGN1'):
            tgt = -a.wheel_deg if self.state == 'STEER' else 0.0
            t_in = now - self.t_state
            if (self.state == 'ALIGN0' and not self.creeping
                    and abs(self.steer_deg) <= START_OK_DEG):
                self.next_after_steer()
                return
            if self.holding or abs(self.steer_deg - tgt) <= STEER_DONE_DEG:
                self.drive(0.0, 0.0)
                if self.creeping:
                    nxt = {'ALIGN0': 'GO_LEG1', 'STEER': 'GO_UTURN', 'ALIGN1': 'GO_TEACH2'}[self.state]
                    self.leg_name = f'{self.state.lower()} creep'
                    self.stop_then(nxt)
                    return
                self.next_after_steer()
                return
            if t_in > STEER_PHASE_MAX_S:
                self.halt(f'{self.state}: wheel {self.steer_deg:+.1f}, wanted {tgt:+.0f} '
                          f'after {STEER_PHASE_MAX_S:.0f} s — steering motor / 24 V?'); return
            if self.creeping and d > CREEP_MAX_M:
                self.halt(f'{self.state}: crept {d:.2f} m while steering, wheel still '
                          f'{self.steer_deg:+.1f} — steering motor?'); return
            ang = self.steer(tgt)
            if (not self.creeping and t_in > STEER_STAND_S
                    and abs(self.steer_deg - self.steer_from) < STEER_STAND_DEG and ang != 0.0):
                self.get_logger().warn(f'{self.state}: wheel not moving standing — creeping')
                self.creeping = True
                self.leg_from = self.last_hall = hall
                self.last_hall_t = now
            if self.creeping:
                self.drive(a.creep_speed, ang)
                self.drive_t += dt
            else:
                self.drive(0.0, ang)
            self.get_logger().info(f'{self.state} {seen}', throttle_duration_sec=0.5)
            return

        if self.state.startswith('GO_'):
            self.next_after_steer(self.state)
            return

        # ---------- LEG1 / LEG2: keep the strip where it was taught ----------
        if self.state in ('LEG1', 'LEG2'):
            if self.ref is not None:
                if vt is None or now - vt > CAM_STALE_S:
                    self.halt(f'camera stale — {seen}'); return
                self.track(vt, strips, grey, now)
                lat = self.lateral_px()
                toward = lat if self.ref['side'] == 'left' else -lat
                self.max_toward = max(self.max_toward, toward)
                if toward > a.cross_px:
                    self.halt(f'strip {toward:.0f} px closer than taught — stopping before '
                              f'crossing it — {seen}'); return
                if now - self.seen_t < LOST_LOG_S:
                    # + toward = AGV slid toward the strip -> turn away from it
                    away = -1.0 if self.ref['side'] == 'left' else 1.0
                    self.href = max(-HREF_MAX, min(HREF_MAX, away * K_LAT * toward))
                else:
                    self.get_logger().warn(f'strip not seen for {now - self.seen_t:.1f} s — '
                                           f'holding heading', throttle_duration_sec=1.0)
            err = wrap180(self.want + self.href - self.heading)
            if abs(wrap180(self.want - self.heading)) > OFF_HEADING_DEG:
                self.halt(f'heading {self.heading:+.0f}, leg wants {self.want:+.0f} — {seen}'); return
            length = a.leg if self.state == 'LEG1' else a.leg2
            if d >= length - a.coast_lead:
                self.get_logger().info(f'throttle off at {d:.3f} m')
                self.stop_then('STEER' if self.state == 'LEG1' else 'DONE')
                return
            wheel = max(-WHEEL_MAX_DEG, min(WHEEL_MAX_DEG, K_HEAD * err))
            wheel = round(wheel / WHEEL_STEP_DEG) * WHEEL_STEP_DEG
            self.drive(a.speed, self.steer(wheel))
            self.drive_t += dt
            self.get_logger().info(f'{self.state} {seen}', throttle_duration_sec=0.5)
            return

        # ---------- UTURN: right, away from the strip ----------
        if self.state == 'UTURN':
            turned = -(self.heading - self.phase_heading0)
            if turned >= self.uturn_stop:
                self.get_logger().info(f'throttle off at {turned:.1f} deg turned')
                self.stop_then('ALIGN1')
                return
            if turned < -WRONG_WAY_DEG:
                self.halt(f'turning the wrong way: {turned:+.0f} deg'); return
            if d > a.uturn_max_m:
                self.halt(f'U-turn not done after {d:.1f} m: {turned:.0f} deg — {seen}'); return
            side = side_min(x, y, -1.0, a.noise_reject)
            if side is not None and side <= a.stop_distance:
                self.halt(f'object {side:.2f} m in the right front quadrant — {seen}'); return
            self.drive(a.speed, self.steer(-a.wheel_deg))
            self.drive_t += dt
            self.get_logger().info(f'UTURN {seen}', throttle_duration_sec=0.5)
            return

    def next_after_steer(self, state=None):
        s = state or self.state
        if s in ('ALIGN0', 'GO_LEG1'):
            self.href = 0.0
            self.start_motion('LEG1', 'leg 1')
        elif s in ('STEER', 'GO_UTURN'):
            self.start_motion('UTURN', 'U-turn')
        elif s in ('ALIGN1', 'GO_TEACH2'):
            self.teach, self.ref, self.x_meas, self.a_meas = [], None, None, None
            self.href = 0.0
            self.max_toward = 0.0
            self.goto('TEACH2')


def build_parser():
    p = argparse.ArgumentParser(description='AGV: keep beside a white strip, U-turn away, repeat')
    p.add_argument('--leg', type=float, default=5.0, help='first straight, m')
    p.add_argument('--leg2', type=float, default=None, help='return straight, m (default --leg)')
    p.add_argument('--cross-px', type=float, default=250.0,
                   help='halt if the strip slides this many px toward the image centre (~0.3 m)')
    p.add_argument('--wheel-deg', type=float, default=30.0, help='wheel in the U-turn')
    p.add_argument('--uturn-coast-deg', type=float, default=12.0)
    p.add_argument('--uturn-max-m', type=float, default=8.0)
    p.add_argument('--coast-lead', type=float, default=0.55)
    p.add_argument('--route-margin', type=float, default=0.30)
    p.add_argument('--speed', type=float, default=0.5)
    p.add_argument('--creep-speed', type=float, default=0.10)
    p.add_argument('--speed-mps', type=float, default=0.37, help='for the backstop only')
    p.add_argument('--max-drive-s', type=float, default=None)
    p.add_argument('--imu-sign', choices=('left', 'right'), default='right')
    p.add_argument('--stop-distance', type=float, default=0.5)
    p.add_argument('--half-width', type=float, default=0.55)
    p.add_argument('--steer-tol-deg', type=float, default=3.0)
    p.add_argument('--steer-rearm-deg', type=float, default=5.0)
    p.add_argument('--forward-bearing', type=float, default=-180.0)
    p.add_argument('--ignore-closer-than', type=float, default=0.25)
    p.add_argument('--noise-reject', type=int, default=2)
    p.add_argument('--gpiochip', type=int, default=-1)
    p.add_argument('--cam-mount', default='cam_mount.json',
                   help="mount rotation for the rpicam ('none' = use the raw image)")
    p.add_argument('--snap-dir', default=None, help='save annotated camera frames here')
    p.add_argument('--yes', action='store_true')
    p.add_argument('--dry-run', action='store_true')
    return p


def main():
    p = build_parser()
    a = p.parse_args()
    if a.leg2 is None:
        a.leg2 = a.leg
    for v in (a.leg, a.leg2):
        if not a.coast_lead < v <= 15.0:
            p.error('--leg/--leg2 must be above --coast-lead and <= 15 m')
    if not 15.0 <= a.wheel_deg <= 35.0:
        p.error('--wheel-deg must be 15..35')
    if a.max_drive_s is None:
        arc = math.pi * turn_radius(a.wheel_deg)
        a.max_drive_s = 2.0 * (a.leg + a.leg2 + arc) / a.speed_mps + 20.0

    chip = a.gpiochip if a.gpiochip >= 0 else find_header_chip()
    h = lgpio.gpiochip_open(chip)
    print('=' * 70)
    print(f'  AGV STRIP FOLLOW  {a.leg:g} m beside the strip | U-turn right | {a.leg2:g} m'
          f'  [gpiochip{chip}]')
    print(f'  cross guard {a.cross_px:.0f} px | stop <= {a.stop_distance:.2f} m | backstop '
          f'{a.max_drive_s:.0f} s | never reverses')
    if a.dry_run:
        print('  *** DRY RUN — teach + route check, no motion ***')
    print('=' * 70, flush=True)

    cam = PiCam()
    cam.start()
    rclpy.init()
    if not a.dry_run and not a.yes:
        if input('Path clear and power within reach? (yes/no): ').strip().lower() != 'yes':
            print('Aborting.')
            cam.stop()
            rclpy.shutdown()
            lgpio.gpiochip_close(h)
            return

    node = StripFollow(a, h, cam)

    def on_sig(_s, _f):
        print('\nstop signal — stopping AGV')
        node.halt('user abort')
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    try:
        while rclpy.ok() and node.state != 'DONE':
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.halt('shutdown')
        t_end = time.monotonic() + (0.0 if a.dry_run else 3.0)
        while time.monotonic() < t_end:
            node.drive(0.0, 0.0)
            time.sleep(0.05)
        node.vis_stop = True
        print('\n' + '=' * 70)
        print(f'RESULT: {node.result}')
        print(f'  strip sightings while driving {node.sightings} | frames processed {node.vis_n}')
        for name, m, dh, hd, tw in node.report:
            print(f'  {name:12s} {m:6.3f} m   heading change {dh:+6.1f}   heading {hd:+6.1f}   '
                  f'closest to strip {tw:+.0f} px vs taught')
        print('=' * 70, flush=True)
        if a.snap_dir:
            for name, g, st in node.snaps:
                cv2.imwrite(f'{a.snap_dir}/{name}.jpg', draw_img(g, st, rows=(Y_REF,)))
        try:
            node.hc.cancel()
        except Exception:
            pass
        cam.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        try:
            lgpio.gpiochip_close(h)
        except Exception:
            pass


if __name__ == '__main__':
    main()
