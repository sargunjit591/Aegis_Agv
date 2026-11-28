#!/usr/bin/env python3
"""
============================================================
PROJECT AEGIS — LEG, STOP, TURN, STOP, ALIGN, LEG
============================================================
    LEG 1   straight --leg1 m (halls B/C distance, IMU heading hold)
    STOP    throttle off --coast-lead m early, bridge brake pulse, stand
    STEER   wheel to --wheel-deg (left/right) standing still
    TURN    drive the arc until the IMU has turned --turn-deg minus the
            heading the coast will add (coast-lead / radius)
    STOP    brake, stand
    ALIGN   wheel back to 0 standing still
    LEG 2   straight --leg2 m holding start heading +- turn-deg
    STOP    brake, done

No creep pushes: each stop is one throttle-off + brake, so the ride is
smooth. Distance error is whatever the coast differs from --coast-lead
(0.56 m measured at 1.60 V / ~0.37 m/s, 2026-10-31); the result block
prints the measured distance of each leg so --coast-lead can be tuned.

Steering standing still: if the wheel has not moved STEER_STAND_DEG after
STEER_STAND_S, it creeps forward (bridge creep voltage) while steering.

The rev sensor (GPIO26) is NOT used — it stopped triggering 2026-10-31.

SAFETY
  * NEVER reverses
  * anything inside --stop-distance in the corridor ahead -> halt
  * in the turn, anything inside --stop-distance in the front quadrant on
    the turning side -> halt
  * halts on: stale scan / bridge status / IMU, E-stop, steering fault,
    steering not responding, bridge in proportional mode, wheel angle
    > 60 deg, heading off the wanted one by > OFF_HEADING_DEG on a leg,
    turning the wrong way, wheels not turning while driven (halls),
    wheels turning backwards, still rolling SETTLE_TIMEOUT_S after a stop,
    total drive time > --max-drive-s
  * Ctrl-C stops the AGV; the bridge watchdog stops it if this dies.
    E-stop from another terminal:
      ros2 topic pub --once /agv/estop std_msgs/msg/Bool "{data: true}"
  Claims GPIO 17/27/22 (halls): do not run with wheel_rev_check /
  hall_odometry / agv_roam / agv_drive_distance.

PREREQUISITES (running)
  front lidar (sllidar_ros2, raw scan, forward bearing -180),
  agv_motor_bridge.py (defaults = fixed-speed), agv_imu_node.py

USAGE
  python3 agv_leg_turn_leg.py --dry-run
  python3 agv_leg_turn_leg.py --leg1 5 --turn-dir left --leg2 2 --yes
============================================================
"""

import argparse
import json
import math
import signal
import time

import lgpio
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from agv_roam import (scan_xy, corridor_min, side_min, steer_cmd, overdriven,
                      STEER_DEAD_S, STEER_DEAD_DEG, HALL_M_PER_COUNT)
from agv_timed_route import wrap180, trim, turn_radius
from hall_odometry import HALL_A, HALL_B, HALL_C, HallCounterBC, find_header_chip

OFF_HEADING_DEG = 20.0
WRONG_WAY_DEG = 10.0        # turned this far the wrong way in the turn: halt
SETTLE_MIN_S = 2.4          # outlasts the bridge's 2 s brake pulse
SETTLE_STILL_S = 0.5        # no hall count change for this long = standing
SETTLE_TIMEOUT_S = 12.0
STEER_STAND_S = 1.0         # standing steer: no motion this long -> creep while steering
STEER_STAND_DEG = 2.0
STEER_PHASE_MAX_S = 6.0     # a whole steer phase (standing + creep) must finish in this
STALL_S = 1.5               # driven, halls unchanged this long = stalled
BACKWARD_M = 0.15           # wheels moved this far backwards = halt
STEER_DONE_DEG = 3.0        # wheel within this of the target = phase done
START_OK_DEG = 8.0          # wheel within this at start: no standing align (heading hold trims it)
CREEP_MAX_M = 0.4           # creeping to help the steering may move at most this far


class LegTurnLeg(Node):

    def __init__(self, a, h):
        super().__init__('agv_leg_turn_leg')
        self.a = a
        self.clock = time.monotonic
        self.state = 'WAIT'
        self.result = None
        self.t_state = self.clock()
        self.t_last = None
        self.t_stop = None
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
        self.side = 1.0 if a.turn_dir == 'left' else -1.0
        self.heading = 0.0          # deg, + = left, since start
        self.want = 0.0             # heading the current leg holds

        self.target = 0.0
        self.holding = False
        self.steer_ang = 0.0
        self.steer_since = 0.0
        self.steer_from = 0.0
        self.creeping = False

        self.hc = HallCounterBC(h, [HALL_A, HALL_B, HALL_C])
        self.leg_from = 0           # hall count where the current leg started
        self.last_hall = 0
        self.last_hall_t = 0.0
        self.settle_hall = 0
        self.settle_since = 0.0
        self.after_settle = None
        self.leg_name = None
        self.report = []            # (phase, metres, heading at end)
        self.phase_heading0 = 0.0

        self.radius = turn_radius(a.wheel_deg)
        self.turn_stop_deg = a.turn_deg - math.degrees(a.coast_lead / self.radius)

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos)
        self.create_subscription(String, '/agv/status', self.on_status, 10)
        self.create_subscription(String, '/agv/imu', self.on_imu, 10)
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
        if self.t_stop is None:
            self.t_stop = self.clock()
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
        self.get_logger().info(f'--> {state}  (heading {self.heading:+.1f}, '
                               f'wheel {self.steer_deg:+.1f})')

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
        """Zero the phase distance here and start driving."""
        now = self.clock()
        self.leg_from = self.last_hall = self.hall()
        self.last_hall_t = now
        self.leg_name = name
        self.phase_heading0 = self.heading
        self.goto(state)

    def stop_then(self, nxt):
        """Throttle off (bridge pulses the brake), stand, then go to `nxt`."""
        for _ in range(3):
            self.drive(0.0, 0.0)
        self.settle_hall = self.hall()
        self.settle_since = self.clock()
        self.after_settle = nxt
        self.goto('SETTLE')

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
                missing.append('/scan (front lidar)')
            if now - self.status_t > 0.5 or self.steer_deg is None:
                missing.append('/agv/status (agv_motor_bridge.py)')
            if now - self.imu_t > 0.5:
                missing.append('/agv/imu (agv_imu_node.py)')
            if missing:
                self.get_logger().warn('waiting for: ' + ', '.join(missing),
                                       throttle_duration_sec=2.0)
                if now - self.t_state > 30.0:
                    self.halt('missing: ' + ', '.join(missing))
                return
            ahead = corridor_min(self.xy[0], self.xy[1], a.half_width, a.noise_reject)
            self.get_logger().info(
                f'PLAN {a.leg1:g} m | stop | wheel {self.side * a.wheel_deg:+.0f} deg | '
                f'{a.turn_dir} {a.turn_deg:g} deg (throttle off at {self.turn_stop_deg:.0f}, '
                f'radius {self.radius:.2f} m) | stop | align | {a.leg2:g} m | stop. '
                f'coast lead {a.coast_lead:.2f} m | lidar ahead '
                f'{"--" if ahead is None else f"{ahead:.2f} m"} | wheel {self.steer_deg:+.1f} deg')
            if a.dry_run:
                self.halt('dry run — sensors up, plan printed, no motion')
                return
            self.imu_last = self.imu_yaw
            self.goto('ALIGN0')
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
        if (self.steer_ang and not self.state.startswith('ALIGN')
                and self.state != 'STEER'
                and now - self.steer_since > STEER_DEAD_S
                and abs(self.steer_deg - self.steer_from) < STEER_DEAD_DEG):
            self.halt('steering not responding while driving'); return
        if self.drive_t > a.max_drive_s:
            self.halt(f'backstop: {a.max_drive_s:.0f} s of driving'); return

        self.heading += self.sign * wrap180(self.imu_yaw - self.imu_last)
        self.imu_last = self.imu_yaw

        x, y = self.xy
        front = corridor_min(x, y, a.half_width, a.noise_reject)
        ahead = 99.0 if front is None else front
        d = self.leg_m()
        seen = (f'd {d:5.2f} m | lidar {"  -- " if front is None else f"{front:5.2f}"} | '
                f'heading {self.heading:+6.1f} want {self.want:+4.0f} | wheel '
                f'{self.steer_deg:+5.1f} -> {self.target:+.0f}')

        moving_states = ('LEG1', 'TURN', 'LEG2')
        if self.state in moving_states or self.creeping:
            if ahead <= a.stop_distance:
                self.halt(f'object {ahead:.2f} m ahead — {seen}'); return
            hall = self.hall()
            if hall != self.last_hall:
                self.last_hall, self.last_hall_t = hall, now
            elif now - self.last_hall_t > STALL_S and now - self.t_state > STALL_S:
                self.halt(f'wheels not turning for {STALL_S:.1f} s while driven — {seen}'); return
            if d < -BACKWARD_M:
                self.halt(f'wheels turning backwards ({d:+.2f} m) — {seen}'); return

        # ---------- SETTLE: standing, brake pulse done ----------
        if self.state == 'SETTLE':
            self.drive(0.0, 0.0)
            hall = self.hall()
            t_in = now - self.t_state
            if hall != self.settle_hall:
                self.settle_hall, self.settle_since = hall, now
            if t_in > SETTLE_TIMEOUT_S:
                self.halt(f'still rolling {SETTLE_TIMEOUT_S:.0f} s after the stop — {seen}'); return
            if t_in < SETTLE_MIN_S or now - self.settle_since < SETTLE_STILL_S:
                return
            self.report.append((self.leg_name, d, self.heading - self.phase_heading0,
                                self.heading))
            self.get_logger().info(f'stood: {self.leg_name} {d:.3f} m, heading '
                                   f'{self.heading:+.1f}')
            nxt = self.after_settle
            if nxt == 'DONE':
                self.halt(f'DONE — {a.leg1:g} m, {a.turn_dir} {a.turn_deg:g}, {a.leg2:g} m')
                return
            self.goto(nxt)
            return

        # ---------- standing steer phases ----------
        if self.state in ('ALIGN0', 'STEER', 'ALIGN1'):
            tgt = self.side * a.wheel_deg if self.state == 'STEER' else 0.0
            t_in = now - self.t_state
            if (self.state == 'ALIGN0' and not self.creeping
                    and abs(self.steer_deg) <= START_OK_DEG):
                self.next_after_steer()
                return
            # done when the steering controller holds the target (its hold band,
            # steer_tol / steer_rearm) or the wheel is within STEER_DONE_DEG
            if self.holding or abs(self.steer_deg - tgt) <= STEER_DONE_DEG:
                self.drive(0.0, 0.0)
                if self.creeping:
                    # moved while steering: stand again before the next phase
                    nxt = {'ALIGN0': 'GO_LEG1', 'STEER': 'GO_TURN', 'ALIGN1': 'GO_LEG2'}[self.state]
                    self.leg_name = f'{self.state.lower()} creep'
                    self.stop_then(nxt)
                    return
                self.next_after_steer()
                return
            if t_in > STEER_PHASE_MAX_S:
                self.halt(f'{self.state}: wheel {self.steer_deg:+.1f}, wanted {tgt:+.0f} '
                          f'after {STEER_PHASE_MAX_S:.0f} s — steering motor / 24 V?'); return
            if self.creeping and d > CREEP_MAX_M:
                self.halt(f'{self.state}: crept {d:.2f} m while steering and the wheel is '
                          f'still {self.steer_deg:+.1f} (wanted {tgt:+.0f}) — steering motor?'); return
            ang = self.steer(tgt)
            if (not self.creeping and t_in > STEER_STAND_S
                    and abs(self.steer_deg - self.steer_from) < STEER_STAND_DEG
                    and ang != 0.0):
                self.get_logger().warn(f'{self.state}: wheel not moving standing still — '
                                       f'creeping while steering')
                self.creeping = True
                self.leg_from = self.last_hall = self.hall()
                self.last_hall_t = now
                self.phase_heading0 = self.heading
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

        # ---------- LEG1 / LEG2: straight, heading held ----------
        if self.state in ('LEG1', 'LEG2'):
            length = a.leg1 if self.state == 'LEG1' else a.leg2
            err = self.want - self.heading
            if abs(err) > OFF_HEADING_DEG:
                self.halt(f'heading {self.heading:+.0f} deg, wanted {self.want:+.0f} — {seen}'); return
            if d >= length - a.coast_lead:
                self.get_logger().info(f'throttle off at {d:.3f} m')
                self.stop_then('STEER' if self.state == 'LEG1' else 'DONE')
                return
            self.drive(a.speed, self.steer(trim(err)))
            self.drive_t += dt
            self.get_logger().info(f'{self.state} {seen}', throttle_duration_sec=0.5)
            return

        # ---------- TURN: wheel held over until the IMU says enough ----------
        if self.state == 'TURN':
            turned = self.side * (self.heading - self.phase_heading0)
            if turned >= self.turn_stop_deg:
                self.get_logger().info(f'throttle off at {turned:.1f} deg turned')
                self.want = self.phase_heading0 + self.side * a.turn_deg
                self.stop_then('ALIGN1')
                return
            if turned < -WRONG_WAY_DEG:
                self.halt(f'turning the wrong way: {turned:+.0f} deg (--imu-sign / steering sign)'); return
            if d > a.turn_max_m:
                self.halt(f'turn not done after {d:.1f} m: {turned:.0f} deg turned — {seen}'); return
            side = side_min(x, y, self.side, a.noise_reject)
            if side is not None and side <= a.stop_distance:
                self.halt(f'object {side:.2f} m in the {a.turn_dir} front quadrant — {seen}'); return
            self.drive(a.speed, self.steer(self.side * a.wheel_deg))
            self.drive_t += dt
            self.get_logger().info(f'TURN {seen}', throttle_duration_sec=0.5)
            return

    def next_after_steer(self, state=None):
        s = state or self.state
        if s in ('ALIGN0', 'GO_LEG1'):
            self.want = 0.0             # leg 1 holds the start heading
            self.start_motion('LEG1', 'leg 1')
        elif s in ('STEER', 'GO_TURN'):
            self.start_motion('TURN', 'turn')
        elif s in ('ALIGN1', 'GO_LEG2'):
            self.start_motion('LEG2', 'leg 2')


def build_parser():
    p = argparse.ArgumentParser(description='AGV: straight, stop, turn, stop, align, straight')
    p.add_argument('--leg1', type=float, default=5.0, help='first straight, m')
    p.add_argument('--leg2', type=float, default=2.0, help='second straight, m')
    p.add_argument('--turn-deg', type=float, default=90.0, help='vehicle heading change')
    p.add_argument('--turn-dir', choices=('left', 'right'), default='left')
    p.add_argument('--wheel-deg', type=float, default=30.0,
                   help='wheel angle in the turn (30 = radius ~1.56 m)')
    p.add_argument('--coast-lead', type=float, default=0.55,
                   help='throttle off this many m before each target (coast + brake)')
    p.add_argument('--turn-max-m', type=float, default=5.0,
                   help='halt if the turn has driven this far without finishing')
    p.add_argument('--speed', type=float, default=0.5,
                   help='cmd_vel linear.x (fixed-speed bridge: only the sign matters)')
    p.add_argument('--creep-speed', type=float, default=0.10,
                   help='linear.x when creeping to help the steering (bridge creep voltage)')
    p.add_argument('--speed-mps', type=float, default=0.37, help='for the backstop only')
    p.add_argument('--max-drive-s', type=float, default=None)
    p.add_argument('--imu-sign', choices=('left', 'right'), default='right')
    p.add_argument('--stop-distance', type=float, default=0.5)
    p.add_argument('--half-width', type=float, default=0.55)
    p.add_argument('--steer-tol-deg', type=float, default=3.0)
    p.add_argument('--steer-rearm-deg', type=float, default=5.0)
    p.add_argument('--forward-bearing', type=float, default=-180.0)
    p.add_argument('--ignore-closer-than', type=float, default=0.25,
                   help='AGV parts sit 0.20-0.25 m from the lidar (operator, 2026-10-31)')
    p.add_argument('--noise-reject', type=int, default=2)
    p.add_argument('--gpiochip', type=int, default=-1)
    p.add_argument('--yes', action='store_true')
    p.add_argument('--dry-run', action='store_true')
    return p


def main():
    p = build_parser()
    a = p.parse_args()
    for name in ('leg1', 'leg2'):
        v = getattr(a, name)
        if not a.coast_lead < v <= 20.0:
            p.error(f'--{name} must be above --coast-lead and <= 20 m')
    if not 10.0 <= a.turn_deg <= 180.0:
        p.error('--turn-deg must be 10..180')
    if not 10.0 <= a.wheel_deg <= 35.0:
        p.error('--wheel-deg must be 10..35')
    if not 0.02 < a.creep_speed <= 0.15:
        p.error('--creep-speed must be 0.02..0.15 (bridge creep band)')
    if a.max_drive_s is None:
        arc = math.radians(a.turn_deg) * turn_radius(a.wheel_deg)
        a.max_drive_s = 2.0 * (a.leg1 + a.leg2 + arc) / a.speed_mps + 20.0

    chip = a.gpiochip if a.gpiochip >= 0 else find_header_chip()
    h = lgpio.gpiochip_open(chip)
    print('=' * 70)
    print(f'  AGV LEG-TURN-LEG  {a.leg1:g} m | {a.turn_dir} {a.turn_deg:g} deg | {a.leg2:g} m'
          f'  [gpiochip{chip}]')
    print(f'  stop <= {a.stop_distance:.2f} m ahead | coast lead {a.coast_lead:.2f} m | '
          f'backstop {a.max_drive_s:.0f} s | never reverses')
    if a.dry_run:
        print('  *** DRY RUN — no motion ***')
    print('=' * 70, flush=True)

    rclpy.init()
    if not a.dry_run and not a.yes:
        if input('Path clear and power within reach? (yes/no): ').strip().lower() != 'yes':
            print('Aborting.')
            rclpy.shutdown()
            lgpio.gpiochip_close(h)
            return

    node = LegTurnLeg(a, h)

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
        # watch the final coast so the last leg's distance is complete
        t_end = time.monotonic() + (0.0 if a.dry_run else 3.0)
        while time.monotonic() < t_end:
            node.drive(0.0, 0.0)
            time.sleep(0.05)
        print('\n' + '=' * 70)
        print(f'RESULT: {node.result}')
        for name, m, dh, hd in node.report:
            print(f'  {name:12s} {m:6.3f} m   heading change {dh:+6.1f}   heading {hd:+6.1f}')
        if node.state == 'DONE' and node.leg_name and (
                not node.report or node.report[-1][0] != node.leg_name):
            print(f'  {node.leg_name:12s} {node.leg_m():6.3f} m   (phase cut short)')
        print('=' * 70, flush=True)
        try:
            node.hc.cancel()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        try:
            lgpio.gpiochip_close(h)
        except Exception:
            pass


if __name__ == '__main__':
    main()
