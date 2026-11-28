#!/usr/bin/env python3
"""
============================================================
PROJECT AEGIS — TIMED ROUTE (no halls)
============================================================
Straight legs by TIME, turns by IMU heading, lidar only to stop.

    leg 1 -> turn -> leg 2 -> turn -> ... -> last turn -> straight on
    until the lidar has something inside the stop distance.

  default: 6 m, left 90, 2 m, left 90, 2 m, left 90, straight to an object

WHY: under motor power at 1.60 V the hall count stops rising
(2026-10-03: 0.53 m counted while the AGV drove about 4 m), so
agv_route.py halts on "not moving" or would overrun every leg. This
script does not read the halls at all.

  distance = drive time x --speed-mps (0.27 m/s at 1.60 V, from one
             run: about 4 m in 15 s). A leg is only as accurate as
             that number.
  turn     = wheel to --wheel-deg, drive until /agv/imu has turned
             --turn-deg, wheel back to 0. It does not stop between
             a leg and a turn.
  straight = wheel 0, trimmed up to +-10 deg to hold the IMU heading.

SAFETY
  * anything inside --stop-distance in the corridor ahead: stop and
    wait (leg clock paused), go on when it is clear, halt after
    --hold-timeout. On the last leg, and in the turn onto it, that is
    the goal: stop, done.
  * the side being turned into must be clearer than --side-clear
  * NEVER reverses
  * NO STALL DETECTION: with no halls it cannot tell that the wheel is
    not turning. A stalled leg still "finishes" on time. Watch it.
  * halts on: stale scan / bridge status / IMU, bridge E-stop, steering
    fault or dead steering, bridge in proportional mode, heading more
    than 30 deg off on a straight, a turn that goes the wrong way or
    takes longer than --turn-timeout, --max-run
  * Ctrl-C stops the AGV. E-stop from another terminal:
      ros2 topic pub --once /agv/estop std_msgs/msg/Bool "{data: true}"

PREREQUISITES (all running)
  sllidar_ros2, agv_motor_bridge.py (defaults = fixed-speed),
  agv_imu_node.py

USAGE
  python3 agv_timed_route.py --dry-run     # sensors + plan, no motion
  python3 agv_timed_route.py
  python3 agv_timed_route.py --legs 6,2,2 --turn-deg 90 --turn-dir left
============================================================
"""

import argparse
import json
import math
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from agv_roam import (scan_xy, corridor_min, side_min, steer_cmd, overdriven,
                      START_ALIGN_DEG, STEER_DEAD_S, STEER_DEAD_DEG, TURN_MAX_S)

WHEELBASE_M = 0.9
STEER_STEP_DEG = 5.0        # heading trim is quantised to this
TRIM_MAX_DEG = 10.0         # most wheel angle used to hold a straight
TURN_LEAD_DEG = 3.0         # start straightening this early (wheel needs ~0.3 s)
WRONG_WAY_DEG = 15.0        # turned this far the other way in a turn: halt
OFF_HEADING_DEG = 30.0      # this far off the wanted heading on a straight: halt
BRAKE_PULSE_S = 2.2         # stand at least this long in a hold (outlasts the 2 s brake pulse)


# ---------------- pure logic (tested in tests/test_timed_route.py) ----------------
def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def trim(err_deg):
    """Wheel angle (deg, + = left) that steers out a heading error (deg, + = need
    to go left) on a straight."""
    t = round(err_deg / STEER_STEP_DEG) * STEER_STEP_DEG
    return max(-TRIM_MAX_DEG, min(TRIM_MAX_DEG, t))


def turn_radius(wheel_deg):
    return WHEELBASE_M / math.tan(math.radians(wheel_deg))


# ---------------- node ----------------
class TimedRoute(Node):

    def __init__(self, a):
        super().__init__('agv_timed_route')
        self.a = a
        self.clock = time.monotonic
        self.state = 'WAIT'
        self.resume = None          # state a HOLD goes back to
        self.result = None
        self.t_state = self.clock()
        self.t_start = None
        self.t_last = None

        self.xy = None
        self.scan_t = 0.0
        self.steer_deg = None
        self.steer_rate = 0.0
        self.steer_fault = None
        self.estopped = False
        self.target_v = self.v_fwd = self.v_rev = None
        self.status_t = 0.0
        self.imu_yaw = None         # deg, as published
        self.imu_last = None
        self.imu_t = 0.0

        self.sign = 1.0 if a.imu_sign == 'left' else -1.0
        self.side = 1.0 if a.turn_dir == 'left' else -1.0
        self.heading = 0.0          # deg turned since the start, + = left
        self.want = 0.0             # heading the current straight holds
        self.leg = 0                # index into a.legs; len(a.legs) = the last leg
        self.leg_t = 0.0            # drive time in this leg or turn, s
        self.drive_t = 0.0          # drive time in total, s
        self.target = 0.0           # wheel target, deg
        self.holding = False
        self.steer_ang = 0.0
        self.steer_since = 0.0
        self.steer_from = 0.0
        self.clear_since = None
        self.n_stops = 0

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
        self.get_logger().info(f'--> {state}' + (f' (leg {self.leg + 1})'
                                                 if state in ('STRAIGHT', 'TURN') else ''))

    def steer(self, target):
        """angular.z that moves the wheel toward target (deg)."""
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

    def blocked(self, x, y, ahead, state, margin=0.0):
        """What is in the way of `state` ('ahead' / 'turn side'), or None."""
        if ahead <= self.a.stop_distance + margin:
            return 'ahead'
        if state == 'TURN':
            s = side_min(x, y, self.side, self.a.noise_reject)
            if s is not None and s <= self.a.side_clear:
                return 'turn side'
        return None

    def leg_limit(self):
        """Drive time of the current straight, s."""
        a = self.a
        m = a.final_max if self.leg >= len(a.legs) else a.legs[self.leg]
        return m / a.speed_mps

    # ================= loop =================
    def tick(self):
        if self.state == 'DONE':
            self.drive(0.0, 0.0)
            return

        a = self.a
        now = self.clock()
        dt = 0.0 if self.t_last is None else min(now - self.t_last, 0.2)
        self.t_last = now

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
            if missing:
                self.get_logger().warn('waiting for: ' + ', '.join(missing),
                                       throttle_duration_sec=2.0)
                if now - self.t_state > 30.0:
                    self.halt('missing: ' + ', '.join(missing))
                return
            self.t_start = now
            self.imu_last = self.imu_yaw
            ahead = corridor_min(self.xy[0], self.xy[1], a.half_width, a.noise_reject)
            self.get_logger().info(
                'PLAN ' + ', '.join(f'{m:g} m = {m / a.speed_mps:.1f} s' for m in a.legs)
                + f' | {a.turn_dir} {a.turn_deg:.0f} deg after each by IMU, wheel '
                  f'{a.wheel_deg:.0f} deg (radius about {turn_radius(a.wheel_deg):.1f} m) | '
                  f'then straight to an object (max {a.final_max:g} m) | now: lidar ahead '
                + ('--' if ahead is None else f'{ahead:.2f} m')
                + f', wheel {self.steer_deg:+.1f} deg, drive {self.v_fwd} V')
            if a.dry_run:
                self.halt('dry run — sensors up, plan printed, no motion')
                return
            self.goto('ALIGN' if abs(self.steer_deg) > START_ALIGN_DEG else 'STRAIGHT')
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
        if (self.steer_ang and now - self.steer_since > STEER_DEAD_S
                and abs(self.steer_deg - self.steer_from) < STEER_DEAD_DEG):
            self.halt(f'steering not responding — commanded '
                      f'{"left" if self.steer_ang > 0 else "right"} for '
                      f'{STEER_DEAD_S:.1f} s, wheel still at {self.steer_deg:+.1f} deg. '
                      f'Check the 24 V supply and the steering BTS7960.'); return

        self.heading += self.sign * wrap180(self.imu_yaw - self.imu_last)
        self.imu_last = self.imu_yaw

        t_in = now - self.t_state
        x, y = self.xy
        front = corridor_min(x, y, a.half_width, a.noise_reject)
        ahead = 99.0 if front is None else front
        last = self.leg >= len(a.legs)
        onto_last = self.state == 'TURN' and self.leg == len(a.legs) - 1
        seen = (f'lidar {"  -- " if front is None else f"{front:5.2f}"} | leg '
                f'{self.leg + 1}/{len(a.legs) + 1} {self.leg_t:4.1f} s (~'
                f'{self.leg_t * a.speed_mps:.1f} m) | heading {self.heading:+4.0f} want '
                f'{self.want:+4.0f} | wheel {self.steer_deg:+5.1f} -> {self.target:+.0f}')

        # ---------- align: standing still, wheel to 0 ----------
        if self.state == 'ALIGN':
            self.drive(0.0, self.steer(0.0))
            if self.holding or t_in > TURN_MAX_S:
                self.goto('STRAIGHT')
            return

        # ---------- hold: standing still until the way is clear ----------
        if self.state == 'HOLD':
            self.steer_ang = 0.0
            self.drive(0.0, 0.0)
            if self.blocked(x, y, ahead, self.resume, a.resume_margin) is None:
                if self.clear_since is None:
                    self.clear_since = now
                if now - self.clear_since >= a.resume_s and t_in >= BRAKE_PULSE_S:
                    self.goto(self.resume)
                    return
            else:
                self.clear_since = None
            if t_in > a.hold_timeout:
                self.halt(f'blocked for {a.hold_timeout:.0f} s — {seen}'); return
            self.get_logger().info(f'HOLD {seen}', throttle_duration_sec=1.0)
            return

        # ---------- driving: stop for anything in the way ----------
        why = self.blocked(x, y, ahead, self.state)
        if why:
            self.drive(0.0, 0.0)
            if why == 'ahead' and (last or onto_last):
                self.halt(f'object found {ahead:.2f} m ahead — stopped after '
                          f'{self.drive_t:.0f} s of driving, heading {self.heading:+.0f} deg')
                return
            self.get_logger().warn(f'STOP ({why}) — {seen}')
            self.n_stops += 1
            self.resume = self.state
            self.goto('HOLD')
            return

        # ---------- straight: timed, heading held on the IMU ----------
        if self.state == 'STRAIGHT':
            err = self.want - self.heading
            if abs(err) > OFF_HEADING_DEG:
                self.halt(f'heading {self.heading:+.0f} deg on a straight that wants '
                          f'{self.want:+.0f} deg — {seen}'); return
            if self.leg_t >= self.leg_limit():
                if last:
                    self.drive(0.0, 0.0)
                    self.halt(f'no object within {a.final_max:g} m on the last leg — '
                              f'stopped after {self.drive_t:.0f} s of driving')
                    return
                self.leg_t = 0.0
                self.want += self.side * a.turn_deg
                self.goto('TURN')
                return
            self.drive(a.speed, self.steer(trim(err)))
            self.leg_t += dt
            self.drive_t += dt
            self.get_logger().info(f'STRAIGHT {seen}', throttle_duration_sec=0.5)
            return

        # ---------- turn: wheel over, until the IMU has turned far enough ----------
        if self.state == 'TURN':
            to_go = self.side * (self.want - self.heading)
            turned = a.turn_deg - to_go
            if to_go <= TURN_LEAD_DEG:
                self.leg += 1
                self.leg_t = 0.0
                self.goto('STRAIGHT')
                return
            if turned < -WRONG_WAY_DEG:
                self.halt(f'turning the wrong way: IMU says {-turned:.0f} deg '
                          f'{"right" if self.side > 0 else "left"} in a {a.turn_dir} turn '
                          f'(--imu-sign {a.imu_sign} wrong, or the steering sign)'); return
            if self.leg_t > a.turn_timeout:
                self.halt(f'turn not finished after {a.turn_timeout:.0f} s of driving: IMU '
                          f'has turned {turned:.0f} of {a.turn_deg:.0f} deg — {seen}'); return
            self.drive(a.speed, self.steer(self.side * a.wheel_deg))
            self.leg_t += dt
            self.drive_t += dt
            self.get_logger().info(f'TURN {seen}', throttle_duration_sec=0.5)
            return


# ================= main =================
def build_parser():
    p = argparse.ArgumentParser(description='AGV: timed straight legs, IMU turns, then '
                                            'straight to an object (no halls)')
    p.add_argument('--legs', type=lambda s: [float(v) for v in s.split(',')], default=[6.0, 2.0, 2.0],
                   help='straight legs in m, a turn after each (default 6,2,2)')
    p.add_argument('--turn-deg', type=float, default=90.0, help='heading change of each turn')
    p.add_argument('--turn-dir', choices=('left', 'right'), default='left')
    p.add_argument('--wheel-deg', type=float, default=30.0,
                   help='wheel angle in the turns (30 = about 1.6 m radius)')
    p.add_argument('--speed-mps', type=float, default=0.27,
                   help='ground speed on a straight; leg time = leg / this')
    p.add_argument('--final-max', type=float, default=15.0,
                   help='give up on the last leg after this many m with no object')
    p.add_argument('--imu-sign', choices=('left', 'right'), default='right',
                   help='which way /agv/imu yaw counts positive (measured 2026-10-03: right)')
    p.add_argument('--turn-timeout', type=float, default=45.0,
                   help='halt if a turn needs more than this much driving, s')
    p.add_argument('--max-run', type=float, default=600.0, help='hard time limit, s')
    p.add_argument('--stop-distance', type=float, default=1.2,
                   help='stop for anything this near ahead (from the lidar), m')
    p.add_argument('--side-clear', type=float, default=0.8,
                   help='the side being turned into must be clearer than this, m')
    p.add_argument('--half-width', type=float, default=0.55, help='half the stop corridor, m')
    p.add_argument('--resume-s', type=float, default=2.0)
    p.add_argument('--resume-margin', type=float, default=0.4)
    p.add_argument('--hold-timeout', type=float, default=30.0)
    p.add_argument('--steer-lock-deg', type=float, default=35.0)
    p.add_argument('--steer-tol-deg', type=float, default=3.0)
    p.add_argument('--steer-rearm-deg', type=float, default=5.0)
    p.add_argument('--speed', type=float, default=0.5,
                   help='cmd_vel linear.x (fixed-speed bridge: only the sign matters)')
    p.add_argument('--forward-bearing', type=float, default=-180.0)
    p.add_argument('--ignore-closer-than', type=float, default=0.12)
    p.add_argument('--noise-reject', type=int, default=2)
    p.add_argument('--yes', action='store_true', help='skip the confirmation prompt')
    p.add_argument('--dry-run', action='store_true')
    return p


def main():
    p = build_parser()
    a = p.parse_args()
    if not 5.0 <= a.wheel_deg <= a.steer_lock_deg:
        p.error(f'--wheel-deg must be 5..{a.steer_lock_deg:.0f}')
    if a.speed_mps <= 0.0 or a.speed <= 0.0:
        p.error('--speed-mps and --speed must be positive (it never reverses)')

    print('=' * 70)
    print('  AGV TIMED ROUTE  (no halls, forward only — never reverses)')
    print(f'  legs {a.legs} m at {a.speed_mps:.2f} m/s | {a.turn_dir} {a.turn_deg:.0f} deg '
          f'after each (IMU), wheel {a.wheel_deg:.0f} deg | then straight to an object '
          f'(max {a.final_max:g} m)')
    print(f'  stop <= {a.stop_distance:.2f} m ahead | NO stall detection | limit '
          f'{a.max_run:.0f} s')
    if a.dry_run:
        print('  *** DRY RUN — checks the sensors and prints the plan, commands no motion ***')
    print('=' * 70, flush=True)

    rclpy.init()

    if not a.dry_run:
        if not a.yes and input('Room clear of people and power within reach? '
                               '(yes/no): ').strip().lower() != 'yes':
            print('Aborting.')
            if rclpy.ok():
                rclpy.shutdown()
            return
        for i in (3, 2, 1):
            print(f'  starting in {i} …', flush=True)
            time.sleep(1.0)

    node = TimedRoute(a)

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
        print(f'\nRESULT: {node.result or "shutdown"}  ({node.n_stops} stops)', flush=True)
        print(f'  reached leg {min(node.leg, len(a.legs)) + 1} of {len(a.legs) + 1} | '
              f'{node.drive_t:.0f} s of driving (~{node.drive_t * a.speed_mps:.1f} m at '
              f'{a.speed_mps:.2f} m/s) | heading {node.heading:+.0f} deg', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
