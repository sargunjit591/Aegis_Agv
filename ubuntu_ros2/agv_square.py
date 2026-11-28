#!/usr/bin/env python3
"""
============================================================
PROJECT AEGIS — SQUARE (no halls, backs up when blocked)
============================================================
Four straight sides with a 90 deg turn after each, back to the start
heading, then stop and straighten the wheel.

    side -> turn -> side -> turn -> side -> turn -> side -> turn -> stop

  default: 3 m sides, left turns

  straight = timed (--side / --speed-mps), heading held on the IMU.
             The wheel trim also learns a bias, so a steering zero that
             is off (wheel reads 0 but the AGV pulls to one side) is
             steered out instead of ending the run.
  turn     = wheel to --wheel-deg, drive until /agv/imu has turned 90.

WHEN SOMETHING IS IN THE WAY (wall, drum, person)
  stop and wait --reverse-after for it to go away. If it does: carry on.
  If it does not:
    on a straight  the side ENDS there (it is cut short),
    in a turn      the turn is resumed afterwards,
  and in both cases it straightens the wheel, backs up until there is
  --turn-room ahead (at most --reverse-s), then turns. So a wall inside
  the square makes that side shorter; all four sides and turns are
  still driven.

  !! THE REVERSE IS BLIND !!  The lidar's rear arc is the AGV's own
  structure. A reverse ends early only if the scan in front stops
  changing (= something behind). It CAN touch what is behind it
  (operator's decision, 2026-10-03). Keep people out from behind it.

FOOTPRINT: the AGV cannot turn in place. --side is the STRAIGHT part of
each side; every corner is an arc of radius 0.9 / tan(--wheel-deg)
(30 deg = about 1.6 m). Starting at the origin facing +x and turning
left, a 3 m square covers x -1.6 .. 4.6 m, y 0 .. 6.1 m.

IT STILL HALTS ON (these are not negotiable)
  * stale scan / bridge status / IMU, bridge E-stop, steering fault,
    dead steering, wheel outside the steering range
  * bridge in proportional mode (fixed_speed:=false)
  * moving FORWARD while commanding reverse (relay did not switch)
  * a turn that goes the wrong way (IMU or steering sign), or needs
    more than --turn-timeout of driving
  * heading more than 30 deg off on a straight
  * --max-backups-row reverses in a row with no forward progress
    between them, --max-backups in total, --max-run
  NO FORWARD STALL DETECTION: with no halls it cannot tell that the
  wheel is not turning. A stalled side still "finishes" on time.
  Ctrl-C stops the AGV. E-stop from another terminal:
      ros2 topic pub --once /agv/estop std_msgs/msg/Bool "{data: true}"

REVERSE PRIME: the drive controller ignores a reverse command given in
the instant the direction relay switches (measured 2026-10-03). So: a
0.5 s reverse pulse switches the relay, 2.5 s idle, then the reverse.

PREREQUISITES (all running)
  sllidar_ros2, agv_motor_bridge.py (defaults = fixed-speed),
  agv_imu_node.py

USAGE
  python3 agv_square.py --dry-run     # sensors + plan, no motion
  python3 agv_square.py
  python3 agv_square.py --side 3 --turn-dir right
  python3 agv_square.py --reverse-s 0 # never reverses: waits, then halts
============================================================
"""

import argparse
import json
import signal
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from agv_roam import (scan_xy, corridor_min, side_min, front_profile, profile_shift,
                      steer_cmd, overdriven,
                      START_ALIGN_DEG, STEER_DEAD_S, STEER_DEAD_DEG, TURN_MAX_S,
                      PRIME_S, PRIME_PAUSE_S, TURN_SETTLE_S, FRONT_HIST_S,
                      REVERSE_MIN_GAIN_M, REVERSE_BAD_SCANS, MOVE_MIN_M)
from agv_timed_route import wrap180, turn_radius

SIDES = 4
TURN_DEG = 90.0
STEER_STEP_DEG = 5.0        # wheel targets are quantised to this
TRIM_MAX_DEG = 25.0         # most wheel angle used to hold a straight (incl. the bias)
BIAS_MAX_DEG = 20.0         # most steering-zero error the trim will learn
BIAS_GAIN = 0.4             # deg of bias per deg of heading error per second
TURN_MIN_DEG = 10.0         # a turn always uses at least this much wheel
TURN_LEAD_DEG = 3.0         # start straightening this early (wheel needs ~0.3 s)
WRONG_WAY_DEG = 15.0        # turned this far the other way in a turn: halt
OFF_HEADING_DEG = 30.0      # this far off the wanted heading on a straight: halt
BRAKE_PULSE_S = 2.2         # stand at least this long in a hold (outlasts the 2 s brake pulse)
REVERSE_MIN_S = 1.0         # back up at least this long before "enough room" can end it
REVERSE_CHECK_S = 1.5       # scan unchanged over this long in reverse = not moving
PROGRESS_S = 3.0            # this much forward driving after a reverse counts as progress
SETTLED_DPS = 5.0           # wheel counts as at rest below this rate, deg/s


# ---------------- pure logic (tested in tests/test_square.py) ----------------
def clamp(v, lim):
    return max(-lim, min(lim, v))


def quant(deg):
    return round(deg / STEER_STEP_DEG) * STEER_STEP_DEG


def trim(err_deg, bias_deg=0.0):
    """Wheel target (deg, + = left) on a straight: steers out the heading error
    (deg, + = need to go left) on top of the learned steering-zero bias."""
    return clamp(quant(err_deg + bias_deg), TRIM_MAX_DEG)


def turn_target(side, wheel_deg, bias_deg, lock_deg):
    """Wheel target in a turn (side +1 left, -1 right): the wanted angle plus the
    bias, never past the lock and never less than TURN_MIN_DEG into the turn."""
    t = clamp(side * wheel_deg + quant(bias_deg), lock_deg)
    return side * max(TURN_MIN_DEG, side * t)


# ---------------- node ----------------
class Square(Node):

    def __init__(self, a):
        super().__init__('agv_square')
        self.a = a
        self.clock = time.monotonic
        self.state = 'WAIT'
        self.resume = None          # what a HOLD / backup goes back to
        self.result = None
        self.t_state = self.clock()
        self.t_start = None
        self.t_last = None

        self.xy = None
        self.scan_t = 0.0
        self.prof_t = 0.0
        self.profiles = deque()     # (time, front profile): is it moving in reverse
        self.fronts = deque()       # (time, range ahead) while not reversing
        self.steer_deg = None
        self.steer_rate = 0.0
        self.steer_fault = None
        self.estopped = False
        self.direction = None
        self.target_v = self.v_fwd = self.v_rev = None
        self.status_t = 0.0
        self.imu_yaw = None         # deg, as published
        self.imu_last = None
        self.imu_t = 0.0

        self.sign = 1.0 if a.imu_sign == 'left' else -1.0
        self.side = 1.0 if a.turn_dir == 'left' else -1.0
        self.heading = 0.0          # deg turned since the start, + = left
        self.want = 0.0             # heading the current straight holds
        self.bias = 0.0             # learned steering-zero error, deg
        self.leg = 0                # side being driven, 0..SIDES-1
        self.leg_t = 0.0            # drive time in this side or turn, s
        self.drive_t = 0.0          # forward drive time in total, s
        self.since_backup = 99.0    # forward drive time since the last reverse, s
        self.target = 0.0           # wheel target, deg
        self.holding = False
        self.steer_ang = 0.0
        self.steer_since = 0.0
        self.steer_from = 0.0
        self.clear_since = None
        self.rev_front0 = None
        self.rev_bad = 0
        self.n_stops = 0
        self.n_backups = 0
        self.backups_row = 0
        self.cut = []               # (side number, m driven) of sides cut short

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
        self.direction = s.get('direction')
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
        self.get_logger().info(f'--> {state}' + (f' (side {self.leg + 1})'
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

    def stand(self):
        """Zero command, steering off."""
        self.steer_ang = 0.0
        self.drive(0.0, 0.0)

    def blocked(self, x, y, ahead, state, margin=0.0):
        """What is in the way of `state` ('ahead' / 'turn side'), or None."""
        if ahead <= self.a.stop_distance + margin:
            return 'ahead'
        if state == 'TURN':
            s = side_min(x, y, self.side, self.a.noise_reject)
            if s is not None and s <= self.a.side_clear + margin:
                return 'turn side'
        return None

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

    def end_turn(self):
        """A turn is done: next side, or finish after the last one."""
        self.leg += 1
        self.leg_t = 0.0
        if self.leg >= SIDES:
            self.drive(0.0, 0.0)
            self.goto('FINISH')
        else:
            self.goto('STRAIGHT')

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
                f'PLAN {SIDES} x {a.side:g} m = {a.side / a.speed_mps:.1f} s each | '
                f'{a.turn_dir} 90 deg after each by IMU, wheel {a.wheel_deg:.0f} deg '
                f'(radius about {turn_radius(a.wheel_deg):.1f} m) | blocked '
                + (f'{a.reverse_after:.0f} s -> back up' if a.reverse_s > 0.0
                   else f'{a.hold_timeout:.0f} s -> halt')
                + ' | now: lidar ahead ' + ('--' if ahead is None else f'{ahead:.2f} m')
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
        reversing = self.state in ('PRIME', 'REVERSE')
        new_scan = self.scan_t != self.prof_t
        if new_scan:                            # one profile per new scan
            self.prof_t = self.scan_t
            self.profiles.append((self.scan_t, front_profile(x, y)))
            while self.profiles and self.profiles[0][0] < now - 6.0:
                self.profiles.popleft()
            if not reversing:
                self.fronts.append((self.scan_t, front))
            while self.fronts and self.fronts[0][0] < now - FRONT_HIST_S:
                self.fronts.popleft()
        seen = (f'lidar {"  -- " if front is None else f"{front:5.2f}"} | side '
                f'{min(self.leg + 1, SIDES)}/{SIDES} {self.leg_t:4.1f} s (~'
                f'{self.leg_t * a.speed_mps:.1f} m) | heading {self.heading:+4.0f} want '
                f'{self.want:+4.0f} | wheel {self.steer_deg:+5.1f} -> {self.target:+.0f} '
                f'bias {self.bias:+.0f}')

        # ---------- align: standing still, wheel straight ----------
        if self.state in ('ALIGN', 'BACK_ALIGN'):
            self.drive(0.0, self.steer(quant(self.bias)))
            if self.holding or t_in > TURN_MAX_S:
                if self.state == 'ALIGN':
                    self.goto('STRAIGHT')
                    return
                near = [f for _, f in self.fronts if f is not None]
                self.rev_front0 = min(near) if near else None
                self.rev_bad = 0
                self.n_backups += 1
                self.backups_row += 1
                self.since_backup = 0.0
                prime = self.direction != 'reverse'
                self.get_logger().warn(
                    f'backing up, at most {a.reverse_s:.1f} s (BLIND'
                    f'{", relay prime first" if prime else ""}) — {seen}')
                self.goto('PRIME' if prime else 'REVERSE')
            return

        # ---------- finish: standing still, wheel straight, done ----------
        if self.state == 'FINISH':
            self.drive(0.0, self.steer(quant(self.bias)))
            # `holding` is set while the wheel is still coasting: wait until it rests
            at_rest = (self.holding and abs(self.steer_rate) < SETTLED_DPS
                       and abs(self.steer_deg - self.target) <= a.steer_rearm_deg)
            if at_rest or t_in > TURN_MAX_S:
                self.halt(f'square complete — {SIDES} sides'
                          + (f' ({len(self.cut)} cut short: '
                             + ', '.join(f'side {n} at {m:.1f} m' for n, m in self.cut) + ')'
                             if self.cut else '')
                          + f', {self.drive_t:.0f} s of driving, heading '
                            f'{self.heading:+.0f} deg, wheel {self.steer_deg:+.1f} deg')
            return

        # ---------- hold: standing still; go on when clear, else back up ----------
        if self.state == 'HOLD':
            self.stand()
            if self.blocked(x, y, ahead, self.resume, a.resume_margin) is None:
                if self.clear_since is None:
                    self.clear_since = now
                if now - self.clear_since >= a.resume_s and t_in >= BRAKE_PULSE_S:
                    self.goto(self.resume)
                    return
            else:
                self.clear_since = None
            if a.reverse_s <= 0.0:
                if t_in > a.hold_timeout:
                    self.halt(f'blocked for {a.hold_timeout:.0f} s and not allowed to '
                              f'reverse — {seen}'); return
            elif t_in > a.reverse_after and self.clear_since is None:
                if self.backups_row >= a.max_backups_row:
                    self.halt(f'still blocked after {self.backups_row} reverses in a row '
                              f'— {seen}. Move the AGV by hand.'); return
                if self.n_backups >= a.max_backups:
                    self.halt(f'still blocked after {self.n_backups} reverses in total '
                              f'— {seen}. Move the AGV by hand.'); return
                if self.resume == 'STRAIGHT':           # the side ends at the obstacle
                    self.cut.append((self.leg + 1, self.leg_t * a.speed_mps))
                    self.get_logger().warn(
                        f'side {self.leg + 1} cut short at about '
                        f'{self.leg_t * a.speed_mps:.1f} of {a.side:g} m')
                    self.leg_t = 0.0
                    self.want += self.side * TURN_DEG
                    self.resume = 'TURN'
                self.goto('BACK_ALIGN')
                return
            self.get_logger().info(f'HOLD {seen}', throttle_duration_sec=1.0)
            return

        # ---------- reverse: straight back until there is room, timed, blind ----------
        if reversing:
            if new_scan:
                shrunk = (self.rev_front0 is not None and front is not None
                          and self.rev_front0 - front > REVERSE_MIN_GAIN_M)
                self.rev_bad = self.rev_bad + 1 if shrunk else 0
            if self.rev_bad >= REVERSE_BAD_SCANS:
                self.halt(f'moving FORWARD while commanding reverse (range ahead '
                          f'{self.rev_front0:.2f} -> {front:.2f} m) — the direction '
                          f'relay is not switching'); return
            self.steer_ang = 0.0
            if self.state == 'PRIME':
                if t_in < PRIME_S:
                    self.drive(-a.speed, 0.0)       # switches the relay
                elif t_in < PRIME_S + PRIME_PAUSE_S:
                    self.drive(0.0, 0.0)
                else:
                    self.goto('REVERSE')
                return
            shift = (self.shift_over(now, REVERSE_CHECK_S)
                     if t_in >= REVERSE_CHECK_S + 0.3 else None)
            stalled = shift is not None and shift < MOVE_MIN_M
            room = (t_in >= REVERSE_MIN_S and ahead >= a.turn_room
                    and self.blocked(x, y, ahead, 'TURN', a.resume_margin) is None)
            if stalled or room or t_in >= a.reverse_s:
                self.drive(0.0, 0.0)
                self.get_logger().info(
                    ('not moving back (scan changed '
                     f'{shift:.2f} m in {REVERSE_CHECK_S:.1f} s) — something behind'
                     if stalled else 'room to turn' if room else 'reverse time up')
                    + f' after {t_in:.1f} s — {seen}')
                self.goto('SETTLE')
                return
            self.drive(-a.speed, 0.0)
            self.get_logger().info(f'REVERSE {seen}', throttle_duration_sec=0.5)
            return

        # ---------- settle: stand until the brake pulse is over, then turn ----------
        if self.state == 'SETTLE':
            self.stand()
            if t_in >= TURN_SETTLE_S:
                self.goto(self.resume)
            return

        # ---------- driving: stop for anything in the way ----------
        why = self.blocked(x, y, ahead, self.state)
        if why:
            self.drive(0.0, 0.0)
            self.get_logger().warn(f'STOP ({why}) — {seen}')
            self.n_stops += 1
            self.resume = self.state
            self.goto('HOLD')
            return
        self.since_backup += dt
        if self.since_backup >= PROGRESS_S:
            self.backups_row = 0

        # ---------- straight: timed, heading held on the IMU ----------
        if self.state == 'STRAIGHT':
            err = self.want - self.heading
            if abs(err) > OFF_HEADING_DEG:
                self.halt(f'heading {self.heading:+.0f} deg on a straight that wants '
                          f'{self.want:+.0f} deg — {seen}'); return
            if self.leg_t >= a.side / a.speed_mps:
                self.leg_t = 0.0
                self.want += self.side * TURN_DEG
                self.goto('TURN')
                return
            self.bias = clamp(self.bias + BIAS_GAIN * err * dt, BIAS_MAX_DEG)
            self.drive(a.speed, self.steer(trim(err, self.bias)))
            self.leg_t += dt
            self.drive_t += dt
            self.get_logger().info(f'STRAIGHT {seen}', throttle_duration_sec=0.5)
            return

        # ---------- turn: wheel over, until the IMU has turned far enough ----------
        if self.state == 'TURN':
            to_go = self.side * (self.want - self.heading)
            turned = TURN_DEG - to_go
            if to_go <= TURN_LEAD_DEG:
                self.end_turn()
                return
            if turned < -WRONG_WAY_DEG:
                self.halt(f'turning the wrong way: IMU says {-turned:.0f} deg '
                          f'{"right" if self.side > 0 else "left"} in a {a.turn_dir} turn '
                          f'(--imu-sign {a.imu_sign} wrong, or the steering sign)'); return
            if self.leg_t > a.turn_timeout:
                self.halt(f'turn not finished after {a.turn_timeout:.0f} s of driving: IMU '
                          f'has turned {turned:.0f} of {TURN_DEG:.0f} deg — {seen}'); return
            self.drive(a.speed, self.steer(turn_target(self.side, a.wheel_deg, self.bias,
                                                       a.steer_lock_deg)))
            self.leg_t += dt
            self.drive_t += dt
            self.get_logger().info(f'TURN {seen}', throttle_duration_sec=0.5)
            return


# ================= main =================
def build_parser():
    p = argparse.ArgumentParser(description='AGV: drive a square — timed sides, IMU turns, '
                                            'backs up when blocked (no halls)')
    p.add_argument('--side', type=float, default=3.0,
                   help='straight part of each side, m (default 3)')
    p.add_argument('--turn-dir', choices=('left', 'right'), default='left')
    p.add_argument('--wheel-deg', type=float, default=30.0,
                   help='wheel angle in the turns (30 = about 1.6 m radius)')
    p.add_argument('--speed-mps', type=float, default=0.27,
                   help='ground speed on a straight; side time = side / this')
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
    p.add_argument('--resume-s', type=float, default=2.0,
                   help='path clear this long in a hold: carry on')
    p.add_argument('--resume-margin', type=float, default=0.4)
    p.add_argument('--reverse-after', type=float, default=5.0,
                   help='blocked this long: back up (s)')
    p.add_argument('--reverse-s', type=float, default=5.0,
                   help='longest single reverse, s. 0 = never reverse')
    p.add_argument('--turn-room', type=float, default=3.0,
                   help='back up until the lidar has this much ahead, m')
    p.add_argument('--max-backups-row', type=int, default=3,
                   help='halt after this many reverses in a row without forward progress')
    p.add_argument('--max-backups', type=int, default=12, help='halt after this many in total')
    p.add_argument('--hold-timeout', type=float, default=30.0,
                   help='with --reverse-s 0: halt after being blocked this long')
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


def parse_args(argv=None):
    p = build_parser()
    a = p.parse_args(argv)
    if not TURN_MIN_DEG <= a.wheel_deg <= a.steer_lock_deg:
        p.error(f'--wheel-deg must be {TURN_MIN_DEG:.0f}..{a.steer_lock_deg:.0f}')
    if a.speed_mps <= 0.0 or a.speed <= 0.0:
        p.error('--speed-mps and --speed must be positive')
    if a.side <= 0.0:
        p.error('--side must be positive')
    if a.reverse_s < 0.0 or a.reverse_s > 10.0:
        p.error('--reverse-s must be 0..10 (the reverse is blind)')
    return a


def main():
    a = parse_args()
    r = turn_radius(a.wheel_deg)
    print('=' * 70)
    print('  AGV SQUARE  (no halls)')
    print(f'  {SIDES} x {a.side:g} m straight at {a.speed_mps:.2f} m/s, {a.turn_dir} 90 deg '
          f'after each (IMU), wheel {a.wheel_deg:.0f} deg')
    print(f'  corner radius about {r:.1f} m -> footprint about {a.side + 2 * r:.1f} m square: '
          f'{a.side + r:.1f} m ahead, {r:.1f} m behind, {a.side + 2 * r:.1f} m to the {a.turn_dir}')
    if a.reverse_s > 0.0:
        print(f'  stop <= {a.stop_distance:.2f} m ahead; still blocked after '
              f'{a.reverse_after:.0f} s -> BLIND reverse up to {a.reverse_s:.0f} s, then turn')
        print('  !! keep people out from BEHIND it !!')
    else:
        print(f'  stop <= {a.stop_distance:.2f} m ahead; never reverses, halts after '
              f'{a.hold_timeout:.0f} s blocked')
    print(f'  NO forward stall detection | limit {a.max_run:.0f} s')
    if a.dry_run:
        print('  *** DRY RUN — checks the sensors and prints the plan, commands no motion ***')
    print('=' * 70, flush=True)

    rclpy.init()

    if not a.dry_run:
        if not a.yes and input('Room clear of people, nobody behind it, power within '
                               'reach? (yes/no): ').strip().lower() != 'yes':
            print('Aborting.')
            if rclpy.ok():
                rclpy.shutdown()
            return
        for i in (3, 2, 1):
            print(f'  starting in {i} …', flush=True)
            time.sleep(1.0)

    node = Square(a)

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
              f'{node.n_backups} reverses)', flush=True)
        print(f'  reached side {min(node.leg + 1, SIDES)} of {SIDES} | '
              f'{node.drive_t:.0f} s of forward driving (~{node.drive_t * a.speed_mps:.1f} m '
              f'at {a.speed_mps:.2f} m/s) | heading {node.heading:+.0f} deg | steering bias '
              f'learned {node.bias:+.0f} deg', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
