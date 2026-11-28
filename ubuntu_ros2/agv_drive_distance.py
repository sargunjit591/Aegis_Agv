#!/usr/bin/env python3
"""
============================================================
PROJECT AEGIS — DRIVE STRAIGHT A SET DISTANCE (rev sensor + halls)
============================================================
Forward, wheel straight, heading held on the IMU, stops when the fused
distance (wheel_distance.FusedDistance: rear-right rev sensor on GPIO26
+ hall B/C count, time fallback when the halls drop out) reaches
--distance minus --coarse-lead (full fixed speed, ~0.6 m/s: coasts
0.6-1.2 m even with the brake). It waits until the AGV stands, then sends
short forward pulses from standstill, each sized from how far the last one
went, until within --tolerance. The bridge fires its brake pulse on each
stop. It then watches the coast for a few seconds and reports the final
distance.

  Best start: target UNDER the sensor (GPIO26 reads 1) — its first exit
  is then the zero and the whole run is anchored to the sensor. Otherwise
  the start to the first crossing comes from the halls / time (<= 1 turn).

SAFETY
  * NEVER reverses
  * lidar: anything inside --stop-distance in the corridor ahead -> halt
  * halts on stale scan / bridge status / IMU, E-stop, steering fault or
    dead steering, bridge in proportional mode, heading > 20 deg off
  * rev sensor must cross at least once every --max-gap-m of estimated
    travel (time x speed): no crossing = stall or sensor fault -> halt
  * backstop: drive time > --max-drive-s -> halt
  * Ctrl-C stops the AGV. E-stop from another terminal:
      ros2 topic pub --once /agv/estop std_msgs/msg/Bool "{data: true}"
  Claims GPIO 17/27/22 (halls) and 26 (rev sensor): do not run with
  wheel_rev_check / hall_odometry / agv_roam.

PREREQUISITES (running)
  front lidar (sllidar_ros2, raw scan, forward bearing -180),
  agv_motor_bridge.py (defaults = fixed-speed), agv_imu_node.py

USAGE
  python3 agv_drive_distance.py --dry-run
  python3 agv_drive_distance.py --distance 5 --yes
============================================================
"""

import argparse
import json
import signal
import threading
import time

import lgpio
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from agv_roam import (scan_xy, corridor_min, steer_cmd, overdriven,
                      START_ALIGN_DEG, STEER_DEAD_S, STEER_DEAD_DEG, TURN_MAX_S)
from agv_timed_route import wrap180, trim
from hall_odometry import HALL_A, HALL_B, HALL_C, HallCounterBC, find_header_chip
from wheel_distance import (CIRCUMFERENCE_M, COUNTS_PER_REV_BC, NOMINAL_SPEED_MPS,
                            FusedDistance)

REV_PIN = 26
REV_DEBOUNCE_US = 1000
OFF_HEADING_DEG = 20.0
COAST_WATCH_S = 4.0         # keep counting this long after the stop command
SETTLE_MIN_S = 2.4          # outlasts the bridge's 2 s brake pulse
SETTLE_STILL_S = 0.5        # no hall count change for this long = standing
SETTLE_TIMEOUT_S = 12.0
MAX_CREEP_PULSES = 12
PULSE_FIRST_S = 0.6
PULSE_MIN_S = 0.4
PULSE_MAX_S = 2.5
CREEP_AIM = 0.8             # aim each pulse at this fraction of what is left


def min_push(pulses, prior):
    """Smallest distance a creep push is known to move: the least any push
    that moved has moved this run, else the prior."""
    moved = [s for _, s in pulses if s >= 0.01]
    return min(moved) if moved else prior


def next_pulse(remaining, last_t, last_s):
    """Creep pulse length (s) for `remaining` metres, from the last pulse
    (last_t s moved last_s m). Constant-acceleration model: travel ~ t^2.
    None = the longest pulse already did not move it."""
    if last_t is None:
        return PULSE_FIRST_S
    if last_s < 0.01:                          # did not move
        if last_t >= PULSE_MAX_S:
            return None
        return min(last_t * 1.5, PULSE_MAX_S)
    t = last_t * (CREEP_AIM * remaining / last_s) ** 0.5
    return min(max(t, PULSE_MIN_S), PULSE_MAX_S)


class DriveDistance(Node):

    def __init__(self, a, h):
        super().__init__('agv_drive_distance')
        self.a = a
        self.h = h
        self.clock = time.monotonic
        self.state = 'WAIT'
        self.result = None
        self.t_state = self.clock()
        self.t_start = None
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
        self.heading = 0.0

        self.target = 0.0
        self.holding = False
        self.steer_ang = 0.0
        self.steer_since = 0.0
        self.steer_from = 0.0

        # ---- distance: halls + rev sensor ----
        self.lock = threading.Lock()
        self.hc = HallCounterBC(h, [HALL_A, HALL_B, HALL_C])
        lgpio.gpio_claim_alert(h, a.rev_pin, lgpio.BOTH_EDGES)
        lgpio.gpio_set_debounce_micros(h, a.rev_pin, REV_DEBOUNCE_US)
        self.fd = FusedDistance(a.circumference, a.counts_per_rev,
                                nominal_speed=a.speed_mps)
        self.fd.reset(self.hc.snapshot()[0], self.clock(), in_zone=self.zone())
        self.gap_t = 0.0            # drive time since the last crossing (or start)
        self.events = []
        self.hall_start = 0
        self.moved = False
        self.settle_hall = 0
        self.settle_since = 0.0
        self.pulse_t = None         # length of the creep pulse just sent
        self.pulse_from = 0.0
        self.last_t = self.last_s = None
        self.pulses = []            # (pulse s, metres moved)
        self.rev_cb = lgpio.callback(h, a.rev_pin, lgpio.BOTH_EDGES, self.on_rev)

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos)
        self.create_subscription(String, '/agv/status', self.on_status, 10)
        self.create_subscription(String, '/agv/imu', self.on_imu, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(1.0 / 20.0, self.tick)

    # ================= inputs =================
    def zone(self):
        raw = lgpio.gpio_read(self.h, self.a.rev_pin)
        return bool((1 - raw) if self.a.active_low else raw)

    def on_rev(self, _chip, _gpio, raw, _tick):
        if raw not in (0, 1):
            return
        lv = (1 - raw) if self.a.active_low else raw
        t, hall = self.clock(), self.hc.snapshot()[0]
        with self.lock:
            ev = self.fd.on_edge(t, lv, 1, hall)     # forward only: never reverses
            if ev in ('first', 'cross+'):
                self.gap_t = 0.0
            if ev:
                self.events.append((t, ev, self.fd.distance(hall, t),
                                    self.fd.last_turn_counts, self.fd.mode))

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
            # no steering commanded: the dead-steering check must not keep
            # timing a command that was replaced by a stop (SETTLE false halt)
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
        self.state = 'COAST'
        for _ in range(6):
            self.drive(0.0, 0.0)
            time.sleep(0.02)

    def goto(self, state):
        self.state = state
        self.t_state = self.clock()
        self.holding = False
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

    def start_drive(self):
        """Zero the distance here, standing still, wheel straight."""
        now = self.clock()
        self.hall_start = self.hc.snapshot()[0]
        self.moved = False
        with self.lock:
            self.fd.reset(self.hall_start, now, in_zone=self.zone())
            self.gap_t = 0.0
            if self.fd.in_zone:
                self.get_logger().info('rev sensor ON the target — exact start')
        self.goto('DRIVE')

    def dist(self):
        hall = self.hc.snapshot()[0]
        with self.lock:
            return self.fd.distance(hall, self.clock())

    # ================= loop =================
    def tick(self):
        a = self.a
        now = self.clock()
        dt = 0.0 if self.t_last is None else min(now - self.t_last, 0.2)
        self.t_last = now

        if self.state in ('COAST', 'DONE'):
            self.drive(0.0, 0.0)
            if self.state == 'COAST' and now - self.t_stop >= COAST_WATCH_S:
                self.state = 'DONE'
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
            on_target = self.zone()
            self.get_logger().info(
                f'PLAN forward {a.distance:.3f} m (coarse stop at '
                f'{a.distance - a.coarse_lead:.3f} m, then creep to +-{a.tolerance:.2f} m) | rev sensor '
                f'{"ON the target — exact start" if on_target else "off the target — start offset from halls/time"}'
                f' | lidar ahead {"--" if ahead is None else f"{ahead:.2f} m"} | wheel '
                f'{self.steer_deg:+.1f} deg | drive {self.v_fwd} V')
            if ahead is not None and ahead <= a.distance + a.stop_distance:
                self.get_logger().warn(f'something {ahead:.2f} m ahead — the run will '
                                       f'stop for it at {a.stop_distance:.2f} m')
            if a.dry_run:
                self.halt('dry run — sensors up, plan printed, no motion')
                return
            self.t_start = now
            self.imu_last = self.imu_yaw
            if abs(self.steer_deg) > START_ALIGN_DEG:
                self.goto('ALIGN')
            else:
                self.start_drive()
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
        if (self.steer_ang and now - self.steer_since > STEER_DEAD_S
                and abs(self.steer_deg - self.steer_from) < STEER_DEAD_DEG):
            self.halt('steering not responding'); return
        if self.drive_t > a.max_drive_s:
            self.halt(f'backstop: {a.max_drive_s:.0f} s of driving'); return

        self.heading += self.sign * wrap180(self.imu_yaw - self.imu_last)
        self.imu_last = self.imu_yaw

        x, y = self.xy
        front = corridor_min(x, y, a.half_width, a.noise_reject)
        ahead = 99.0 if front is None else front

        if self.state == 'ALIGN':
            self.drive(0.0, self.steer(0.0))
            if self.holding or now - self.t_state > TURN_MAX_S:
                self.start_drive()
            return

        d = self.dist()
        with self.lock:
            gap_m = self.gap_t * self.fd.speed
            fd = self.fd
            seen = (f'dist {d:6.3f} m [{fd.mode}] | turns {fd.turns} | lidar '
                    f'{"  -- " if front is None else f"{front:5.2f}"} | heading '
                    f'{self.heading:+5.1f} | wheel {self.steer_deg:+5.1f}')
        if ahead <= a.stop_distance:
            self.halt(f'object {ahead:.2f} m ahead — {seen}'); return
        if abs(self.heading) > OFF_HEADING_DEG:
            self.halt(f'heading {self.heading:+.0f} deg off straight — {seen}'); return
        if d > a.distance + a.tolerance:
            self.halt(f'OVERSHOT: {d:.3f} m (never reverses) — {seen}'); return

        # ---------- SETTLE: standing, brake pulse done, wheel still ----------
        if self.state == 'SETTLE':
            self.drive(0.0, 0.0)
            hall = self.hc.snapshot()[0]
            t_in = now - self.t_state
            if hall != self.settle_hall:
                self.settle_hall, self.settle_since = hall, now
            if t_in > SETTLE_TIMEOUT_S:
                self.halt(f'still rolling {SETTLE_TIMEOUT_S:.0f} s after the stop — {seen}'); return
            if t_in < SETTLE_MIN_S or now - self.settle_since < SETTLE_STILL_S:
                return
            if self.pulse_t is not None:
                moved = d - self.pulse_from
                self.pulses.append((self.pulse_t, moved))
                self.get_logger().info(f'creep pulse {self.pulse_t:.2f} s moved {moved:.3f} m')
                self.last_t, self.last_s = self.pulse_t, moved
            r = a.distance - d
            if r <= a.tolerance:
                self.halt(f'DONE at {d:.3f} m (target {a.distance:.3f}, '
                          f'{len(self.pulses)} creep pulses)'); return
            step = min_push(self.pulses, a.min_creep_m)
            if r < step:
                # any push would overshoot by more than we are short (never reverses)
                self.halt(f'DONE SHORT at {d:.3f} m, {r:.3f} m short — the smallest '
                          f'push moves ~{step:.2f} m ({len(self.pulses)} creep pulses)'); return
            if len(self.pulses) >= MAX_CREEP_PULSES:
                self.halt(f'{MAX_CREEP_PULSES} creep pulses used, at {d:.3f} m'); return
            t_p = next_pulse(r, self.last_t, self.last_s)
            if t_p is None:
                self.halt(f'creep: no motion even at {PULSE_MAX_S:.1f} s pulses, at {d:.3f} m'); return
            self.pulse_t, self.pulse_from = t_p, d
            self.get_logger().info(f'{r:.3f} m to go — creep pulse {t_p:.2f} s')
            self.goto('CREEP')
            return

        # ---------- CREEP: one short forward pulse ----------
        if self.state == 'CREEP':
            if now - self.t_state >= self.pulse_t or d >= a.distance - a.tolerance:
                self.to_settle(); return
            # small linear.x selects the bridge's creep voltage (drive_volts_creep)
            self.drive(a.creep_speed, self.steer(trim(-self.heading)))
            self.drive_t += dt
            self.get_logger().info(f'CREEP {seen}', throttle_duration_sec=0.25)
            return

        # ---------- DRIVE: full fixed speed to the coarse stop ----------
        if not self.moved and self.hc.snapshot()[0] != self.hall_start:
            self.moved = True           # time fallback counts from first motion
            with self.lock:
                if not self.fd.anchored:
                    self.fd.t0 = now
        if gap_m > a.max_gap_m:
            self.halt(f'no rev-sensor crossing for ~{gap_m:.1f} m of driving '
                      f'({self.gap_t:.1f} s): stalled, or the sensor / GPIO{a.rev_pin} '
                      f'is not triggering — {seen}'); return
        if d >= a.distance - a.coarse_lead:
            self.get_logger().info(f'coarse stop at {d:.3f} m')
            self.to_settle(); return

        self.drive(a.speed, self.steer(trim(-self.heading)))
        self.drive_t += dt
        with self.lock:
            self.gap_t += dt
        self.get_logger().info(f'DRIVE {seen}', throttle_duration_sec=0.5)

    def to_settle(self):
        for _ in range(3):
            self.drive(0.0, 0.0)
        self.settle_hall = self.hc.snapshot()[0]
        self.settle_since = self.clock()
        self.goto('SETTLE')


def build_parser():
    p = argparse.ArgumentParser(description='AGV: straight forward a set distance '
                                            '(rev sensor + halls)')
    p.add_argument('--distance', type=float, default=5.0, help='metres')
    p.add_argument('--coarse-lead', type=float, default=1.5,
                   help='full-speed drive stops this far short; creep pulses do the rest, m')
    p.add_argument('--tolerance', type=float, default=0.03,
                   help='done when within this of the target, m')
    p.add_argument('--circumference', type=float, default=CIRCUMFERENCE_M)
    p.add_argument('--counts-per-rev', type=int, default=COUNTS_PER_REV_BC)
    p.add_argument('--speed-mps', type=float, default=NOMINAL_SPEED_MPS,
                   help='nominal ground speed, until a full turn measures it')
    p.add_argument('--rev-pin', type=int, default=REV_PIN)
    p.add_argument('--active-low', action='store_true',
                   help='rev sensor line is LOW on the target')
    p.add_argument('--max-gap-m', type=float, default=2.5,
                   help='halt if no crossing within this much estimated travel')
    p.add_argument('--max-drive-s', type=float, default=None,
                   help='backstop, default 2 x distance / speed-mps + 10')
    p.add_argument('--imu-sign', choices=('left', 'right'), default='right')
    p.add_argument('--stop-distance', type=float, default=0.8)
    p.add_argument('--half-width', type=float, default=0.55)
    p.add_argument('--steer-tol-deg', type=float, default=3.0)
    p.add_argument('--steer-rearm-deg', type=float, default=5.0)
    p.add_argument('--speed', type=float, default=0.5,
                   help='cmd_vel linear.x (fixed-speed bridge: only the sign matters)')
    p.add_argument('--creep-speed', type=float, default=0.10,
                   help='cmd_vel linear.x for creep pushes; <= the bridge creep_linear_max '
                        '(0.15) selects its gentler drive_volts_creep')
    p.add_argument('--min-creep-m', type=float, default=0.15,
                   help='assumed smallest push travel until a push is measured; '
                        'finish short instead of pushing when less than this is left')
    p.add_argument('--forward-bearing', type=float, default=-180.0)
    p.add_argument('--ignore-closer-than', type=float, default=0.12)
    p.add_argument('--noise-reject', type=int, default=2)
    p.add_argument('--gpiochip', type=int, default=-1)
    p.add_argument('--yes', action='store_true')
    p.add_argument('--dry-run', action='store_true')
    return p


def main():
    p = build_parser()
    a = p.parse_args()
    if a.distance <= 0.0 or a.distance > 20.0:
        p.error('--distance must be 0..20 m')
    if not 0.02 < a.creep_speed <= a.speed:
        p.error('--creep-speed must be above the bridge deadband (0.02) and <= --speed')
    if a.max_drive_s is None:
        a.max_drive_s = 2.0 * a.distance / a.speed_mps + 10.0

    chip = a.gpiochip if a.gpiochip >= 0 else find_header_chip()
    h = lgpio.gpiochip_open(chip)
    print('=' * 70)
    print(f'  AGV DRIVE DISTANCE  forward {a.distance:.3f} m, never reverses  [gpiochip{chip}]')
    print(f'  rev sensor GPIO{a.rev_pin}, C {a.circumference:.3f} m, {a.counts_per_rev} '
          f'hall counts/turn | lidar stop {a.stop_distance:.2f} m | backstop '
          f'{a.max_drive_s:.0f} s')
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

    node = DriveDistance(a, h)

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
        final = node.dist()
        fd = node.fd
        print('\n' + '=' * 70)
        print(f'RESULT: {node.result}')
        print(f'  final distance  : {final:.3f} m  (target {a.distance:.3f} m, '
              f'error {final - a.distance:+.3f} m, after {COAST_WATCH_S:.0f} s coast watch)')
        print(f'  turns {fd.turns}  crossings {fd.crossings}  mode {fd.mode}  '
              f'speed {fd.speed:.3f} m/s  start offset {fd.offset_m():.3f} m'
              f'{"  (started on target)" if fd.started_in_zone else ""}')
        print(f'  hall counts per turn (last) {fd.last_turn_counts}  short turns '
              f'{fd.short_turns}  hall-only {fd.hall_only(node.hc.snapshot()[0]):.3f} m')
        for t, ev, dd, n, mode in node.events:
            print(f'    {t - (node.t_start or t):6.2f}s  {ev:8s} {dd:6.3f} m  '
                  f'counts {n}  [{mode}]')
        print('=' * 70, flush=True)
        try:
            node.rev_cb.cancel()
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
