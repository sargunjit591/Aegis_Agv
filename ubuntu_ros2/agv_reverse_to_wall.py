#!/usr/bin/env python3
"""
agv_reverse_to_wall.py — back straight up until the wall behind is ~1.5 m away, then stop.

Uses the REAR RPLiDAR C1 (/scan_rear, /dev/lidar_rear). Straight back is bearing
180° in its raw scan (found 2026-10-17: a person standing 1 m behind the AGV
appeared at -176°). The rear cone is ±--cone-deg about --rear-bearing.

Sequence
  1. checks: bridge status and rear scan fresh, not E-stopped, wheel within
     ±--max-start-steer, wall further than --stop-at + --min-margin
  2. relay prime (only if the bridge is not already in reverse): 0.5 s reverse
     pulse, 2.5 s idle — reverse straight after forward does not move otherwise
     (2026-10-03, roam runs 4–5)
  3. reverse at the bridge's fixed reverse voltage, wheel straight (angular.z 0)
  4. STOP as soon as the rear range is <= --stop-at

Guards (any one halts: zero /cmd_vel, brake left on auto)
  * rear range GROWS by > --wrong-dir-m over 3 scans in a row -> wrong direction
  * rear range shrinks < --stall-m in --stall-s (after the first --stall-s) -> stalled
  * rear scan or bridge status older than --stale-s
  * bridge E-stopped, or wheel drifts past ±--max-steer
  * --max-run seconds elapsed, Ctrl-C

The range is the --pct percentile of the cone (rejects single-point noise but
still sees a narrow wall). Lidar range is used here only as "how far is the
wall", never as distance travelled.

Needs: bridge running (fixed-speed defaults), rear lidar driver:
  ros2 run sllidar_ros2 sllidar_node --ros-args -r __node:=sllidar_rear \
      -r scan:=/scan_rear -p serial_port:=/dev/lidar_rear \
      -p serial_baudrate:=460800 -p frame_id:=laser_rear -p angle_compensate:=true
"""
import argparse
import json
import math
import sys
import time

import numpy as np

PRIME_S = 0.5
PRIME_PAUSE_S = 2.5
WRONG_DIR_SCANS = 3


def rear_range(ranges, angle_min, angle_inc, bearing_deg, cone_deg, pct, ignore_m):
    """Percentile range inside ±cone_deg of bearing_deg; None if no valid return."""
    r = np.asarray(ranges, dtype=float)
    ang = np.degrees(angle_min + np.arange(r.size) * angle_inc)
    d = (ang - bearing_deg + 180.0) % 360.0 - 180.0
    v = r[(np.abs(d) <= cone_deg) & np.isfinite(r) & (r > ignore_m)]
    return float(np.percentile(v, pct)) if v.size else None


class Mission:
    """Pure decision logic. step() returns (linear_x, done, message)."""

    def __init__(self, a):
        self.a = a
        self.state = 'CHECK'
        self.t_state = None
        self.r_min = None        # smallest rear range seen while reversing
        self.grow = 0            # consecutive scans with the range grown
        self.hist = []           # (t, rear) while reversing

    def _goto(self, s, now):
        self.state, self.t_state = s, now

    def step(self, now, rear, scan_age, status, status_age, new_scan):
        a = self.a
        if scan_age is None or scan_age > a.stale_s:
            return 0.0, True, 'HALT: rear scan stale'
        if status is None or status_age > a.stale_s:
            return 0.0, True, 'HALT: bridge status stale'
        if status.get('estopped'):
            return 0.0, True, 'HALT: bridge is E-stopped'
        steer = status.get('steer_angle_deg')
        if steer is None:
            return 0.0, True, 'HALT: no steering angle from bridge'

        if self.state == 'CHECK':
            if abs(steer) > a.max_start_steer:
                return 0.0, True, f'REFUSED: wheel at {steer:+.1f} deg — straighten first'
            if rear is None:
                return 0.0, True, 'REFUSED: no returns in the rear cone'
            if rear <= a.stop_at + a.min_margin:
                return 0.0, True, (f'REFUSED: wall already {rear:.2f} m behind '
                                   f'(stop at {a.stop_at:.2f})')
            self._goto('PRIME' if status.get('direction') != 'reverse' else 'REVERSE', now)
            return 0.0, False, f'start: wall {rear:.2f} m behind, wheel {steer:+.1f} deg'

        if abs(steer) > a.max_steer:
            return 0.0, True, f'HALT: wheel drifted to {steer:+.1f} deg'

        t_in = now - self.t_state
        if self.state == 'PRIME':
            if t_in < PRIME_S:
                return -a.speed, False, None
            if t_in < PRIME_S + PRIME_PAUSE_S:
                return 0.0, False, None
            self._goto('REVERSE', now)
            return 0.0, False, 'relay primed, reversing'

        # REVERSE
        if rear is not None and rear <= a.stop_at:
            return 0.0, True, f'DONE: wall {rear:.2f} m behind'
        if new_scan and rear is not None:
            if self.r_min is not None and rear - self.r_min > a.wrong_dir_m:
                self.grow += 1
            else:
                self.grow = 0
            self.r_min = rear if self.r_min is None else min(self.r_min, rear)
            self.hist.append((now, rear))
            if self.grow >= WRONG_DIR_SCANS:
                return 0.0, True, (f'HALT: wall getting FURTHER ({self.r_min:.2f} -> '
                                   f'{rear:.2f} m) — moving forward?')
        if t_in >= a.stall_s * 2:
            old = [r for t, r in self.hist if t <= now - a.stall_s]
            if old and old[-1] - min(r for _, r in self.hist) < a.stall_m:
                return 0.0, True, (f'HALT: stalled — rear range moved < {a.stall_m:.2f} m '
                                   f'in {a.stall_s:.1f} s')
        return -a.speed, False, None


def parse(argv=None):
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--stop-at', type=float, default=1.5, help='stop when wall is this close, m')
    p.add_argument('--min-margin', type=float, default=0.3,
                   help='refuse to start unless wall > stop-at + this, m')
    p.add_argument('--rear-bearing', type=float, default=180.0)
    p.add_argument('--cone-deg', type=float, default=15.0)
    p.add_argument('--pct', type=float, default=10.0)
    p.add_argument('--ignore-closer-than', type=float, default=0.12)
    p.add_argument('--speed', type=float, default=0.5,
                   help='|linear.x|; fixed-speed bridge uses only the sign')
    p.add_argument('--max-start-steer', type=float, default=10.0)
    p.add_argument('--max-steer', type=float, default=15.0)
    p.add_argument('--wrong-dir-m', type=float, default=0.3)
    p.add_argument('--stall-s', type=float, default=3.0)
    p.add_argument('--stall-m', type=float, default=0.08)
    p.add_argument('--stale-s', type=float, default=0.6)
    p.add_argument('--max-run', type=float, default=40.0)
    p.add_argument('--scan-topic', default='/scan_rear')
    p.add_argument('--dry-run', action='store_true',
                   help='read sensors and report, publish nothing')
    p.add_argument('--yes', action='store_true', help='skip the confirmation prompt')
    return p.parse_args(argv)


def main():
    a = parse()
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    class Runner(Node):
        def __init__(self):
            super().__init__('agv_reverse_to_wall')
            self.rear = None
            self.scan_t = None
            self.new_scan = False
            self.status = None
            self.status_t = None
            self.create_subscription(LaserScan, a.scan_topic, self.on_scan, 10)
            self.create_subscription(String, '/agv/status', self.on_status, 10)
            self.pub = None if a.dry_run else self.create_publisher(Twist, '/cmd_vel', 10)

        def on_scan(self, m):
            self.rear = rear_range(m.ranges, m.angle_min, m.angle_increment, a.rear_bearing,
                                   a.cone_deg, a.pct, a.ignore_closer_than)
            self.scan_t = time.monotonic()
            self.new_scan = True

        def on_status(self, m):
            try:
                self.status = json.loads(m.data)
                self.status_t = time.monotonic()
            except ValueError:
                pass

        def send(self, lin):
            if self.pub is None:
                return
            t = Twist()
            t.linear.x = float(lin)
            self.pub.publish(t)

    rclpy.init()
    n = Runner()
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 3.0 and (n.scan_t is None or n.status_t is None):
            rclpy.spin_once(n, timeout_sec=0.1)
        if n.scan_t is None:
            print(f'no {a.scan_topic} — is the rear lidar driver running?'); return 1
        if n.status_t is None:
            print('no /agv/status — is the bridge running?'); return 1
        st = n.status
        print(f'rear wall {n.rear if n.rear is None else round(n.rear, 2)} m | wheel '
              f'{st.get("steer_angle_deg")} deg | direction {st.get("direction")} | '
              f'reverse drive {st.get("drive_v_reverse")} V | estop {st.get("estopped")} | '
              f'mock {st.get("mock")}')
        print(f'plan: reverse straight until rear range <= {a.stop_at:.2f} m '
              f'(max {a.max_run:.0f} s)')
        if a.dry_run:
            print('dry run: nothing published'); return 0
        if not a.yes and input('type GO to move the AGV: ').strip() != 'GO':
            print('aborted'); return 1

        m = Mission(a)
        t0 = time.monotonic()
        last_log = 0.0
        while True:
            rclpy.spin_once(n, timeout_sec=0.02)
            now = time.monotonic()
            if now - t0 > a.max_run:
                n.send(0.0); print(f'HALT: max run {a.max_run:.0f} s'); break
            lin, done, msg = m.step(
                now, n.rear,
                None if n.scan_t is None else now - n.scan_t,
                n.status, now - n.status_t, n.new_scan)
            n.new_scan = False
            n.send(lin)
            if msg:
                print(f'[{now - t0:5.1f} s] {msg}')
            if done:
                break
            if now - last_log > 0.5 and m.state == 'REVERSE':
                last_log = now
                print(f'[{now - t0:5.1f} s] reversing, wall {n.rear} m, '
                      f'throttle {n.status.get("throttle_v")} V, '
                      f'wheel {n.status.get("steer_angle_deg")} deg')
    except KeyboardInterrupt:
        print('Ctrl-C')
    finally:
        for _ in range(10):          # make sure the bridge sees zero
            n.send(0.0)
            time.sleep(0.05)
        n.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
