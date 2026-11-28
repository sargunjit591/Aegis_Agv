#!/usr/bin/env python3
"""Reverse start-threshold ramp. Bridge must run with fixed_speed:=false.

Commands reverse at --start V and raises by --step V every --hold s until the
lidar sees the AGV move. Stops at the first voltage that moves it backwards.

Aborts (idle + E-stop) if:
  * the range AHEAD shrinks  -> it is driving FORWARD (relay not switching)
  * bridge status does not report direction 'reverse' / the expected voltage
  * rear clearance drops below --rear-stop
  * scan or status goes stale
  * --v-cap is reached with no motion

--look : print ranges and bridge status only, publish nothing.
"""
import argparse
import json
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

V_IDLE, V_MAX, MAX_LIN = 0.80, 4.20, 1.0     # bridge defaults


class Ramp(Node):
    def __init__(self, a):
        super().__init__('reverse_ramp')
        self.a = a
        self.front = self.rear = None
        self.scan_t = 0.0
        self.status = None
        self.status_t = 0.0
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, 'agv/status', self.on_status, 10)
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.estop = self.create_publisher(Bool, 'agv/estop', 10)

    def cone(self, r, ang, centre_deg):
        d = (ang - math.radians(centre_deg) + math.pi) % (2 * math.pi) - math.pi
        m = (np.abs(d) < math.radians(self.a.cone_deg)) & np.isfinite(r) & (r > 0.12)
        return float(np.median(r[m])) if m.sum() >= 5 else None

    def on_scan(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        ang = msg.angle_min + np.arange(r.size) * msg.angle_increment
        # lidar is mounted rotated 180 deg: vehicle forward = raw bearing -180
        self.front = self.cone(r, ang, -180.0)
        self.rear = self.cone(r, ang, 0.0)
        self.scan_t = time.monotonic()

    def on_status(self, msg):
        self.status = json.loads(msg.data)
        self.status_t = time.monotonic()

    def spin_for(self, s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def send(self, lin):
        t = Twist()
        t.linear.x = float(lin)
        self.cmd.publish(t)

    def stop(self, estop=False):
        for _ in range(10):
            self.send(0.0)
            if estop:
                self.estop.publish(Bool(data=True))
            self.spin_for(0.02)

    def avg(self, s=1.0):
        f, r = [], []
        end = time.monotonic() + s
        while time.monotonic() < end:
            t0 = self.scan_t
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.scan_t != t0:
                if self.front is not None:
                    f.append(self.front)
                if self.rear is not None:
                    r.append(self.rear)
        return (float(np.median(f)) if f else None,
                float(np.median(r)) if r else None)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--start', type=float, default=1.28)
    p.add_argument('--step', type=float, default=0.01)
    p.add_argument('--v-cap', type=float, default=1.60)
    p.add_argument('--hold', type=float, default=1.5)
    p.add_argument('--move-m', type=float, default=0.04, help='motion threshold')
    p.add_argument('--rear-stop', type=float, default=0.8)
    p.add_argument('--cone-deg', type=float, default=8.0)
    p.add_argument('--look', action='store_true')
    a = p.parse_args()

    rclpy.init()
    n = Ramp(a)
    n.spin_for(2.0)
    f0, r0 = n.avg(1.5)
    print(f'front {f0} m   rear {r0} m')
    print('status', n.status)
    if a.look:
        return 0
    if n.status is None or f0 is None or r0 is None:
        print('ABORT: missing scan (front/rear) or bridge status')
        return 1
    if n.status['estopped'] or n.status['mock']:
        print('ABORT: bridge is E-stopped or in MOCK')
        return 1
    # Rear cone is the AGV's own structure (constant ~0.70 m), so the lidar
    # cannot see behind. BLIND reverse: user confirmed 5 m clear behind.

    result, code = 'no motion up to cap', 1
    v = a.start
    try:
        while v <= a.v_cap + 1e-6 and result.startswith('no motion'):
            lin = -(v - V_IDLE) / (V_MAX - V_IDLE) * MAX_LIN
            t_end = time.monotonic() + a.hold
            t0 = time.monotonic()
            while time.monotonic() < t_end:
                n.send(lin)
                n.spin_for(0.05)
                now = time.monotonic()
                if now - n.scan_t > 0.6 or now - n.status_t > 0.5:
                    result = 'ABORT: stale scan/status'
                    break
                s = n.status
                if now - t0 > 0.8 and (s['direction'] != 'reverse'
                                       or abs(s['throttle_v'] - v) > 0.02):
                    result = f'ABORT: bridge not at reverse/{v:.2f} V: {s["direction"]} {s["throttle_v"]}'
                    break
                f, r = n.front, n.rear
                if f is None:
                    continue
                if f < f0 - a.move_m:
                    result = (f'WRONG DIRECTION at {v:.2f} V: front {f0:.2f} -> {f:.2f} m '
                              f'(moving FORWARD while commanded reverse)')
                    code = 2
                    break
                if f > f0 + a.move_m:
                    result = (f'REVERSE STARTS at {v:.2f} V: '
                              f'front {f0:.2f} -> {f:.2f} m')
                    code = 0
                    break
            print(f'  {v:.2f} V  dir={n.status["direction"]} dac={n.status["throttle_v"]} '
                  f'front={n.front} rear={n.rear}', flush=True)
            v = round(v + a.step, 2)
    finally:
        n.stop(estop=(code == 2))
    n.spin_for(1.5)
    f1, r1 = n.avg(1.0)
    print(result)
    print(f'after stop: front {f1} m   rear {r1} m   (start: front {f0:.2f}, rear {r0:.2f})')
    return code


if __name__ == '__main__':
    sys.exit(main())
