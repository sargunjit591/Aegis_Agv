#!/usr/bin/env python3
"""Blind reverse pulses. Bridge must run with fixed_speed:=false.

No lidar, no camera: nothing here can see the AGV move, so the operator
watches. Because motion cannot be detected, this does NOT ramp continuously.
It sends one short reverse pulse per voltage with an idle pause between, so
total powered time is bounded at len(--volts) * --pulse seconds.

Aborts (idle + E-stop) if:
  * bridge status goes stale, or the bridge is E-stopped / in MOCK
  * bridge does not report direction 'reverse' at the commanded voltage

Clears a latched E-stop at start (--no-clear-estop to refuse instead).
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String

V_IDLE, V_MAX, MAX_LIN = 0.80, 4.20, 1.0     # bridge defaults
V_HARD_CAP = 1.80                             # never pulse above this blind


class Blind(Node):
    def __init__(self):
        super().__init__('blind_reverse')
        self.status = None
        self.status_t = 0.0
        self.create_subscription(String, 'agv/status', self.on_status, 10)
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.estop = self.create_publisher(Bool, 'agv/estop', 10)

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


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--volts', type=float, nargs='+', default=[1.30, 1.40, 1.50, 1.60])
    p.add_argument('--pulse', type=float, default=1.2, help='s powered per voltage')
    p.add_argument('--pause', type=float, default=2.0, help='s idle between pulses')
    p.add_argument('--no-clear-estop', action='store_true')
    a = p.parse_args()

    if max(a.volts) > V_HARD_CAP or min(a.volts) <= V_IDLE or a.pulse > 2.0:
        print(f'ABORT: volts must be in ({V_IDLE}, {V_HARD_CAP}] and pulse <= 2.0 s')
        return 1

    rclpy.init()
    n = Blind()
    n.spin_for(1.5)
    if n.status is None:
        print('ABORT: no bridge status')
        return 1
    if n.status['mock']:
        print('ABORT: bridge is in MOCK')
        return 1
    if n.status['estopped']:
        if a.no_clear_estop:
            print('ABORT: bridge is E-stopped')
            return 1
        n.stop()                                   # zero command before release
        for _ in range(5):
            n.estop.publish(Bool(data=False))
            n.spin_for(0.05)
        n.spin_for(0.5)
        if n.status['estopped']:
            print('ABORT: E-stop did not clear')
            return 1
        print('E-stop cleared')
    print(f'wheel {n.status["steer_angle_deg"]} deg, dac {n.status["throttle_v"]} V')

    abort = None
    try:
        for v in a.volts:
            lin = -(v - V_IDLE) / (V_MAX - V_IDLE) * MAX_LIN
            t0 = time.monotonic()
            while time.monotonic() - t0 < a.pulse:
                n.send(lin)
                n.spin_for(0.05)
                now = time.monotonic()
                s = n.status
                if now - n.status_t > 0.5:
                    abort = 'stale bridge status'
                elif s['estopped']:
                    abort = 'bridge E-stopped'
                elif now - t0 > 0.8 and (s['direction'] != 'reverse'
                                         or abs(s['throttle_v'] - v) > 0.02):
                    abort = f'bridge not at reverse/{v:.2f} V: {s["direction"]} {s["throttle_v"]}'
                if abort:
                    break
            print(f'  {v:.2f} V  dir={n.status["direction"]} dac={n.status["throttle_v"]}',
                  flush=True)
            n.stop()
            if abort:
                break
            n.spin_for(a.pause)
    finally:
        n.stop(estop=abort is not None)
    n.spin_for(0.5)
    print(f'ABORT: {abort}' if abort else 'done')
    print(f'end: dir={n.status["direction"]} dac={n.status["throttle_v"]} '
          f'estopped={n.status["estopped"]}')
    return 1 if abort else 0


if __name__ == '__main__':
    sys.exit(main())
