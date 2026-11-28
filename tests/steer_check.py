#!/usr/bin/env python3
"""Standing steering check: wheel to each --targets angle in turn, NO drive.
Reports, per move, whether the wheel got there and how fast.

Bridge must be running. linear.x is always 0. Stops (zero command) on:
stale bridge status, E-stop, steer_fault, wheel beyond +-45 deg, Ctrl+C.
A move that has not arrived in --move-timeout s is reported as FAILED and
the check carries on with the next one (that is the thing being tested).

    python3 tests/steer_check.py
    python3 tests/steer_check.py --targets 20,-20,0 --repeats 3
"""
import argparse
import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ubuntu_ros2'))
from agv_roam import steer_cmd


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--targets', type=lambda s: [float(v) for v in s.split(',')],
                   default=[20.0, -20.0, 0.0])
    p.add_argument('--repeats', type=int, default=3)
    p.add_argument('--move-timeout', type=float, default=3.0)
    p.add_argument('--tol-deg', type=float, default=3.0)
    a = p.parse_args()
    if max(abs(t) for t in a.targets) > 30.0:
        p.error('targets beyond +-30 deg are not allowed here')

    rclpy.init()
    n = Node('steer_check')
    st = {'t': 0.0, 's': None}

    def on_status(msg):
        st['s'], st['t'] = json.loads(msg.data), time.monotonic()
    n.create_subscription(String, 'agv/status', on_status, 10)
    pub = n.create_publisher(Twist, 'cmd_vel', 10)

    def send(ang):
        m = Twist()
        m.angular.z = float(ang)
        pub.publish(m)

    def spin(dt=0.05):
        rclpy.spin_once(n, timeout_sec=dt)

    t0 = time.monotonic()
    while st['s'] is None and time.monotonic() - t0 < 5.0:
        spin()
    if st['s'] is None:
        print('no /agv/status — is the bridge running?')
        return
    results, abort = [], None
    try:
        for rep in range(a.repeats):
            for tgt in a.targets:
                start = st['s']['steer_angle_deg']
                t_move, holding, peak, held_since = time.monotonic(), False, 0.0, None
                while True:
                    spin()
                    now, s = time.monotonic(), st['s']
                    deg = s.get('steer_angle_deg')
                    if now - st['t'] > 0.5:
                        abort = 'bridge status stale'
                    elif s.get('estopped'):
                        abort = 'bridge is E-stopped'
                    elif s.get('steer_fault'):
                        abort = f'steer_fault: {s["steer_fault"]}'
                    elif deg is None or abs(deg) > 45.0:
                        abort = f'wheel angle {deg}'
                    if abort:
                        break
                    rate = s.get('steer_rate_dps') or 0.0
                    peak = max(peak, abs(rate))
                    ang, holding = steer_cmd(tgt, deg, rate, holding, a.tol_deg, 5.0)
                    send(ang)
                    if holding:
                        held_since = held_since or now
                        if now - held_since > 0.6:           # settled
                            break
                    else:
                        held_since = None
                    if now - t_move > a.move_timeout:
                        break
                for _ in range(5):
                    send(0.0)
                    spin(0.02)
                if abort:
                    break
                end = st['s']['steer_angle_deg']
                ok = abs(end - tgt) <= a.tol_deg + 2.5
                results.append((tgt > start, ok))
                print(f'  {start:+6.1f} -> {tgt:+5.0f} ({"left " if tgt > start else "right"}): '
                      f'ended {end:+6.1f}  peak {peak:4.0f} deg/s  '
                      f'{time.monotonic() - t_move:3.1f} s  {"ok" if ok else "FAILED"}', flush=True)
                t_p = time.monotonic()
                while time.monotonic() - t_p < 0.5:
                    send(0.0)
                    spin()
            if abort:
                break
    except KeyboardInterrupt:
        abort = 'Ctrl+C'
    finally:
        for _ in range(8):
            send(0.0)
            time.sleep(0.02)
    if abort:
        print(f'ABORTED: {abort}')
    for name, left in (('left', True), ('right', False)):
        r = [ok for l, ok in results if l == left]
        print(f'  {name}: {sum(r)} of {len(r)} moves completed')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
