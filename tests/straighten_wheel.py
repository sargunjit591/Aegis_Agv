#!/usr/bin/env python3
"""
Straighten the steered wheel to 0 deg, standing still (linear.x = 0).

Bang-bang with the roam's look-ahead (agv_roam.steer_cmd). Publishes
/cmd_vel angular.z only. Stops on: target reached, 3 s limit, stale bridge
status, E-stop / steer fault, wheel not moving, or wheel moving the WRONG
way (sign error). If this script dies the bridge watchdog stops the motor.

  python3 straighten_wheel.py
"""
import json
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'ubuntu_ros2'))
from agv_roam import steer_cmd  # noqa: E402

MAX_S = 3.0          # under the bridge's 4 s steer_max_run_s backstop
TOL_DEG = 5.0
DEAD_S = 1.0         # commanded this long and moved < DEAD_DEG = dead
DEAD_DEG = 3.0
WRONG_WAY_DEG = 4.0  # error grew by this much = sign is wrong


def main():
    rclpy.init()
    node = rclpy.create_node('straighten_wheel')
    st = {'t': 0.0}

    def on_status(msg):
        try:
            s = json.loads(msg.data)
        except Exception:
            return
        st.update(deg=s.get('steer_angle_deg'), rate=s.get('steer_rate_dps') or 0.0,
                  fault=s.get('steer_fault'), estop=bool(s.get('estopped')),
                  t=time.monotonic())

    node.create_subscription(String, '/agv/status', on_status, 10)
    pub = node.create_publisher(Twist, '/cmd_vel', 10)

    def send(ang):
        m = Twist()
        m.angular.z = float(ang)
        pub.publish(m)

    t0 = time.monotonic()
    while time.monotonic() - st['t'] > 0.5 or st.get('deg') is None:
        rclpy.spin_once(node, timeout_sec=0.05)
        if time.monotonic() - t0 > 5.0:
            print('RESULT: no /agv/status — is the bridge running?')
            return
    start = st['deg']
    print(f'wheel at {start:+.1f} deg -> 0', flush=True)

    result, holding, t0 = None, False, time.monotonic()
    try:
        while result is None:
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            deg = st['deg']
            if now - st['t'] > 0.5:
                result = 'bridge status stale'
            elif st['estop'] or st['fault']:
                result = f'bridge estop={st["estop"]} fault={st["fault"]}'
            elif abs(deg) - abs(start) > WRONG_WAY_DEG:
                result = f'wheel moving the WRONG way ({start:+.1f} -> {deg:+.1f})'
            elif now - t0 > DEAD_S and abs(deg - start) < DEAD_DEG:
                result = f'wheel not moving (still {deg:+.1f}) — 24 V / BTS7960?'
            elif now - t0 > MAX_S:
                result = f'time limit, wheel at {deg:+.1f}'
            else:
                ang, holding = steer_cmd(0.0, deg, st['rate'], holding, TOL_DEG, TOL_DEG)
                if holding:
                    result = 'on target'
                else:
                    send(ang)
    finally:
        for _ in range(6):
            send(0.0)
            time.sleep(0.02)
    t1 = time.monotonic()
    while time.monotonic() - t1 < 1.0:      # let it coast, report the resting angle
        rclpy.spin_once(node, timeout_sec=0.05)
    print(f'RESULT: {result} — wheel rests at {st["deg"]:+.1f} deg', flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
