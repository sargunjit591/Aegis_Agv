#!/usr/bin/env python3
"""Standing steer to a target wheel angle (AS5600 via /agv/status), bang-bang
with rate look-ahead. For slow steering (~20 deg/s, 2026-11-06).
usage: steer_to.py TARGET_DEG
Aborts: reading past +-60, no movement for 3 s while driving, 15 s total."""
import sys, json, time, rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

tgt = float(sys.argv[1])
rclpy.init(); n = rclpy.create_node('steer_to'); pub = n.create_publisher(Twist, 'cmd_vel', 10); st = {}
n.create_subscription(String, 'agv/status', lambda m: st.update(json.loads(m.data)), 10)

def send(a):
    m = Twist(); m.angular.z = float(a); pub.publish(m)

t0 = time.monotonic()
while 'steer_angle_deg' not in st and time.monotonic() - t0 < 3:
    rclpy.spin_once(n, timeout_sec=0.05)
for _ in range(10):
    send(0.0); rclpy.spin_once(n, timeout_sec=0.05)
a0 = st['steer_angle_deg']; print(f'start {a0:+.1f} -> target {tgt:+.1f}')
why, t0, last_move_t, last_a, lp = 'reached', time.monotonic(), time.monotonic(), a0, 0
try:
    while True:
        rclpy.spin_once(n, timeout_sec=0.03)
        a, rate, now = st['steer_angle_deg'], st.get('steer_rate_dps') or 0.0, time.monotonic()
        if abs(a) > 60: why = f'reading {a:+.1f} past 60'; break
        if abs(a - last_a) > 0.5: last_move_t, last_a = now, a
        if now - last_move_t > 3: why = f'no movement for 3 s at {a:+.1f}'; break
        if now - t0 > 15: why = '15 s limit'; break
        err = tgt - (a + rate * 0.15)          # look-ahead
        if abs(err) <= 1.5: break
        send(0.5 if err > 0 else -0.5)
        if now - lp > 0.5:
            lp = now; print(f'{now - t0:4.1f}s {a:+.1f} deg rate {rate:+.0f}')
finally:
    for _ in range(20):
        send(0.0); rclpy.spin_once(n, timeout_sec=0.05)
    time.sleep(0.5); rclpy.spin_once(n, timeout_sec=0.1)
    print(f'stop ({why}): {st["steer_angle_deg"]:+.1f} deg')
