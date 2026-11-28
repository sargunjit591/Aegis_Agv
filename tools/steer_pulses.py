#!/usr/bin/env python3
"""Repeated standing steer pulses for meter checks.
usage: steer_pulses.py left|right|alt N ON_S GAP_S   (aborts whole run past +-15 deg)"""
import sys, json, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
d, N, ON, GAP = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
dir_of = lambda i: ('left' if i % 2 else 'right') if d == 'alt' else d
rclpy.init(); n = Node('steer_pulses'); pub = n.create_publisher(Twist, 'cmd_vel', 10)
st = {}
n.create_subscription(String, 'agv/status', lambda m: st.update(json.loads(m.data)), 10)
def send(a):
    m = Twist(); m.angular.z = a; pub.publish(m)
def spin_for(s, a):
    t0 = time.monotonic()
    while time.monotonic() - t0 < s:
        send(a); rclpy.spin_once(n, timeout_sec=0.05)
        if a != 0 and abs(st.get('steer_angle_deg', 0)) > 15: return False
    return True
t0 = time.monotonic()
while 'steer_angle_deg' not in st and time.monotonic() - t0 < 3: rclpy.spin_once(n, timeout_sec=0.05)
a0 = st['steer_angle_deg']; print(f'start {a0:+.1f} deg')
for i in range(1, N + 1):
    b = st['steer_angle_deg']
    di = dir_of(i); ok = spin_for(ON, 0.5 if di == 'left' else -0.5)
    s_on = st.get('steer')
    spin_for(GAP, 0.0)
    print(f'pulse {i:2d} {di:5s}: steer={s_on} {b:+.1f} -> {st["steer_angle_deg"]:+.1f} deg (moved {st["steer_angle_deg"]-b:+.1f})')
    if not ok: print('LIMIT +-15 deg hit, aborting'); break
for _ in range(20): send(0.0); rclpy.spin_once(n, timeout_sec=0.05)
print(f'done; end {st["steer_angle_deg"]:+.1f} deg, total {st["steer_angle_deg"]-a0:+.1f}, steer={st.get("steer")}')
