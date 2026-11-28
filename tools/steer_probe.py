#!/usr/bin/env python3
"""Standing steer test: pulse open-loop steering, log AS5600 angle.
usage: steer_probe.py left|right [seconds<=2.0]   (aborts past +-15 deg)"""
import sys, json, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
d = sys.argv[1]; T = min(float(sys.argv[2]) if len(sys.argv) > 2 else 0.6, 2.0)
ang = 0.5 if d == 'left' else -0.5
rclpy.init(); n = Node('steer_probe'); pub = n.create_publisher(Twist, 'cmd_vel', 10)
st = {}
n.create_subscription(String, 'agv/status', lambda m: st.update(json.loads(m.data)), 10)
t0 = time.monotonic()
while 'steer_angle_deg' not in st and time.monotonic() - t0 < 3: rclpy.spin_once(n, timeout_sec=0.05)
a0 = st['steer_angle_deg']; print(f'start {a0:+.1f} deg')
def send(a):
    m = Twist(); m.angular.z = a; pub.publish(m)
t0 = time.monotonic(); why = 'time'
while time.monotonic() - t0 < T:
    send(ang); rclpy.spin_once(n, timeout_sec=0.05)
    print(f'{time.monotonic()-t0:4.2f}s steer={st.get("steer")} {st["steer_angle_deg"]:+.1f} deg rate {st["steer_rate_dps"]:+.0f}')
    if (ang > 0 and st["steer_angle_deg"] > 15) or (ang < 0 and st["steer_angle_deg"] < -15): why = "limit"; break
for _ in range(20): send(0.0); rclpy.spin_once(n, timeout_sec=0.05)
print(f'stopped ({why}); end {st["steer_angle_deg"]:+.1f} deg, moved {st["steer_angle_deg"]-a0:+.1f} deg, steer={st.get("steer")}')
