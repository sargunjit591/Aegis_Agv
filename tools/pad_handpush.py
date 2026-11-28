#!/usr/bin/env python3
"""Hand-push pad check: logs every GPIO26 edge with the rear-lidar range to a
standing drum, so each pad's real position along the travel is known.
usage: pad_handpush.py SECONDS   (motors are never commanded)"""
import sys, time, threading, numpy as np, rclpy, lgpio
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
sys.path.insert(0, '/home/sargunjit/aegis_agv/ubuntu_ros2')
from agv_roam import scan_xy
from hall_odometry import find_header_chip

T = float(sys.argv[1]) if len(sys.argv) > 1 else 60
h = lgpio.gpiochip_open(find_header_chip())
lgpio.gpio_claim_alert(h, 26, lgpio.BOTH_EDGES)
lgpio.gpio_set_debounce_micros(h, 26, 1000)
S, ev, lock = {}, [], threading.Lock()

def edge(_c, _g, lv, _t):
    if lv in (0, 1):
        with lock:
            ev.append((time.monotonic(), lv, S.get('r')))

cb = lgpio.callback(h, 26, lgpio.BOTH_EDGES, edge)
rclpy.init(); n = rclpy.create_node('pad_handpush')

def rear(m):
    x, y = scan_xy(m.ranges, m.angle_min, m.angle_increment, -180.0, 0.25, 10.0)
    s = (x > 0) & (np.abs(y) < 0.5)
    if s.sum() >= 3:
        S['r'] = float(np.sort(x[s])[2])

n.create_subscription(LaserScan, '/scan_rear', rear, qos_profile_sensor_data)
t0 = time.monotonic()
while 'r' not in S:
    rclpy.spin_once(n, timeout_sec=0.1)
r0 = S['r']
print(f'START drum {r0:.3f} m | GPIO26 {lgpio.gpio_read(h, 26)} | push now ({T:.0f} s)', flush=True)
shown = 0
while time.monotonic() - t0 < T:
    rclpy.spin_once(n, timeout_sec=0.05)
    with lock:
        new = ev[shown:]; shown = len(ev)
    for t, lv, r in new:
        print(f'{t - t0:6.2f}s  {"RISE" if lv else "fall"}  moved {(r or r0) - r0:+.3f} m', flush=True)
r1 = S['r']
pos = [round((r or r0) - r0, 3) for t, lv, r in ev if lv == 1]
print(f'END drum {r1:.3f} m -> pushed {r1 - r0:+.3f} m | rises {len(pos)} | falls {sum(1 for e in ev if e[1] == 0)}')
print('pad positions (m from start):', pos)
print('spacing (m):', [round(b - a, 3) for a, b in zip(pos, pos[1:])])
cb.cancel(); lgpio.gpiochip_close(h)
