#!/usr/bin/env python3
"""Fake AGV for testing smooth_approach.py. RUN ONLY ON A SEPARATE ROS_DOMAIN_ID.
Bicycle model (rear axle), wheel steering at --steer-rate, speed from reverse volts,
publishes /scan_rear with the drum circle and /agv/status."""
import argparse, json, math, os, time
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

ap = argparse.ArgumentParser()
ap.add_argument('--drum-back', type=float, default=2.683)   # behind rear lidar
ap.add_argument('--drum-right', type=float, default=0.503)  # right of rear lidar
ap.add_argument('--wheel', type=float, default=-4.2)
ap.add_argument('--steer-rate', type=float, default=35.0)
ap.add_argument('--trim', type=float, default=4.5, help='reading at which the wheel is truly straight')
ap.add_argument('--k', type=float, default=0.8, help='m/s per volt above --v0')
ap.add_argument('--v0', type=float, default=1.05)
ap.add_argument('--steer-tau', type=float, default=0.12, help='wheel spin-up/coast time constant, s')
ap.add_argument('--decel', type=float, default=0.6)
ap.add_argument('--static-v', type=float, default=1.28, help='volts needed to break away')
a = ap.parse_args()


def refuse_if_real_agv(node, wait_s=3.0):
    """Sim safety: abort if any real AGV node is on this ROS domain (2026-11-09 incident)."""
    import time as _t
    real = ('agv_motor_bridge', 'sllidar_rear', 'sllidar_node', 'agv_imu')
    t_end = _t.monotonic() + wait_s
    while _t.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
        seen = [x for x in node.get_node_names() if x in real]
        if seen:
            raise SystemExit(f'REFUSING: real AGV nodes on this domain: {seen}')
L, AX, LL, R = 0.9, 0.133, 0.110, 0.507 / 2
# world = rear-axle frame at start, x fwd, y left
lidar0 = np.array([-AX, LL])
drum = lidar0 + np.array([-a.drum_back, -a.drum_right])
X = Y = th = 0.0
v = 0.0
wheel = a.wheel
wvel = 0.0
volts_rev = 1.33
cmd = (0.0, 0.0, 0.0)
direction = 'forward'
rclpy.init(); n = rclpy.create_node('sim_agv')
refuse_if_real_agv(n)
n.create_subscription(Twist, '/cmd_vel', lambda m: globals().__setitem__('cmd', (m.linear.x, m.angular.z, time.monotonic())), 10)
n.create_subscription(Float32, '/agv/drive_volts_reverse', lambda m: globals().__setitem__('volts_rev', max(0.8, min(1.45, m.data))), 10)
scan_pub = n.create_publisher(LaserScan, '/scan_rear', 10)
st_pub = n.create_publisher(String, '/agv/status', 10)
N = 1440
ang = -math.pi + np.arange(N) * 2 * math.pi / N
last = time.monotonic(); t_scan = 0.0; thr = 0.8


def tick():
    global X, Y, th, v, wheel, wvel, last, t_scan, direction, thr
    now = time.monotonic(); dt = now - last; last = now
    lin, angz, tc = cmd
    if now - tc > 0.5:
        lin = angz = 0.0
    if lin < -0.05:
        direction = 'reverse'
    thr_t = volts_rev if (lin < -0.05 and direction == 'reverse') else 0.8
    thr += max(-0.02, min(0.02, thr_t - thr))
    vt = a.k * (thr - a.v0) if (thr > a.v0 and (v > 0.02 or thr >= a.static_v)) else 0.0
    v += max(-a.decel * dt, min(0.8 * dt, vt - v))         # accel / coast decel
    wt = a.steer_rate if angz > 0.05 else -a.steer_rate if angz < -0.05 else 0.0
    wvel += (wt - wvel) * min(1.0, dt / a.steer_tau)
    wheel += wvel * dt
    d = math.radians(wheel - a.trim)
    ds = -v * dt                                       # reverse
    th += ds * math.tan(d) / L
    X += ds * math.cos(th); Y += ds * math.sin(th)
    st_pub.publish(String(data=json.dumps({'steer_angle_deg': round(wheel, 1), 'direction': direction,
        'grip': 'stop', 'brake': 'released', 'throttle_v': round(thr, 2), 'steer_rate_dps': round(wvel, 1)})))
    if now - t_scan >= 0.1:
        t_scan = now
        c, s = math.cos(th), math.sin(th)
        lp = np.array([X, Y]) + np.array([c * lidar0[0] - s * lidar0[1], s * lidar0[0] + c * lidar0[1]])
        rel = drum - lp
        rb = np.array([c * rel[0] + s * rel[1], -s * rel[0] + c * rel[1]])   # drum in body frame
        ux, uy = np.cos(ang), np.sin(ang)
        b = ux * rb[0] + uy * rb[1]
        disc = b * b - (rb @ rb - R * R)
        r = np.where(disc > 0, b - np.sqrt(np.maximum(disc, 0)), np.inf)
        r = np.where(r > 0.05, r + np.random.normal(0, 0.003, N), np.inf)
        m = LaserScan(); m.header.frame_id = 'laser_rear'
        m.angle_min = -math.pi + math.radians(1.0); m.angle_increment = 2 * math.pi / N
        m.angle_max = m.angle_min + m.angle_increment * (N - 1)
        m.range_min, m.range_max = 0.05, 40.0
        m.ranges = [float(x) for x in r]
        scan_pub.publish(m)
        print(f'SIM t={now:.1f} back={-rb[0]:.3f} right={-rb[1]:+.3f} v={v:.2f} wheel={wheel:+.1f} thr={thr:.2f} hdg={math.degrees(th):+.1f}', flush=True)


n.create_timer(0.02, tick)
rclpy.spin(n)
