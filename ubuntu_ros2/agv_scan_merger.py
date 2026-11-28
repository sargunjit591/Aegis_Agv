#!/usr/bin/env python3
"""
agv_scan_merger.py — merge the front and rear RPLiDAR C1 scans into one
360° LaserScan in base_link, with the AGV's own body removed.

  /scan_front (laser_front) + /scan_rear (laser_rear)  ->  /scan (base_link)

Geometry (base_link = front lidar position, x forward, y left):
  front lidar   (0, 0),        yaw 180°  (mounted rotated; raw -180° = forward)
  rear lidar    (-0.767, 0),   yaw -1.0° (ICP-calibrated 2026-10-17 against the
                                          front scan, median error 1.9 cm)

Every return is converted to a base_link point, dropped if it falls inside the
footprint box (the front lidar sees the frame up to 0.61 m behind it, the rear
lidar sees the frame ~0.35 m left/right of the front lidar), then binned by
bearing from base_link; each bin keeps the nearest point. Output is a fixed
720-bin scan (0.5°), which slam_toolbox and rf2o both need.

Publishes on each front scan, using the latest rear scan if it is younger
than max_rear_age_s; otherwise publishes front only and warns. The two C1s are
not synchronised (up to ~50 ms apart): ~2.5 cm smear at 0.5 m/s — fine for
slow mapping.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

N_BINS = 720


def scan_to_points(ranges, angle_min, angle_inc, x0, y0, yaw, rmin, rmax):
    """Valid returns of one scan as base_link points (N, 2)."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + np.arange(r.size) * angle_inc + yaw
    ok = np.isfinite(r) & (r >= rmin) & (r <= rmax)
    r, a = r[ok], a[ok]
    return np.column_stack((x0 + r * np.cos(a), y0 + r * np.sin(a)))


def drop_footprint(p, x_lo, x_hi, y_half):
    inside = (p[:, 0] > x_lo) & (p[:, 0] < x_hi) & (np.abs(p[:, 1]) < y_half)
    return p[~inside]


def bin_points(p, n_bins=N_BINS):
    """Nearest range per bearing bin, bearing from base_link origin. inf = empty."""
    out = np.full(n_bins, np.inf, dtype=np.float32)
    if p.size == 0:
        return out
    r = np.hypot(p[:, 0], p[:, 1])
    b = np.arctan2(p[:, 1], p[:, 0])                       # [-pi, pi]
    idx = np.floor((b + math.pi) / (2 * math.pi) * n_bins).astype(int) % n_bins
    np.minimum.at(out, idx, r.astype(np.float32))
    return out


class Merger(Node):
    def __init__(self):
        super().__init__('agv_scan_merger')
        g = lambda k, v: self.declare_parameter(k, v).value
        self.front_yaw = math.radians(g('front_yaw_deg', 180.0))
        self.rear_x = g('rear_x', -0.767)
        self.rear_y = g('rear_y', 0.0)
        self.rear_yaw = math.radians(g('rear_yaw_deg', -1.0))
        self.fp_x_lo = g('footprint_x_min', -1.00)
        self.fp_x_hi = g('footprint_x_max', 0.12)
        self.fp_y = g('footprint_half_width', 0.50)
        self.rmin = g('range_min', 0.15)
        self.rmax = g('range_max', 12.0)
        self.max_rear_age = g('max_rear_age_s', 0.25)
        self.frame = g('frame_id', 'base_link')

        self.rear = None            # (points, receive time)
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_subscription(LaserScan, '/scan_front', self.on_front,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_rear', self.on_rear,
                                 qos_profile_sensor_data)
        self.get_logger().info(
            f'merging /scan_front + /scan_rear -> /scan ({self.frame}); rear lidar at '
            f'({self.rear_x:+.3f}, {self.rear_y:+.3f}) yaw '
            f'{math.degrees(self.rear_yaw):+.1f} deg')

    def _pts(self, m, x0, y0, yaw):
        p = scan_to_points(m.ranges, m.angle_min, m.angle_increment, x0, y0, yaw,
                           max(self.rmin, m.range_min), min(self.rmax, m.range_max))
        return drop_footprint(p, self.fp_x_lo, self.fp_x_hi, self.fp_y)

    def on_rear(self, m):
        self.rear = (self._pts(m, self.rear_x, self.rear_y, self.rear_yaw),
                     self.get_clock().now())

    def on_front(self, m):
        p = self._pts(m, 0.0, 0.0, self.front_yaw)
        now = self.get_clock().now()
        if self.rear is not None and (now - self.rear[1]).nanoseconds * 1e-9 <= self.max_rear_age:
            p = np.vstack((p, self.rear[0]))
        else:
            self.get_logger().warn('rear scan stale — publishing front only',
                                   throttle_duration_sec=2.0)
        out = LaserScan()
        out.header.stamp = m.header.stamp
        out.header.frame_id = self.frame
        out.angle_min = -math.pi
        out.angle_increment = 2 * math.pi / N_BINS
        out.angle_max = out.angle_min + (N_BINS - 1) * out.angle_increment
        out.scan_time = m.scan_time
        out.time_increment = 0.0
        out.range_min = self.rmin
        out.range_max = self.rmax
        out.ranges = bin_points(p).tolist()
        self.pub.publish(out)


def main():
    rclpy.init()
    n = Merger()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
