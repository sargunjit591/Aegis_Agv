#!/usr/bin/env python3
"""Camera floor check (OAK-D Lite, parked AGV, read-only).

Grabs one RGB + aligned depth frame, fits the floor plane in depth to get the
camera's pitch and roll, then finds bright floor marks (white stripes now,
coloured tape later) and projects them onto the floor using the measured lens
height. Prints each mark's distance and writes an annotated image and a
bird's-eye view.

Distances are on the floor, measured from the point directly below the lens:
  fwd  = straight ahead along the camera's heading
  left = + to the left
Publishes nothing. Needs the depthai driver running:
  ros2 launch depthai_ros_driver camera.launch.py \
      params_file:=$HOME/aegis_agv/config/oakd_lite_params.yaml
"""
import argparse
import math
import os
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


def grab(n_depth=20, timeout=20.0):
    """Latest RGB frame, per-pixel median of n_depth depth frames (m, aligned to
    RGB; 0 = no data), RGB camera_info. Single depth frames are too noisy for a
    stable pitch."""
    br = CvBridge()
    got = {'depth': []}
    rclpy.init()
    node = Node('cam_floor_check')

    def on_rgb(m):
        got['rgb'] = br.imgmsg_to_cv2(m, 'bgr8')

    def on_depth(m):
        if len(got['depth']) < n_depth:
            got['depth'].append(br.imgmsg_to_cv2(m, 'passthrough').copy())

    node.create_subscription(Image, '/oak/rgb/image_raw', on_rgb, 5)
    node.create_subscription(Image, '/oak/stereo/image_raw', on_depth, 5)
    node.create_subscription(CameraInfo, '/oak/rgb/camera_info',
                             lambda m: got.setdefault('info', m), 5)
    t0 = time.time()
    while (len(got['depth']) < n_depth or 'rgb' not in got or 'info' not in got) \
            and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if 'rgb' not in got or 'info' not in got or len(got['depth']) < 3:
        raise SystemExit('no camera data — is the depthai driver running?')
    stack = np.stack(got['depth']).astype(np.float32) / 1000.0
    stack[stack <= 0] = np.nan
    with np.errstate(all='ignore'):
        depth = np.nanmedian(stack, axis=0)
    depth = np.nan_to_num(depth, nan=0.0)
    info = got['info']
    K = np.array(info.k, dtype=np.float64).reshape(3, 3)
    D = np.array(info.d, dtype=np.float64)
    print(f'depth frames averaged: {len(got["depth"])}')
    return got['rgb'], depth, K, D


def rays(uv, K, D):
    """Pixel coords (N,2) -> unit-z rays (N,3) in the optical frame (x right, y down, z fwd)."""
    n = cv2.undistortPoints(uv.reshape(-1, 1, 2).astype(np.float64), K, D).reshape(-1, 2)
    return np.hstack([n, np.ones((len(n), 1))])


def fit_floor(depth, K, D, row_from=0.62, step=4, iters=600, tol=0.015, z_max=3.5, seed=0):
    """RANSAC plane on depth points in the lower image. Returns (up, h_depth, inlier_frac).
    up = unit floor normal pointing toward the camera (optical frame);
    h_depth = camera height above that plane according to depth."""
    h, w = depth.shape
    vs, us = np.mgrid[int(h * row_from):h:step, 0:w:step]
    z = depth[vs, us]
    ok = (z > 0.3) & (z < z_max)
    uv = np.stack([us[ok], vs[ok]], axis=1)
    if len(uv) < 200:
        raise SystemExit('too few valid depth points on the floor')
    P = rays(uv, K, D) * z[ok][:, None]
    rng = np.random.default_rng(seed)
    best, best_n = None, 0
    for _ in range(iters):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        d = -n @ a
        inl = np.abs(P @ n + d) < tol
        if inl.sum() > best_n:
            best, best_n = inl, inl.sum()
    Q = P[best]
    cen = Q.mean(axis=0)
    n = np.linalg.svd(Q - cen)[2][2]          # least-squares refine on inliers
    if n @ cen > 0:                            # camera at origin: make n point toward it
        n = -n
    return n, float(-n @ cen), best_n / len(P)


def floor_frame(up):
    """Forward and left unit vectors on the floor (optical frame)."""
    z = np.array([0.0, 0.0, 1.0])
    fwd = z - (z @ up) * up
    fwd /= np.linalg.norm(fwd)
    return fwd, np.cross(up, fwd)


def to_floor(uv, K, D, up, fwd, left, h):
    """Pixels -> (fwd, left) on the floor; NaN for rays at/above the horizon."""
    r = rays(uv, K, D)
    den = r @ up
    t = np.where(den < -1e-6, -h / np.where(den < -1e-6, den, -1.0), np.nan)
    p = r * t[:, None]
    return np.stack([p @ fwd, p @ left], axis=1)


def floor_gate(depth, K, D, up, fwd, left, h, max_range, tol=0.08):
    """Per-pixel bool: ray meets the floor within max_range AND measured depth
    agrees with that floor point (rejects legs, objects, reflections). Pixels
    with no depth pass on geometry alone."""
    H, W = depth.shape
    vv, uu = np.mgrid[0:H, 0:W]
    r = rays(np.stack([uu.ravel(), vv.ravel()], axis=1), K, D)
    den = r @ up
    z_floor = np.where(den < -1e-6, -h / np.where(den < -1e-6, den, -1.0), np.inf)
    zf = np.where(np.isfinite(z_floor), z_floor, 0.0)
    p = r * zf[:, None]
    rng = np.where(np.isfinite(z_floor), np.hypot(p @ fwd, p @ left), np.inf)
    z_floor, rng = z_floor.reshape(H, W), rng.reshape(H, W)
    z = depth
    agree = (z <= 0) | (np.abs(z - z_floor) < tol * z_floor + 0.03)
    return np.isfinite(z_floor) & (rng < max_range) & agree


def find_marks(rgb, depth, K, D, up, fwd, left, h, colour, max_range, min_area,
               min_len=0.25, max_wid=0.35, min_aspect=2.0):
    """Mask of candidate marks + list of stripe-shaped marks on the floor."""
    H, W = rgb.shape[:2]
    if colour == 'white':
        g = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY)
        hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
        tophat = cv2.morphologyEx(g, cv2.MORPH_TOPHAT,
                                  cv2.getStructuringElement(cv2.MORPH_RECT, (61, 61)))
        mask = ((tophat > 25) & (hsv[..., 1] < 60) & (g > 150)).astype(np.uint8)
    else:  # red tape
        hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
        mask = (cv2.inRange(hsv, (0, 90, 60), (10, 255, 255)) |
                cv2.inRange(hsv, (170, 90, 60), (180, 255, 255))) // 255
    mask &= floor_gate(depth, K, D, up, fwd, left, h, max_range).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    marks = []
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] < min_area:
            continue
        ys, xs = np.nonzero(lab == i)
        pts = to_floor(np.stack([xs, ys], axis=1), K, D, up, fwd, left, h)
        pts = pts[np.isfinite(pts).all(axis=1)]
        if len(pts) < 20:
            continue
        c = pts.mean(axis=0)
        ev, evec = np.linalg.eigh(np.cov((pts - c).T))
        ax = evec[:, 1]                                   # long axis
        proj_l = (pts - c) @ ax
        proj_w = (pts - c) @ evec[:, 0]
        length = float(np.percentile(proj_l, 98) - np.percentile(proj_l, 2))
        width = float(np.percentile(proj_w, 98) - np.percentile(proj_w, 2))
        if length < min_len or width > max_wid or length < min_aspect * width:
            continue
        near_i = np.argmin(pts[:, 0])
        marks.append(dict(
            bbox=stats[i, :4], label=lab == i,
            near_fwd=float(pts[near_i, 0]), near_left=float(pts[near_i, 1]),
            far_fwd=float(pts[:, 0].max()),
            cen_fwd=float(c[0]), cen_left=float(c[1]),
            length=length, width=width,
            angle=float(math.degrees(math.atan2(ax[1], ax[0]))) % 180.0))
    marks.sort(key=lambda m: m['near_fwd'])
    return mask, marks


def birdseye(rgb, K, D, up, fwd, left, h, fwd_max=6.0, half_w=3.0, ppm=100):
    """Top-down view: camera foot at bottom centre, forward up the image."""
    Hb, Wb = int(fwd_max * ppm), int(2 * half_w * ppm)
    yy, xx = np.mgrid[0:Hb, 0:Wb].astype(np.float64)
    f_m = (Hb - yy) / ppm
    l_m = (Wb / 2 - xx) / ppm
    P = (f_m[..., None] * fwd + l_m[..., None] * left - h * up).reshape(-1, 3)
    img, _ = cv2.projectPoints(P, np.zeros(3), np.zeros(3), K, D)
    img = img.reshape(Hb, Wb, 2).astype(np.float32)
    out = cv2.remap(rgb, img[..., 0], img[..., 1], cv2.INTER_LINEAR,
                    borderMode=cv2.BORDER_CONSTANT, borderValue=(40, 40, 40))
    for m in range(1, int(fwd_max) + 1):                  # 1 m grid
        y = Hb - m * ppm
        cv2.line(out, (0, y), (Wb, y), (0, 255, 255), 1)
        cv2.putText(out, f'{m} m', (5, y - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    for m in range(-int(half_w), int(half_w) + 1):
        x = int(Wb / 2 - m * ppm)
        cv2.line(out, (x, 0), (x, Hb), (0, 255, 255) if m else (0, 0, 255), 1)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--height', type=float, default=0.540, help='lens height above floor, m (measured)')
    ap.add_argument('--colour', choices=['white', 'red'], default='white')
    ap.add_argument('--max-range', type=float, default=6.0, help='ignore marks beyond this, m')
    ap.add_argument('--min-area', type=int, default=150, help='min mark size, px')
    ap.add_argument('--out', default=os.path.expanduser('~/aegis_agv/cam_floor_out'))
    a = ap.parse_args()

    rgb, depth, K, D = grab()
    up, h_depth, frac = fit_floor(depth, K, D)
    fwd, left = floor_frame(up)
    pitch = math.degrees(math.asin(-up[2]))               # + = looking down
    roll = math.degrees(math.asin(up[0]))                 # + = right side low
    print(f'floor plane: pitch {pitch:+.2f} deg (down)  roll {roll:+.2f} deg  '
          f'inliers {frac*100:.0f}%')
    print(f'height: measured {a.height:.3f} m  depth says {h_depth:.3f} m  '
          f'(depth scale {h_depth / a.height:.3f})')
    blind = a.height / math.tan(math.radians(pitch) + math.atan((rgb.shape[0] - K[1, 2]) / K[1, 1]))
    print(f'nearest visible floor (image bottom centre): {blind:.2f} m ahead of the lens foot')

    mask, marks = find_marks(rgb, depth, K, D, up, fwd, left, a.height, a.colour, a.max_range, a.min_area)
    print(f'\n{len(marks)} {a.colour} marks (floor distances from the point under the lens):')
    print(' id  near_fwd  near_left  far_fwd   cen_fwd  cen_left  length  width  angle')
    ann = rgb.copy()
    for i, m in enumerate(marks, 1):
        print(f'{i:3d}  {m["near_fwd"]:7.2f}  {m["near_left"]:+8.2f}  {m["far_fwd"]:7.2f}  '
              f'{m["cen_fwd"]:7.2f}  {m["cen_left"]:+8.2f}  {m["length"]:6.2f}  {m["width"]:5.2f}  '
              f'{m["angle"]:5.0f}')
        ann[m['label']] = (0.5 * ann[m['label']] + (0, 0, 127)).astype(np.uint8)
        x, y, w, hh = m['bbox']
        cv2.rectangle(ann, (x, y), (x + w, y + hh), (0, 0, 255), 2)
        cv2.putText(ann, f'{i}: {m["near_fwd"]:.2f}m', (x, max(15, y - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    os.makedirs(a.out, exist_ok=True)
    bev = birdseye(rgb, K, D, up, fwd, left, a.height)
    for i, m in enumerate(marks, 1):
        Hb, Wb = bev.shape[:2]
        p = (int(Wb / 2 - m['cen_left'] * 100), int(Hb - m['cen_fwd'] * 100))
        cv2.putText(bev, str(i), p, cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.imwrite(os.path.join(a.out, 'annotated.jpg'), ann)
    cv2.imwrite(os.path.join(a.out, 'birdseye.jpg'), bev)
    cv2.imwrite(os.path.join(a.out, 'rgb.jpg'), rgb)
    print(f'\nwrote {a.out}/annotated.jpg, birdseye.jpg, rgb.jpg')


if __name__ == '__main__':
    main()
