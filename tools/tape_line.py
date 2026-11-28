#!/usr/bin/env python3
"""Blue tape lines on the floor seen by the rpicam (mount: ubuntu_ros2/cam_mount_2026-11-28.json).
Library + CLI.  CLI: tape_line.py [--save PNG]  -> prints the floor line(s) in AGV coords
(rear-axle-free: x forward from the LENS, y left).  Written 2026-11-20 for the stall demo."""
import sys, json, math, time, argparse, os
import numpy as np, cv2
sys.path.insert(0, '/home/sargunjit/aegis_agv/ubuntu_ros2')
MOUNT = json.load(open('/home/sargunjit/aegis_agv/ubuntu_ros2/cam_mount_2026-11-28.json'))
R = np.array(MOUNT['R_agv_from_cam']); H = MOUNT['height_m']; F = MOUNT['f_px']; CX, CY = MOUNT['cx'], MOUNT['cy']
HUE, SAT_MIN, V_MIN = (15, 40), 70, 70     # yellow of the yellow/black tape (2026-11-28; blue backup: tape_line.py.bak-blue-20261128)

def rgb_from_raw(buf, cam, black=16):
    h, w = cam.h, cam.w
    raw = np.frombuffer(buf, np.uint8, cam.bpl * h).reshape(h, cam.bpl)[:, :w * 5 // 4]
    px = raw.reshape(h, -1, 5)[:, :, :4].reshape(h, w).astype(np.float32)
    rgb = np.dstack([px[0::2, 0::2], (px[0::2, 1::2] + px[1::2, 0::2]) / 2, px[1::2, 1::2]]) - black
    return np.clip(rgb, 0, None)

def to_bgr8(rgb):
    rgb = rgb * (rgb[..., 1].mean() / np.maximum(rgb.reshape(-1, 3).mean(0), 1e-3))
    return (255 * np.clip(rgb / max(np.percentile(rgb[::8, ::8], 99.5), 1), 0, 1) ** (1 / 2.2)).astype(np.uint8)[..., ::-1].copy()

def ground(u, v):
    """raw pixel(s) -> floor point(s) (x fwd of lens, y left), NaN above horizon"""
    u, v = np.asarray(u, float), np.asarray(v, float)
    r = R @ np.vstack([(u - CX) / F, (v - CY) / F, np.ones_like(u)])
    t = np.where(r[2] < -1e-3, H / -np.where(r[2] < -1e-3, r[2], -1), np.nan)
    return t * r[0], t * r[1]

def blue_mask(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    return (h >= HUE[0]) & (h <= HUE[1]) & (s > SAT_MIN) & (v > V_MIN)

def floor_lines(bgr, max_range=4.0):
    """Fit straight tape lines on the floor (RAW frame). Returns list of dicts with floor-line
    params: points (x,y) inliers, angle (deg, direction of line vs AGV x axis), dist (m, perpendicular from lens)."""
    m = blue_mask(bgr)
    vs, us = np.nonzero(m)
    if us.size < 30: return []
    x, y = ground(us, vs)
    ok = np.isfinite(x) & (x > 0.3) & (x < max_range) & (np.abs(y) < 3)
    pts = np.c_[x[ok], y[ok]]
    if len(pts) > 1500: pts = pts[np.random.default_rng(1).choice(len(pts), 1500, replace=False)]
    out = []
    rng = np.random.default_rng(0)
    for _ in range(3):                       # sequential RANSAC
        if len(pts) < 40: break
        best = None
        for _ in range(120):
            a, b = pts[rng.choice(len(pts), 2, replace=False)]
            d = b - a; nrm = np.hypot(*d)
            if nrm < 0.2: continue
            nvec = np.array([-d[1], d[0]]) / nrm
            inl = np.abs((pts - a) @ nvec) < 0.03
            if best is None or inl.sum() > best[0].sum(): best = (inl, a, nvec)
        inl = best[0]
        if inl.sum() < 25: break
        P = pts[inl]; c = P.mean(0); _, _, vt = np.linalg.svd(P - c); dvec = vt[0]
        span = (P - c) @ dvec
        if span.max() - span.min() < 0.3: pts = pts[~inl]; continue
        nvec = np.array([-dvec[1], dvec[0]])
        dist = float(c @ nvec); 
        if dist < 0: nvec, dist = -nvec, -dist
        ang = math.degrees(math.atan2(dvec[1], dvec[0]))
        ang = (ang + 90) % 180 - 90                      # direction, folded to (-90, 90]
        out.append(dict(n=int(inl.sum()), angle=ang, dist=dist, normal=nvec.tolist(),
                        x_range=(float(P[:, 0].min()), float(P[:, 0].max())), y_range=(float(P[:, 1].min()), float(P[:, 1].max())), centre=c.tolist()))
        pts = pts[~inl]
    return out

class ColourCam:
    """PiCam that also keeps the latest RGB frame."""
    def __init__(self):
        from pi_cam import PiCam
        outer = self
        class C(PiCam):
            def _convert(self, buf):
                outer.rgb = rgb_from_raw(buf, self); outer.t = time.monotonic()
                return super()._convert(buf)
        self.rgb, self.t, self.cam = None, None, C()
    def start(self): self.cam.start()
    def stop(self): self.cam.stop()
    def frame(self):
        return self.t, (to_bgr8(self.rgb) if self.rgb is not None else None)

if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--save'); ap.add_argument('--settle', type=float, default=3.0)
    a = ap.parse_args()
    cc = ColourCam(); cc.start(); time.sleep(a.settle); t, bgr = cc.frame(); cc.stop()
    for L in floor_lines(bgr):
        print(f"line: {L['n']} px, dir {L['angle']:+.1f} deg vs forward, perp dist {L['dist']:.3f} m, "
              f"x {L['x_range'][0]:.2f}..{L['x_range'][1]:.2f}, y {L['y_range'][0]:+.2f}..{L['y_range'][1]:+.2f}")
    if a.save: cv2.imwrite(a.save, cv2.rotate(bgr, cv2.ROTATE_180))
