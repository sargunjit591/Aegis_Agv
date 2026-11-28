#!/usr/bin/env python3
"""
White floor strips (light planks / tape) from the Pi camera grey image.

A strip = two long straight edges (Canny + Hough) that are parallel on the
floor, 0.12-0.40 m apart, with brighter floor between them than outside.
Edges are projected to the floor with the camera height and pitch.

Frames:
  camera-level frame: F forward along the camera's optical axis (projected
      on the floor), L to the camera's left, metres, origin under the lens.
  AGV frame: X forward along the AGV, Y left, origin under the lens.
      camera yaw (deg, + = camera turned left) rotates one into the other.

Geometry measured 2026-10-31: lens 0.36 m up, on the AGV's left edge,
pitch 11.8 deg down (vanishing point of the strip edges); yaw is calibrated
at the start of a run from a strip the operator says is parallel.
"""

import math

import cv2
import numpy as np

CAM_H = 0.36
CAM_PITCH_DEG = 11.8
F_PX, CX, CY = 846.5, 576.0, 324.0      # 1152 x 648 grey from pi_cam
FLOOR_TOP_FRAC = 0.42                    # ignore image rows above this (walls)
MIN_W, MAX_W = 0.12, 0.40                # strip width on the floor, m
PAR_DEG = 10.0                           # edges parallel within this on the floor
MIN_CONTRAST = 10.0                      # strip interior brighter than outside by this


def ground(u, v, pitch_deg=CAM_PITCH_DEG, h=CAM_H):
    """Image pixel -> (F, L) on the floor, camera-level frame. None above horizon."""
    p = math.radians(pitch_deg)
    x, y = (u - CX) / F_PX, (v - CY) / F_PX
    fwd = math.cos(p) - y * math.sin(p)
    down = math.sin(p) + y * math.cos(p)
    if down <= 1e-3:
        return None
    t = h / down
    return fwd * t, -x * t


def to_agv(pt, yaw_deg):
    """Camera-level (F, L) -> AGV (X, Y); yaw = camera heading vs AGV, + = left."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    f, l = pt
    return f * c - l * s, f * s + l * c


def _segments(grey):
    h, w = grey.shape
    g = cv2.GaussianBlur(grey, (5, 5), 0)
    e = cv2.Canny(g, 20, 50)
    e[:int(h * FLOOR_TOP_FRAC)] = 0
    L = cv2.HoughLinesP(e, 1, np.pi / 180, 60, minLineLength=int(w * 0.10), maxLineGap=12)
    return [] if L is None else [tuple(int(v) for v in s) for s in L[:, 0]]


def _line_mean(grey, p, q, n=9):
    h, w = grey.shape
    vals = []
    for t in np.linspace(0.15, 0.85, n):
        x, y = int(p[0] + (q[0] - p[0]) * t), int(p[1] + (q[1] - p[1]) * t)
        if 0 <= x < w and 0 <= y < h:
            vals.append(float(grey[y, x]))
    return np.mean(vals) if vals else None


def _floor_seg(s):
    a, b = ground(s[0], s[1]), ground(s[2], s[3])
    if a is None or b is None:
        return None
    return a, b


def _dir_deg(a, b):
    """Floor direction of a segment, folded to (-90, 90], 0 = along F."""
    d = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    while d > 90:
        d -= 180
    while d <= -90:
        d += 180
    return d


def _dist_point_line(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(dx, dy)
    return abs(dx * (a[1] - p[1]) - dy * (a[0] - p[0])) / n


def detect_strips(grey):
    """List of strips, each a dict (camera-level frame):
       edges: two floor segments ((F,L),(F,L)); dir_deg: strip direction
       (+ = to the left of the optical axis); width m; contrast."""
    segs = []
    for s in _segments(grey):
        fs = _floor_seg(s)
        if fs is None:
            continue
        segs.append((s, fs, _dir_deg(*fs)))
    out = []
    used = set()
    for i in range(len(segs)):
        for j in range(i + 1, len(segs)):
            (si, fi, di), (sj, fj, dj) = segs[i], segs[j]
            dd = abs(di - dj)
            if min(dd, 180 - dd) > PAR_DEG:
                continue
            mid_j = ((fj[0][0] + fj[1][0]) / 2, (fj[0][1] + fj[1][1]) / 2)
            wdt = _dist_point_line(mid_j, *fi)
            if not MIN_W <= wdt <= MAX_W:
                continue
            # image midline between the two edges (endpoints paired by row order)
            pi = sorted([(si[0], si[1]), (si[2], si[3])], key=lambda p: p[1])
            pj = sorted([(sj[0], sj[1]), (sj[2], sj[3])], key=lambda p: p[1])
            m0 = ((pi[0][0] + pj[0][0]) / 2, (pi[0][1] + pj[0][1]) / 2)
            m1 = ((pi[1][0] + pj[1][0]) / 2, (pi[1][1] + pj[1][1]) / 2)
            inside = _line_mean(grey, m0, m1)
            outs = []
            for pp in (pi, pj):
                # step outward from the midline past this edge by 10 px
                ox = 1 if (pp[0][0] + pp[1][0]) / 2 > (m0[0] + m1[0]) / 2 else -1
                outs.append(_line_mean(grey, (pp[0][0] + 10 * ox, pp[0][1]),
                                       (pp[1][0] + 10 * ox, pp[1][1])))
            if inside is None or None in outs:
                continue
            c = inside - max(outs)
            if c < MIN_CONTRAST:
                continue
            if i in used or j in used:
                continue
            used.update((i, j))
            out.append({'edges': (fi, fj), 'dir_deg': (di + dj) / 2, 'width': wdt,
                        'contrast': c, 'img': (si, sj)})
    return out


def strip_agv(strip, yaw_deg):
    """A strip in the AGV frame: (direction deg vs AGV heading, + = left,
    Y of its right edge, Y of its left edge, nearest X, farthest X), each
    edge's lateral position taken at its own mid-point."""
    pts = [[to_agv(p, yaw_deg) for p in e] for e in strip['edges']]
    d = _dir_deg(*pts[0])
    ys = []
    for a, b in pts:
        ys.append((a[1] + b[1]) / 2)
    xs = [p[0] for e in pts for p in e]
    return d, min(ys), max(ys), min(xs), max(xs), pts


def draw(grey, strips):
    vis = cv2.cvtColor(grey, cv2.COLOR_GRAY2BGR)
    for s in strips:
        for x1, y1, x2, y2 in s['img']:
            cv2.line(vis, (x1, y1), (x2, y2), (0, 0, 255), 2)
    return vis


if __name__ == '__main__':
    import sys
    for path in sys.argv[1:]:
        img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if img.shape[1] != 1152:
            img = cv2.resize(img, (1152, 648), interpolation=cv2.INTER_AREA)
        st = detect_strips(img)
        print(path, len(st), 'strip(s)')
        for s in st:
            (a, b), (c, d) = s['edges']
            print(f'  dir {s["dir_deg"]:+.1f} deg  width {s["width"]:.2f} m  contrast '
                  f'{s["contrast"]:.0f} | edge1 ({a[0]:.2f},{a[1]:+.2f})-({b[0]:.2f},{b[1]:+.2f}) '
                  f'edge2 ({c[0]:.2f},{c[1]:+.2f})-({d[0]:.2f},{d[1]:+.2f})')
            for yaw in (-33.0,):
                dd, yr, yl, x0, x1, _ = strip_agv(s, yaw)
                print(f'  AGV frame (cam yaw {yaw:+.0f}): dir {dd:+.1f}, Y {yr:+.2f}..{yl:+.2f}, '
                      f'X {x0:.2f}..{x1:.2f}')
        cv2.imwrite(path.rsplit('.', 1)[0] + '_strips.jpg', draw(img, st))


# ================= image-space strips (no camera geometry needed) =================
IMG_FLOOR_TOP = 0.33            # rows above this fraction are walls / windows
IMG_MIN_SEP, IMG_MAX_SEP = 10, 160   # strip width in px (measured horizontally)
IMG_PAR_DEG = 8.0
IMG_MIN_CONTRAST = 8.0


def _xline(s):
    """Segment -> (a, b) with x = a*y + b; None if near horizontal."""
    x1, y1, x2, y2 = s
    if abs(y2 - y1) < 1e-6 or abs(math.degrees(math.atan2(y2 - y1, x2 - x1))) % 180 in range(0, 12):
        return None
    ang = abs(math.degrees(math.atan2(y2 - y1, x2 - x1))) % 180
    if ang < 12 or ang > 168:
        return None
    a = (x2 - x1) / (y2 - y1)
    return a, x1 - a * y1


def detect_strips_img(grey, canny=(15, 40), valid=None):
    """Strips as image lines. Each: dict(a, b) midline x = a*y + b, y0..y1 the
    rows it covers, width px, contrast, img (the two segments).
    valid: optional uint8 mask (0 = no image there, e.g. a warp's black border);
    edges outside it are dropped so the border is not taken for a strip."""
    h, w = grey.shape
    g = cv2.GaussianBlur(grey, (5, 5), 0)
    e = cv2.Canny(g, *canny)
    e[:int(h * IMG_FLOOR_TOP)] = 0
    if valid is not None:
        e[valid == 0] = 0
    L = cv2.HoughLinesP(e, 1, np.pi / 180, 60, minLineLength=int(w * 0.09), maxLineGap=15)
    segs = []
    for s in ([] if L is None else L[:, 0]):
        s = tuple(int(v) for v in s)
        xl = _xline(s)
        if xl is not None:
            segs.append((s, xl, math.degrees(math.atan(xl[0])), min(s[1], s[3]), max(s[1], s[3])))
    out, used = [], set()
    cand = []
    for i in range(len(segs)):
        for j in range(i + 1, len(segs)):
            si, (ai, bi), di, yi0, yi1 = segs[i]
            sj, (aj, bj), dj, yj0, yj1 = segs[j]
            if abs(di - dj) > IMG_PAR_DEG:
                continue
            y0, y1 = max(yi0, yj0), min(yi1, yj1)
            if y1 - y0 < 30:
                continue
            ym = (y0 + y1) / 2
            sep = abs((ai * ym + bi) - (aj * ym + bj))
            if not IMG_MIN_SEP <= sep <= IMG_MAX_SEP:
                continue
            am, bm = (ai + aj) / 2, (bi + bj) / 2
            ys = np.linspace(y0, y1, 9)
            inside, outl, outr = [], [], []
            xl_i, xl_j = ai * ym + bi, aj * ym + bj
            (al, bl), (ar, br) = ((ai, bi), (aj, bj)) if xl_i < xl_j else ((aj, bj), (ai, bi))
            for y in ys:
                yy = int(y)
                for arr, x in ((inside, am * y + bm), (outl, al * y + bl - 10), (outr, ar * y + br + 10)):
                    xx = int(x)
                    if 0 <= xx < w and 0 <= yy < h:
                        arr.append(float(grey[yy, xx]))
            if len(inside) < 5 or (not outl and not outr):
                continue
            outs = [np.mean(o) for o in (outl, outr) if len(o) >= 3]
            c = np.mean(inside) - max(outs)
            if c < IMG_MIN_CONTRAST:
                continue
            cand.append((c * (y1 - y0), i, j, dict(a=am, b=bm, y0=y0, y1=y1, width=sep,
                                                     contrast=c, img=(si, sj))))
    for _, i, j, d in sorted(cand, key=lambda t: -t[0]):
        if i in used or j in used:
            continue
        used.update((i, j))
        out.append(d)
    return out


def draw_img(grey, strips, rows=()):
    vis = cv2.cvtColor(grey, cv2.COLOR_GRAY2BGR)
    for s in strips:
        for x1, y1, x2, y2 in s['img']:
            cv2.line(vis, (x1, y1), (x2, y2), (0, 0, 255), 2)
        for y in rows:
            cv2.circle(vis, (int(s['a'] * y + s['b']), int(y)), 6, (0, 255, 0), 2)
    return vis
