"""Visitor / intrusion detection for the stall mission supervisor.

Pure numpy + OpenCV. Angles are in the AGV frame, degrees, 0 = straight
ahead (straight behind for the rear lidar), + = left.
"""
import math

import numpy as np

OAK_STALE_BLOCKS = True  # stale OAK while reversing with the drum = blocked
MASK_MARGIN_M = 0.05  # tolerance ADDED to the recorded minimum (see record_mask)
INTRUSION_MIN_POINTS = 5


def scan_to_agv(ranges, angle_min, angle_increment, forward_bearing_deg):
    """Raw LaserScan -> (angles_deg in (-180, 180], ranges).
    Same convention as agv_roam.scan_xy: raw angle minus forward bearing.
    Front lidar: forward_bearing -180. Rear lidar: 180 (0 = straight back)."""
    r = np.asarray(ranges, dtype=np.float64)
    ang = angle_min + np.arange(r.size) * angle_increment - math.radians(forward_bearing_deg)
    deg = np.degrees(ang)
    deg = 180.0 - np.mod(180.0 - deg, 360.0)  # wrap to (-180, 180]
    return deg, r


def _bins(angles_deg):
    return np.mod(np.rint(np.asarray(angles_deg, dtype=np.float64)).astype(int), 360)


def record_mask(scans, max_structure_m=0.70):
    """Per-1-degree-bin minimum range over the scans, plus a 0.05 m tolerance
    (a point at or nearer than the mask is own structure, so the margin must be
    added or the structure itself would count as foreign). 360 entries, inf
    where no return <= max_structure_m (only near returns are own
    structure; far walls must not mask visitors; inf = no structure there)."""
    m = np.full(360, np.inf)
    for angles, ranges in scans:
        a = np.asarray(angles, dtype=np.float64)
        r = np.asarray(ranges, dtype=np.float64)
        ok = np.isfinite(r) & (r > 0.0) & (r <= max_structure_m)
        np.minimum.at(m, _bins(a[ok]), r[ok])
    m = m + MASK_MARGIN_M  # inf stays inf
    return [float(v) for v in m]


def _threshold(mask, bins):
    """Per point: largest finite mask value among bins-1, bins, bins+1
    (so structure jittering over a 1 deg edge does not leak); 0 if none is
    finite (inf = no structure recorded)."""
    m = np.asarray(mask, dtype=np.float64)
    if m.shape != (360,):
        raise ValueError("mask must have 360 entries, got %s" % (m.shape,))
    f = np.where(np.isfinite(m), m, 0.0)
    return np.maximum(np.maximum(f[(bins - 1) % 360], f[bins]), f[(bins + 1) % 360])


def front_intrusion(angles_deg, ranges, mask, end_tape, arc):
    """Count of foreign points in the front zone (>= 5 means intrusion)."""
    a = np.asarray(angles_deg, dtype=np.float64)
    r = np.asarray(ranges, dtype=np.float64)
    ok = np.isfinite(r) & (r > 0.0) & np.isfinite(a)
    a, r = a[ok], r[ok]
    if r.size == 0:
        return 0
    foreign = r > _threshold(mask, _bins(a))
    a, r = a[foreign], r[foreign]
    if arc:
        wrapped = 180.0 - np.mod(180.0 - a, 360.0)
        inside = (r <= 0.8) & (np.abs(wrapped) <= 45.0)
    else:
        x_max = min(1.0, end_tape + 0.1) if end_tape is not None else 1.0
        rad = np.radians(a)
        x, y = r * np.cos(rad), r * np.sin(rad)
        inside = (np.abs(y) <= 0.55) & (x > 0.0) & (x <= x_max)
    return int(np.count_nonzero(inside))


def rear_intrusion(xs, ys, drum_gripped):
    """Count of points in the rear corridor (x = metres behind, y lateral).
    With the drum gripped its +-44 deg cone behind the lidar is excluded."""
    x = np.asarray(xs, dtype=np.float64)
    y = np.asarray(ys, dtype=np.float64)
    inside = np.isfinite(x) & np.isfinite(y) & (np.abs(y) <= 0.55) & (x > 0.3) & (x <= 1.0)
    if drum_gripped:
        with np.errstate(invalid="ignore"):
            ang = np.abs(np.degrees(np.arctan2(y, x)))
        inside &= ang > 44.0
    return int(np.count_nonzero(inside))


class PersonDetector:
    """HOG + default people SVM on an upright frame (720 wide x 1280 tall)."""

    SCALE_W, SCALE_H = 360, 640

    def __init__(self):
        import cv2
        self._cv2 = cv2
        self._hog = cv2.HOGDescriptor()
        self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())

    def detect(self, bgr_upright):
        """Boxes (x, y, w, h) in full-frame pixel coordinates."""
        cv2 = self._cv2
        h, w = bgr_upright.shape[:2]
        small = cv2.resize(bgr_upright, (self.SCALE_W, self.SCALE_H),
                           interpolation=cv2.INTER_AREA)
        rects, _ = self._hog.detectMultiScale(small, winStride=(8, 8),
                                              padding=(8, 8), scale=1.05)
        sx, sy = w / float(self.SCALE_W), h / float(self.SCALE_H)
        return [(int(x * sx), int(y * sy), int(bw * sx), int(bh * sy))
                for (x, y, bw, bh) in rects]

    @staticmethod
    def person_in_path(boxes, h, w):
        """True if any box bottom is below mid-frame and its centre x is
        within the middle 70% of the width."""
        for (x, y, bw, bh) in boxes:
            if y + bh > 0.5 * h and 0.15 * w <= x + bw / 2.0 <= 0.85 * w:
                return True
        return False
