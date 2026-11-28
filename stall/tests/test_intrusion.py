import math
import time

import numpy as np

from stall import intrusion as I


def pts(points):
    """points: list of (x, y) in the AGV frame -> (angles_deg, ranges)."""
    a = np.array([math.degrees(math.atan2(y, x)) for x, y in points])
    r = np.array([math.hypot(x, y) for x, y in points])
    return a, r


def flat_mask(v=0.45):
    return [v] * 360


def test_record_mask_min_minus_margin():
    s1 = (np.array([0.0, 10.0]), np.array([0.50, 0.40]))
    s2 = (np.array([0.0, 10.0]), np.array([0.45, 0.60]))
    m = I.record_mask([s1, s2])
    assert len(m) == 360
    assert abs(m[0] - 0.50) < 1e-9
    assert abs(m[10] - 0.45) < 1e-9
    assert m[100] == float("inf")


def test_own_structure_ignored():
    mask = flat_mask(0.45)
    a = np.arange(-30, 31, dtype=float)
    r = np.full(a.shape, 0.45)
    assert I.front_intrusion(a, r, mask, None, False) == 0


def test_person_0_4m_ahead_counts():
    mask = [0.30] * 360  # own structure recorded nearer than the person
    a, r = pts([(0.4, y) for y in (-0.1, -0.05, 0.0, 0.05, 0.1, 0.12)])
    assert I.front_intrusion(a, r, mask, None, False) >= 5


def test_furniture_beyond_end_tape_ignored():
    mask = flat_mask(0.3)
    a, r = pts([(0.9, y) for y in (-0.1, -0.05, 0.0, 0.05, 0.1, 0.12)])
    assert I.front_intrusion(a, r, mask, 0.6, False) == 0
    assert I.front_intrusion(a, r, mask, None, False) >= 5


def test_lane_width_and_behind():
    mask = flat_mask(0.3)
    a, r = pts([(0.7, 0.8)] * 6 + [(-0.7, 0.0)] * 6)
    assert I.front_intrusion(a, r, mask, None, False) == 0


def test_arc_mode():
    mask = flat_mask(0.3)
    a, r = pts([(0.5, 0.4)] * 6)  # 38.7 deg, r 0.64
    assert I.front_intrusion(a, r, mask, None, True) == 6
    a, r = pts([(0.9, 0.0)] * 6)
    assert I.front_intrusion(a, r, mask, None, True) == 0
    a, r = pts([(0.3, 0.6)] * 6)  # 63 deg
    assert I.front_intrusion(a, r, mask, None, True) == 0


def test_nonfinite_ignored():
    mask = flat_mask(0.3)
    a = np.zeros(6)
    r = np.array([np.inf, np.nan, 0.0, 0.5, 0.5, 0.5])
    assert I.front_intrusion(a, r, mask, None, False) == 3


def test_rear_zone_and_cone():
    xs = np.array([0.6] * 6)
    ys = np.array([0.0] * 6)
    assert I.rear_intrusion(xs, ys, False) == 6
    assert I.rear_intrusion(xs, ys, True) == 0  # inside the +-44 deg cone
    xs = np.array([0.3] * 6 + [0.9] * 3)
    ys = np.array([0.0] * 6 + [0.5] * 3)  # 0.3 excluded (not > 0.3); 29 deg
    assert I.rear_intrusion(xs, ys, False) == 3
    xs = np.array([0.3, 0.6])
    ys = np.array([0.6, 0.6])  # |y| > 0.55
    assert I.rear_intrusion(xs, ys, False) == 0


def test_rear_cone_excluded_when_gripped():
    xs = np.array([0.4] * 6)
    ys = np.array([0.5] * 6)  # 51 deg: outside cone, in zone
    assert I.rear_intrusion(xs, ys, True) == 6
    xs = np.array([0.7] * 6)
    ys = np.array([0.5] * 6)  # 35.5 deg: inside cone
    assert I.rear_intrusion(xs, ys, True) == 0
    assert I.rear_intrusion(xs, ys, False) == 6


def test_scan_to_agv_front_and_rear():
    inc = math.radians(1.0)
    n = 360
    ranges = np.arange(n, dtype=float)
    ang, r = I.scan_to_agv(ranges, 0.0, inc, -180.0)
    # raw 180 deg is straight ahead
    i = list(r).index(180.0)
    assert abs(ang[i]) < 1e-6
    # raw 190 deg is 10 deg left of forward? (matches scan_xy: y = r sin(raw+180))
    j = list(r).index(190.0)
    assert abs(ang[j] - 10.0) < 1e-6
    ang, r = I.scan_to_agv(ranges, 0.0, inc, 180.0)
    k = list(r).index(180.0)
    assert abs(ang[k]) < 1e-6
    assert ang.min() > -180.0 - 1e-9 and ang.max() <= 180.0 + 1e-9


def test_person_in_path_filter():
    h, w = 1280, 720
    assert I.PersonDetector.person_in_path([(300, 100, 100, 0.3 * h - 100)], h, w) is False
    assert I.PersonDetector.person_in_path([(310, 300, 100, 0.8 * h - 300)], h, w) is True
    # bottom low but off to the side
    assert I.PersonDetector.person_in_path([(0, 500, 100, 600)], h, w) is False
    assert I.PersonDetector.person_in_path([], h, w) is False


def test_oak_stale_blocks():
    assert I.OAK_STALE_BLOCKS is True


def test_detect_timing_blank():
    import cv2  # noqa: F401
    det = I.PersonDetector()
    img = np.zeros((1280, 720, 3), np.uint8)
    det.detect(img)  # warm-up
    t = time.time()
    boxes = det.detect(img)
    dt = time.time() - t
    print("detect time %.3f s" % dt)
    assert boxes == []
    assert dt < 1.0


def test_inf_mask_means_everything_foreign():
    a, r = pts([(0.4, y) for y in (-0.1, -0.05, 0.0, 0.05, 0.1, 0.12)])
    assert I.front_intrusion(a, r, [float("inf")] * 360, None, False) >= 5


def test_structure_jitter_across_bin_edges_ignored():
    mask = I.record_mask([(np.array([10.0]), np.array([0.45]))])
    a = np.array([9.0, 10.0, 11.0] * 3)
    r = np.full(a.shape, 0.45)
    assert I.front_intrusion(a, r, mask, None, False) == 0
    # a real person nearby but farther is still seen
    assert I.front_intrusion(a, r + 0.3, mask, None, False) == 9


def test_end_tape_zero_is_not_none():
    mask = flat_mask(0.3)
    a, r = pts([(0.5, y) for y in (-0.1, -0.05, 0.0, 0.05, 0.1, 0.12)])
    assert I.front_intrusion(a, r, mask, 0.0, False) == 0
    assert I.front_intrusion(a, r, mask, None, False) >= 5


def test_mask_length_validated():
    import pytest
    with pytest.raises(ValueError):
        I.front_intrusion(np.zeros(6), np.full(6, 0.5), [0.3] * 359, None, False)


def test_record_mask_only_near_returns_are_structure():
    scan = (np.array([0.0, 40.0]), np.array([3.0, 0.45]))
    m = I.record_mask([scan])
    assert m[0] == float("inf")
    assert abs(m[40] - 0.50) < 1e-9
    a = np.zeros(6)
    r = np.full(6, 0.8)
    assert I.front_intrusion(a, r, m, None, False) == 6
