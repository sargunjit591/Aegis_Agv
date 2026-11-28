import numpy as np
from stall.health import Health, drum_points, drum_consistent, drum_check_problem, preflight
from stall.state import StallState

GOOD_SNAP = {k: True for k in ('status', 'imu', 'scan', 'scan_rear', 'oak')}
STATUS = {"estopped": False, "steer_fault": None, "steer_angle_deg": 4.9, "drive_v_reverse": 1.28,
          "drive_v_forward": 1.6}
IMU = {"ok": True, "yaw_deg": 6.0, "yaw_rate_dps": 0.0}


class Clk:
    t = 100.0

    def __call__(self):
        return self.t


def test_fresh_all_ok():
    c = Clk()
    h = Health(clock=c)
    assert not any(h.snapshot().values())  # nothing noted yet
    for s in ('status', 'imu', 'scan', 'scan_rear', 'oak'):
        h.note(s)
    c.t += 0.4
    assert all(h.snapshot().values())
    assert preflight('carry', h.snapshot(), STATUS, IMU, StallState()) == []


def test_oak_stale_after_1_6s():
    c = Clk()
    h = Health(clock=c)
    for s in ('status', 'imu', 'scan', 'scan_rear', 'oak'):
        h.note(s)
    c.t += 1.6
    snap = h.snapshot()
    assert snap['oak'] is False and snap['status'] is False
    c2 = Clk()
    h2 = Health(clock=c2)
    h2.note('oak')
    c2.t += 1.4
    assert h2.snapshot()['oak'] is True
    assert h2.stale('oak', 1.5) is False


def test_preflight_estopped_blocks():
    p = preflight('carry', GOOD_SNAP, dict(STATUS, estopped=True), IMU, StallState())
    assert any('emergency stop' in x for x in p)


def test_preflight_wheel_60_blocks():
    p = preflight('carry', GOOD_SNAP, dict(STATUS, steer_angle_deg=-60), IMU, StallState())
    assert p and any('wheel' in x.lower() for x in p)


def test_drum_points_window():
    xs = np.array([0.05, 0.08, 0.2, 0.25, 0.3, 0.2, 0.2])
    ys = np.array([0.0, 0.0, 0.1, -0.4, 0.0, 0.6, -0.5])
    assert drum_points(xs, ys) == 3


def test_gripped_needs_100():
    assert not drum_consistent('GRIPPED', 99)
    assert drum_consistent('GRIPPED', 100)
    assert drum_consistent('AT_PICKUP', 40)
    assert not drum_consistent('IN_LANE', 41)
    assert drum_consistent('IN_LANE', 160, last_grip_cmd='open')
    assert drum_consistent('UNKNOWN', 5)


def test_reverse_volts_and_stale_and_faults():
    p = preflight('grab', GOOD_SNAP, dict(STATUS, drive_v_reverse=1.5), IMU, StallState())
    assert any(x.startswith('reverse volts') for x in p)
    assert preflight('carry', GOOD_SNAP, dict(STATUS, drive_v_reverse=1.5), IMU, StallState()) == []
    snap = dict(GOOD_SNAP, scan_rear=False)
    assert any('rear lidar' in x for x in preflight('carry', snap, STATUS, IMU, StallState()))
    assert preflight('carry', GOOD_SNAP, dict(STATUS, steer_fault='x'), IMU, StallState())
    assert preflight('carry', GOOD_SNAP, STATUS, dict(IMU, ok=False), StallState())
    assert preflight('carry', GOOD_SNAP, STATUS, dict(IMU, yaw_rate_dps=3.0), StallState())
    assert preflight('carry', GOOD_SNAP, STATUS, dict(IMU, yaw_rate_dps=-2.0), StallState()) == []


def test_drum_check_in_preflight():
    st = StallState(drum='GRIPPED')
    assert drum_check_problem(st, 5)
    assert drum_check_problem(st, 150) is None
    assert any('drum' in x.lower() for x in preflight('carry', GOOD_SNAP, STATUS, IMU, st, drum_n=5))
    assert preflight('carry', GOOD_SNAP, STATUS, IMU, st, drum_n=150) == []
    assert preflight('carry', GOOD_SNAP, STATUS, IMU, st) == []
    st2 = StallState(drum='AT_PICKUP')
    assert drum_check_problem(st2, 150)  # grab needs not gripped, lidar says gripped
    assert preflight('grab', GOOD_SNAP, STATUS, IMU, st2, drum_n=10) == []
    assert preflight('grab', GOOD_SNAP, STATUS, IMU, StallState(drum='GRIPPED'), drum_n=150)


def test_step_snapshot_allows_1p5s():
    from stall.health import STEP_MAX_AGE
    assert all(v == 1.5 for v in STEP_MAX_AGE.values())
    c = Clk()
    h = Health(clock=c)
    for s in ('status', 'imu', 'scan', 'scan_rear', 'oak'):
        h.note(s)
    c.t += 1.0
    assert h.snapshot()['status'] is False          # preflight: 0.5 s
    assert all(h.snapshot(STEP_MAX_AGE).values())   # in a step: 1.5 s
    c.t += 0.6
    assert not any(h.snapshot(STEP_MAX_AGE).values())


def test_preflight_forward_volts():
    st = dict(STATUS, drive_v_forward=1.5)
    p = preflight('carry', GOOD_SNAP, st, IMU, StallState())
    assert len(p) == 1 and p[0].startswith('forward volts')
    assert preflight('carry', GOOD_SNAP, dict(STATUS, drive_v_forward=1.604), IMU, StallState()) == []
    assert preflight('grab', GOOD_SNAP, st, IMU, StallState()) == []


def test_preflight_rear_clear():
    p = preflight('backup', GOOD_SNAP, STATUS, IMU, StallState(), rear_n=7)
    assert p == ['Something is behind the AGV.']
    assert preflight('backup', GOOD_SNAP, STATUS, IMU, StallState(), rear_n=0) == []
    assert preflight('carry', GOOD_SNAP, STATUS, IMU, StallState(), rear_n=7) == []
