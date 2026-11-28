"""Pure tests for the Manual-mode building blocks in stall/ros_io.py (no rclpy)."""
import pytest

from stall import ros_io as R


class Clk:
    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t


def test_deadman_stops_without_heartbeat():
    c = Clk()
    d = R.Deadman(0.5, c)
    d.beat((0.5, 0.0))
    c.t = 0.3
    assert d.current() == (0.5, 0.0)
    c.t = 0.6
    assert d.current() == (0.0, 0.0)
    assert R.Deadman(0.5, c).current() == (0.0, 0.0)   # never beaten


def test_seek_clamps_45():
    s = R.SteerSeek(clock=Clk())
    assert s.target(90) == 45.0
    assert s.target(-70) == -45.0
    assert s.target(10) == 10.0


def test_seek_drives_toward_target_then_done():
    s = R.SteerSeek(clock=Clk())
    s.target(20)
    assert s.tick({'steer_angle_deg': 0.0, 'steer_rate_dps': 0.0}) == 1.0
    assert s.tick({'steer_angle_deg': 20.0, 'steer_rate_dps': 0.0}) == 0.0
    assert s.tick({'steer_angle_deg': 20.0}) is None       # finished
    s.target(-20)
    assert s.tick({'steer_angle_deg': 0.0, 'steer_rate_dps': 0.0}) == -1.0
    s.cancel()
    assert s.tick({'steer_angle_deg': 0.0}) is None


def test_seek_aborts_past_55_and_times_out():
    c = Clk()
    s = R.SteerSeek(clock=c)
    s.target(10)
    assert s.tick({'steer_angle_deg': 56.0}) == 0.0 and not s.active
    s.target(10)
    c.t = 13.0
    assert s.tick({'steer_angle_deg': 0.0}) == 0.0 and not s.active


def test_timed_grip_caps_15s():
    c = Clk()
    t = R.TimedAction(c)
    assert t.start('gripper', 'close', 60) == 15.0
    c.t = 14.9
    assert t.tick() is None
    c.t = 15.1
    assert t.tick() == ('gripper', 'close')
    assert t.tick() is None and not t.active
    assert t.start('steer', 'left', 10) == 4.0


def test_speed_pct_to_volts():
    assert R.speed_to_volts(0) == pytest.approx(1.50)
    assert R.speed_to_volts(100) == pytest.approx(2.20)
    assert R.speed_to_volts(50) == pytest.approx(1.85)


def test_manual_cmd_validation_rejects_unknown():
    ok, msg, _ = R.validate_manual({'cmd': 'fly'})
    assert not ok and msg.endswith('.')
    for bad in ({}, {'cmd': 'speed', 'pct': 101}, {'cmd': 'speed', 'pct': 'x'},
                {'cmd': 'volts', 'v': 0.5}, {'cmd': 'volts', 'v': 2.5},
                {'cmd': 'drive', 'dir': 'up', 'hold': True},
                {'cmd': 'steer_zero'}, {'cmd': 'steer_zero', 'confirm': 'yes'},
                {'cmd': 'grip_timed', 'dir': 'open', 'secs': 0},
                {'cmd': 'steer_goto', 'deg': float('nan')}, {'cmd': 'brake', 'mode': 'x'},
                'not a dict', None):
        assert R.validate_manual(bad)[0] is False, bad
    assert R.validate_manual({'cmd': 'steer_zero', 'confirm': True})[0]
    assert R.validate_manual({'cmd': 'drive', 'dir': 'fwd', 'hold': True})[0]
    assert R.validate_manual({'cmd': 'brake', 'mode': 'apply'})[0]


class StubIO(R.RosIO):
    """RosIO with the publish hooks recorded instead of sent."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.sent = []

    def _pub_twist(self, lin, ang):
        self.sent.append(('twist', lin, ang))

    def _pub_str(self, topic, s):
        self.sent.append((topic, s))

    def _pub_bool(self, topic, b):
        self.sent.append((topic, b))

    def _pub_f32(self, topic, v):
        self.sent.append((topic, v))


def test_manual_gating_and_drive():
    c = Clk()
    io = StubIO(clock=c)
    ok, msg = io.manual({'cmd': 'drive', 'dir': 'fwd', 'hold': True})
    assert not ok and 'Manual' in msg
    io.set_manual(True)
    assert io.manual({'cmd': 'drive', 'dir': 'rev', 'hold': True})[0]
    io.sent.clear()
    io._tick()
    assert io.sent == [('twist', -0.5, 0.0)]
    c.t = 1.0
    io.sent.clear()
    io._tick()
    assert io.sent == [('twist', 0.0, 0.0)]       # deadman expired
    io.set_manual(False)
    io.sent.clear()
    io._tick()
    assert io.sent == []                           # nothing while inactive


def test_set_manual_false_sends_zero_and_cancels():
    io = StubIO(clock=Clk())
    io.set_manual(True)
    io.manual({'cmd': 'steer_goto', 'deg': 20})
    io.sent.clear()
    io.set_manual(False)
    assert io.sent == [('twist', 0.0, 0.0)]
    assert not io._seek.active


def test_reverse_volts_never_above_cap():
    io = StubIO(clock=Clk())
    io.set_reverse_volts(2.0)
    assert io.sent[-1] == ('agv/drive_volts_reverse', 1.45)
    io.set_manual(True)
    assert io.manual({'cmd': 'speed', 'pct': 100})[0]
    assert io.sent[-1][0] == 'agv/drive_volts_forward'
    assert io.sent[-1][1] == pytest.approx(2.2)
    assert not any(t == 'agv/drive_volts_reverse' and v > 1.45 for t, v in
                   [s for s in io.sent if len(s) == 2])


def test_estop_works_when_not_manual():
    io = StubIO(clock=Clk())
    assert io.manual({'cmd': 'estop'})[0]
    assert io.sent[-1] == ('agv/estop', True)
    assert io.manual({'cmd': 'estop_reset'})[0]
    assert io.sent[-1] == ('agv/estop', False)


def test_timed_grip_stops_and_cancel_stops():
    c = Clk()
    io = StubIO(clock=c)
    io.set_manual(True)
    io.manual({'cmd': 'grip_timed', 'dir': 'close', 'secs': 2})
    assert io.sent[-1] == ('agv/gripper_cmd', 'close')
    c.t = 2.1
    io._tick()
    assert ('agv/gripper_cmd', 'stop') in io.sent
    io.manual({'cmd': 'grip_timed', 'dir': 'open', 'secs': 9})
    io.sent.clear()
    io.set_manual(False)
    assert ('agv/gripper_cmd', 'stop') in io.sent


import threading
import time
from types import SimpleNamespace as NS

import numpy as np


def scan_msg(ranges):
    n = len(ranges)
    return NS(ranges=ranges, angle_min=-3.14159, angle_increment=2 * 3.14159 / n)


def test_calibrate_does_not_block_tick_scans_or_estop():
    io = StubIO()
    io.set_manual(True)
    res = {}
    t = threading.Thread(target=lambda: res.update(r=io.manual({'cmd': 'calibrate_mask'})))
    t.start()
    end = time.monotonic() + 5
    while io._collect is None:                    # calibration has started collecting
        assert time.monotonic() < end, 'calibration never started'
        time.sleep(0.005)
    t0 = time.monotonic()
    io._tick()                                    # must not wait for calibration
    assert io.manual({'cmd': 'estop'})[0]
    assert ('agv/estop', True) in io.sent
    assert time.monotonic() - t0 < 0.5
    for _ in range(25):                           # scan callbacks keep running
        io._on_scan(scan_msg([0.5] * 360), True)
        time.sleep(0.005)
    t.join(6)
    assert res['r'][0] is True


def test_calibrate_calls_on_mask_and_fails_without_scans():
    got = []
    io = StubIO(on_mask=got.append)
    io.set_manual(True)
    th = threading.Thread(target=lambda: [io._on_scan(scan_msg([0.5] * 360), True) or time.sleep(0.01)
                                          for _ in range(40)])
    th.start()
    assert io.manual({'cmd': 'calibrate_mask'})[0]
    th.join()
    assert len(got) == 1 and len(got[0]) == 360


def test_rear_scan_keeps_points_up_to_1p2m():
    io = StubIO()
    r = [float('inf')] * 360
    r[0] = 0.9          # raw -pi = straight behind a rear lidar
    io._on_scan(scan_msg(r), False)
    xs, ys = io.rear_scan()
    assert len(xs) == 1 and abs(xs[0] - 0.9) < 0.02


def test_malformed_callbacks_do_not_raise():
    io = StubIO()
    io._on_oak(NS(encoding='bgr8', height=4, width=4, step=5, data=b'\0' * 3))
    io._on_status(NS(data='{"steer_angle_deg": "bad"}'))
    io._on_status(NS(data='nonsense'))
    io._on_scan(NS(ranges=None, angle_min=0, angle_increment=0), True)
    io.set_manual(True)
    io.manual({'cmd': 'steer_goto', 'deg': 10})
    io._tick()            # non-numeric angle: must not raise
    assert not io._seek.active
    ok = NS(encoding='bgr8', height=2, width=3, step=12, data=bytes(range(24)))
    io._on_oak(ok)
    assert io._oak[0].shape == (2, 3, 3)


def test_estop_cancels_motion():
    io = StubIO(clock=Clk())
    io.set_manual(True)
    io._status = {'steer_angle_deg': 0.0, 'steer_rate_dps': 0.0}
    io.manual({'cmd': 'steer_goto', 'deg': 20})
    io.manual({'cmd': 'steer_timed', 'dir': 'left', 'secs': 3})
    io.manual({'cmd': 'grip_timed', 'dir': 'close', 'secs': 5})
    io.manual({'cmd': 'estop'})
    io.manual({'cmd': 'estop_reset'})
    io.sent.clear()
    io._tick()
    assert io.sent == [('twist', 0.0, 0.0)]
    assert not io._seek.active and not io._timed_steer.active and not io._timed_grip.active


def test_seek_aborts_when_estopped():
    s = R.SteerSeek(clock=Clk())
    s.target(10)
    assert s.tick({'steer_angle_deg': 0.0, 'estopped': True}) == 0.0 and not s.active


def test_grip_hold_cancels_timed_grip_with_stop():
    io = StubIO(clock=Clk())
    io.set_manual(True)
    io.manual({'cmd': 'grip_timed', 'dir': 'close', 'secs': 5})
    io.sent.clear()
    io.manual({'cmd': 'grip_hold', 'dir': 'open', 'hold': False})
    assert ('agv/gripper_cmd', 'stop') in io.sent


def test_tick_failure_zero_twist_only_while_manual_and_log_limited():
    import logging
    recs = []
    h = logging.Handler()
    h.emit = recs.append
    R.log.addHandler(h)
    c = Clk()
    io = StubIO(clock=c)
    io.set_manual(True)

    def boom():
        raise RuntimeError('x')
    io._tick_inner = boom
    io.sent.clear()
    io._tick(); io._tick()
    assert io.sent == [('twist', 0.0, 0.0)] * 2
    assert sum('manual tick failed' in r.getMessage() for r in recs) == 1
    R.log.removeHandler(h)
    io.set_manual(False)
    io.sent.clear()
    io._tick()
    assert io.sent == []


def test_calibrate_locked_midway_does_not_call_on_mask():
    got = []
    io = StubIO(on_mask=got.append)
    io.set_manual(True)
    res = {}
    t = threading.Thread(target=lambda: res.update(r=io.manual({'cmd': 'calibrate_mask'})))
    t.start()
    time.sleep(0.05)
    for _ in range(25):
        io._on_scan(scan_msg([0.5] * 360), True)
    io.set_manual(False)
    t.join(6)
    assert res['r'] == (False, 'Manual was locked during calibration.') and got == []


def test_second_calibrate_rejected():
    io = StubIO()
    io.set_manual(True)
    t = threading.Thread(target=lambda: io.manual({'cmd': 'calibrate_mask'}))
    t.start()
    time.sleep(0.1)
    assert io.manual({'cmd': 'calibrate_mask'}) == (False, 'Calibration already in progress.')
    io.set_manual(False)
    t.join(6)


def test_estop_lock_busy_defers_cancel():
    io = StubIO(clock=Clk())
    io.set_manual(True)
    io._status = {'steer_angle_deg': 0.0}
    io.manual({'cmd': 'steer_goto', 'deg': 20})
    holder = threading.Event(); release = threading.Event()

    def hold():
        with io._mu:
            holder.set(); release.wait(3)
    th = threading.Thread(target=hold); th.start(); holder.wait()
    assert io.manual({'cmd': 'estop'})[0]
    assert ('agv/estop', True) in io.sent and io._cancel_pending and io._seek.active
    release.set(); th.join()
    io._tick()
    assert not io._seek.active and not io._cancel_pending


def test_step_health_snapshot_allows_1p5s():
    c = Clk()
    io = StubIO(clock=c)
    for s in ('status', 'imu', 'scan', 'scan_rear', 'oak'):
        io.health.note(s)
    c.t += 1.0
    assert io.health_snapshot()['status'] is False         # preflight 0.5 s
    assert all(io.step_health_snapshot().values())         # running step 1.5 s
    c.t += 0.6
    assert not any(io.step_health_snapshot().values())
