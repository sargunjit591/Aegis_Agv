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
