"""Simulated tests for agv_reverse_to_wall.Mission / rear_range (no ROS, no hardware)."""
import math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ubuntu_ros2'))
import numpy as np
from agv_reverse_to_wall import Mission, parse, rear_range, PRIME_S, PRIME_PAUSE_S

A = parse([])
ST = {'estopped': False, 'steer_angle_deg': 1.0, 'direction': 'forward'}


def run(wall0, v, direction='forward', steer=1.0, t_end=40.0, dt=0.1):
    """Simulate: wall range shrinks at v m/s while commanding reverse (v<0 = moves away)."""
    m, wall, t, prev, log = Mission(A), wall0, 0.0, 0.0, []
    st = dict(ST, direction=direction, steer_angle_deg=steer)
    while t < t_end:
        lin, done, msg = m.step(t, wall, 0.05, st, 0.05, True)
        if msg: log.append(msg)
        if done: return msg, wall, t, log
        if prev < 0 and m.state == 'REVERSE': wall -= v * dt
        if lin < 0: st['direction'] = 'reverse'
        prev = lin; t += dt
    return 'timeout', wall, t, log


def test_rear_range_cone():
    n = 720; inc = math.radians(0.5); amin = -math.pi
    r = np.full(n, 8.0)
    ang = np.degrees(amin + np.arange(n) * inc)
    r[np.abs((ang - 180 + 180) % 360 - 180) <= 10] = 2.5          # wall behind
    r[np.abs(ang - (-32)) < 2] = 0.8                               # side clutter
    assert abs(rear_range(r, amin, inc, 180, 15, 10, 0.12) - 2.5) < 1e-9
    r2 = r.copy(); r2[0] = 0.3                                     # one noisy point
    assert rear_range(r2, amin, inc, 180, 15, 10, 0.12) == 2.5


def test_stops_at_target():
    msg, wall, t, log = run(4.0, 0.2)
    assert msg.startswith('DONE'), msg
    assert 1.4 < wall <= 1.5
    assert any('relay primed' in l for l in log)


def test_no_prime_if_already_reverse():
    msg, wall, t, log = run(4.0, 0.2, direction='reverse')
    assert msg.startswith('DONE') and not any('primed' in l for l in log)


def test_refuses_close_wall_and_bent_wheel():
    assert run(1.7, 0.2)[0].startswith('REFUSED: wall')
    assert run(4.0, 0.2, steer=20.0)[0].startswith('REFUSED: wheel')


def test_wrong_direction_halts():
    msg, wall, t, _ = run(4.0, -0.2)
    assert 'FURTHER' in msg, msg


def test_stall_halts():
    msg, *_ = run(4.0, 0.0)
    assert 'stalled' in msg, msg


def test_stale_and_estop():
    m = Mission(A)
    assert 'stale' in m.step(0, 3.0, 2.0, ST, 0.05, True)[2]
    assert 'stale' in m.step(0, 3.0, 0.05, ST, 2.0, True)[2]
    assert 'E-stop' in m.step(0, 3.0, 0.05, dict(ST, estopped=True), 0.05, True)[2]


if __name__ == '__main__':
    for k, f in list(globals().items()):
        if k.startswith('test_'): f(); print('ok', k)
