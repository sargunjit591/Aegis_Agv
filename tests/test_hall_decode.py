#!/usr/bin/env python3
"""Hall decoders: synthetic sequences and replays of raw edge logs from the
AGV (tests/data). No hardware: lgpio is mocked.

    python3 tests/test_hall_decode.py
"""
import os
import sys
import types

_levels = {17: 0, 27: 0, 22: 1}
_m = types.ModuleType('lgpio')
_m.BOTH_EDGES = 3
_m.gpio_claim_alert = lambda *a, **k: 0
_m.gpio_set_debounce_micros = lambda *a, **k: 0
_m.gpio_read = lambda h, p: _levels[p]
_m.callback = lambda h, p, e, f: types.SimpleNamespace(cancel=lambda: None)
sys.modules['lgpio'] = _m

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..', 'ubuntu_ros2'))
from hall_odometry import HallCounter, HallCounterBC, M_PER_COUNT_ABC, M_PER_COUNT_BC

PINS = [17, 27, 22]


def make(cls, state):
    for p, sh in zip(PINS, (2, 1, 0)):
        _levels[p] = (state >> sh) & 1
    return cls(0, PINS)


def feed_states(c, states):
    """Drive the counter through 3-bit states, one pin edge at a time."""
    t = 0
    for s in states:
        for p, sh in zip(PINS, (2, 1, 0)):
            lv = (s >> sh) & 1
            if lv != (c.state >> sh) & 1:
                t += 1000
                c._on_edge(0, p, lv, t)


def replay(cls, name):
    lines = open(os.path.join(HERE, 'data', name)).read().split('\n')
    c = make(cls, int(lines[0].split()[lines[0].split().index('start_state') + 1], 2))
    for ln in lines[1:]:
        if ln:
            t, g, lv = ln.split(',')
            c._on_edge(0, int(g), int(lv), int(t))
    return c


RING = HallCounter.RING
assert abs(6 * M_PER_COUNT_ABC - 4 * M_PER_COUNT_BC) < 1e-12      # same metres per cycle

# clean rotation, 10 cycles each way: both decoders give the same distance
for cls, per in ((HallCounter, 6), (HallCounterBC, 4)):
    c = make(cls, RING[0])
    feed_states(c, (RING[1:] + RING[:1]) * 10)
    assert c.snapshot()[0] == 10 * per and c.missed == 0 and c.invalid == 0, c.snapshot()
    feed_states(c, RING[::-1] * 10)                              # and back again
    assert c.snapshot()[0] == 0 and c.missed == 0, c.snapshot()

# a bounce (state and back) cancels in both
for cls in (HallCounter, HallCounterBC):
    c = make(cls, RING[0])
    feed_states(c, [RING[1], RING[0], RING[1], RING[0]])
    assert c.snapshot()[0] == 0, c.snapshot()

# hall A stuck high for whole cycles: abc loses the cycle, bc does not care
stuck = [s | 0b100 for s in (RING[1:] + RING[:1]) * 5]
c = make(HallCounterBC, RING[0] | 0b100)
feed_states(c, stuck)
assert c.snapshot()[0] == 20 and c.missed == 0, c.snapshot()
c = make(HallCounter, RING[0] | 0b100)
feed_states(c, stuck)
assert c.snapshot()[0] < 15, c.snapshot()

# B and C changing in one step: direction unknown, reported, not counted
c = make(HallCounterBC, 0b001)
assert c._decode(0b010) and c.missed == 1 and c.count == 0         # 01 -> 10 in one go

# --- replays of logs from the AGV, 2026-10-03 ---
# 6 s powered, forward, ~0.18 m/s. Hall A dropped pulses.
bc = replay(HallCounterBC, 'halls_powered_fwd_2026-10-03.csv')
abc = replay(HallCounter, 'halls_powered_fwd_2026-10-03.csv')
assert bc.count == 110 and bc.missed == 0, bc.snapshot()
assert abc.count == 70 and abc.invalid > 50, abc.snapshot()       # the under-read this replaces
print(f'  powered forward: bc {bc.count} counts = {bc.count * M_PER_COUNT_BC:.2f} m, '
      f'abc {abc.count} counts = {abc.count * M_PER_COUNT_ABC:.2f} m')
# hand-rolled backwards, ~0.6 m/s, ~5 cycles: the two agree to within the ends
bc = replay(HallCounterBC, 'halls_hand_rev_2026-10-03.csv')
abc = replay(HallCounter, 'halls_hand_rev_2026-10-03.csv')
assert bc.count == -18 and bc.missed == 0 and abc.count == -32, (bc.snapshot(), abc.snapshot())
assert abs(bc.count * M_PER_COUNT_BC - abc.count * M_PER_COUNT_ABC) < 0.04
print(f'  hand reverse:    bc {bc.count * M_PER_COUNT_BC:+.2f} m, abc {abc.count * M_PER_COUNT_ABC:+.2f} m')

print('hall decode: all checks passed')
