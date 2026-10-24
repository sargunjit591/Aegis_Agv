#!/usr/bin/env python3
"""FusedDistance (wheel_distance.py): rev-sensor zone crossings + hall count,
with the time fallback. Pure logic, no hardware. A simulated wheel produces
both signals.

    python3 tests/test_wheel_rev.py
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ubuntu_ros2'))
from wheel_distance import FusedDistance

C = 1.541
CPR = 160
ZONE = (0.70, 0.74)      # target zone on the wheel, metres of rolling travel mod C


class Wheel:
    """Moves in small steps; emits zone edges and a hall count.
    drop: fraction of hall counts lost (hall dropouts under power)."""

    def __init__(self, fd, start=0.0, drop=0.0):
        self.fd, self.x0, self.x, self.t, self.drop = fd, start, start, 0.0, drop
        self.hall_f = 0.0
        self.events = []
        fd.reset(0, 0.0, in_zone=self.in_zone())

    def in_zone(self):
        p = self.x % C
        return ZONE[0] <= p < ZONE[1]

    def hall(self):
        return int(round(self.hall_f))

    def move(self, dist, speed=0.27, dt=0.002):
        d = 1 if dist > 0 else -1
        for _ in range(int(round(abs(dist) / (speed * dt)))):
            was = self.in_zone()
            self.x += d * speed * dt
            self.t += dt
            self.hall_f += d * speed * dt / C * CPR * (1.0 - self.drop)
            now = self.in_zone()
            if now != was:
                ev = self.fd.on_edge(self.t, int(now), d, self.hall())
                if ev:
                    self.events.append(ev)

    def true(self):
        return self.x - self.x0

    def dist(self):
        return self.fd.distance(self.hall(), self.t)


def near(a, b, tol):
    return abs(a - b) <= tol


# straight forward 8 m, halls good: fused tracks within the zone width
fd = FusedDistance(C, CPR)
w = Wheel(fd)
w.move(8.0)
assert near(w.dist(), w.true(), 0.05), (w.dist(), w.true())
assert fd.turns == 4 and fd.short_turns == 0 and fd.mode == 'hall', (fd.turns, fd.mode)

# and back to the start
w.move(-8.0)
assert near(w.dist(), w.true(), 0.05), (w.dist(), w.true())

# enter the zone forward, back out, then a full turn reverse (old bug)
fd = FusedDistance(C, CPR)
w = Wheel(fd)
w.move(2.0)
w.move(ZONE[0] + C - (w.x % C) + 0.01)
w.move(-0.02)
assert w.events[-1] == 'bounce', w.events
w.move(-C)
assert near(w.dist(), w.true(), 0.05), (w.dist(), w.true())

# rocking on the target many times adds nothing
fd = FusedDistance(C, CPR)
w = Wheel(fd)
w.move(2.0)
for _ in range(10):
    w.move(0.08, speed=0.2)
    w.move(-0.08, speed=0.2)
assert near(w.dist(), w.true(), 0.05), (w.dist(), w.true())

# small hall loss (5%): stays in hall mode, adaptive scale keeps it tight
fd = FusedDistance(C, CPR)
w = Wheel(fd, drop=0.05)
w.move(5.0)
assert fd.mode == 'hall' and near(w.dist(), w.true(), 0.06), (fd.mode, w.dist(), w.true())

# heavy hall loss (60%, the 2026-10-03 failure): falls back to time, still tight
fd = FusedDistance(C, CPR)
w = Wheel(fd, drop=0.6)
w.move(5.0)
assert fd.mode == 'time', fd.mode
assert near(w.dist(), w.true(), 0.06), (w.dist(), w.true())
assert not near(fd.hall_only(w.hall()), w.true(), 2.0)

# halls dead from the start: still within the clamp, time takes over
fd = FusedDistance(C, CPR)
w = Wheel(fd, drop=1.0)
w.move(5.0)
assert fd.mode == 'time' and near(w.dist(), w.true(), 0.06), (fd.mode, w.dist(), w.true())

# start ON the target: first exit anchors at ~0, then exact
fd = FusedDistance(C, CPR)
w = Wheel(fd, start=0.72, drop=0.6)
assert fd.in_zone
w.move(5.0)
assert w.events[0] == 'first', w.events
assert near(fd.offset_m(), 0.02, 0.03), fd.offset_m()
assert near(w.dist(), w.true(), 0.06), (w.dist(), w.true())

# double trigger in the same direction is rejected
fd = FusedDistance(C, CPR)
fd.reset(0, 0.0)
fd.on_edge(0.0, 1, 1, 0); fd.on_edge(0.01, 0, 1, 1)       # first
fd.on_edge(6.0, 1, 1, 160); fd.on_edge(6.01, 0, 1, 161)   # +1 turn
fd.on_edge(6.05, 1, 1, 165); fd.on_edge(6.06, 0, 1, 166)  # too soon
assert fd.turns == 1 and fd.rejected == 1

try:
    FusedDistance(C, CPR).on_edge(0, 1, 0, 0)
    raise SystemExit('direction 0 should raise')
except ValueError:
    pass

print('test_wheel_rev: all passed')
