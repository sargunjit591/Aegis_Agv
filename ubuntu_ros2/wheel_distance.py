#!/usr/bin/env python3
"""
wheel_distance.py — distance from the rear-right wheel revolution sensor
fused with the hub-motor hall count. Pure logic, no hardware, no ROS.

GEOMETRY
  Hub motor sits on the rear axle between the two rear wheels, so the
  halls and the rear-right wheel turn together: one wheel turn is a fixed
  number of hall counts (40 pole pairs -> 240 three-hall counts ->
  160 B/C counts) and the rolling circumference is 1.541 m.

CROSSINGS (rev sensor)
  The target is a ZONE on the wheel: the line goes HIGH on entry and LOW
  on exit. A crossing is a complete pass: entered and left in the same
  direction. Entering and backing out the same way is a bounce, not a
  crossing. Between two crossings the wheel cannot pass the zone, so the
  next crossing is either:
      same direction as the last crossing -> +/- one turn
      opposite direction                  -> back through the same zone, 0
  Error at a crossing is at most the zone width (a few cm) and never
  accumulates. If the wheel STARTS on the target, its first exit is the
  first crossing (start offset = less than the zone width): the most
  exact way to start.

FUSION
  distance = start -> first crossing                       (offset, <= 1 turn)
           + turns x circumference                         (exact)
           + travel since the last crossing                (interpolation,
                                                            clamped to 1 turn)
  Interpolation and offset use, in order of preference:
    hall   the B/C count x (circumference / counts in the last full turn),
           when that last turn's count was plausible (or no turn yet)
    time   speed from the last full turn (circumference / its duration)
           x time, when the last turn's hall count was NOT plausible
           (hall dropouts under motor power, 2026-10-03)
  Clamping means a dead hall count can never cost more than one turn,
  and every crossing wipes the error out.
"""

CIRCUMFERENCE_M = 1.541
COUNTS_PER_REV_BC = 160          # 40 pole pairs x 4 B/C counts per cycle
MIN_PERIOD_S = 0.25              # same-direction crossings faster than this are noise
NOMINAL_SPEED_MPS = 0.27         # 1.60 V fixed drive (agv_timed_route.py)
HALL_OK_MIN_FRAC = 0.9           # last turn's hall count must be within these
HALL_OK_MAX_FRAC = 1.05          # fractions of nominal to be trusted
SHORT_FRAC = 0.98                # below this: flag as hall dropout


class FusedDistance:

    def __init__(self, circumference=CIRCUMFERENCE_M, counts_per_rev=COUNTS_PER_REV_BC,
                 min_period_s=MIN_PERIOD_S, nominal_speed=NOMINAL_SPEED_MPS):
        self.C = circumference
        self.cpr = counts_per_rev
        self.nominal_scale = circumference / counts_per_rev
        self.min_period_s = min_period_s
        self.nominal_speed = nominal_speed
        self.reset(0, 0.0)

    def reset(self, hall_count, t, in_zone=False):
        """hall_count: current signed B/C count. t: now (s). in_zone: current
        zone level (if the wheel starts on the target, its first exit is the
        first crossing)."""
        self.hall0, self.t0 = hall_count, t
        self.in_zone = in_zone
        self.entry_dir = None
        self.started_in_zone = in_zone
        self.anchored = False
        self.pre_counts = 0       # hall counts from start to the first crossing
        self.pre_time = 0.0       # time from start to the first crossing
        self.turns = 0
        self.last_dir = 0
        self.last_t = None
        self.anchor_hall = None
        self.scale = self.nominal_scale
        self.speed = self.nominal_speed
        self.hall_ok = True       # trusted until a full turn says otherwise
        self.crossings = 0
        self.returns = 0          # crossings back through the same zone (counted 0)
        self.bounces = 0          # entered and backed out (not a crossing)
        self.rejected = 0         # same-direction crossings faster than min_period
        self.short_turns = 0      # full turns with too few hall counts
        self.last_turn_counts = None

    # ---- events ----
    def on_edge(self, t, level, direction, hall_count):
        """level 1 = entered the zone, 0 = left it. direction +1 / -1 at
        that moment. Returns 'first', 'cross+', 'cross-', 'return',
        'bounce', 'rejected' or None (an entry, or a repeated level)."""
        if direction not in (1, -1):
            raise ValueError('direction must be +1 or -1')
        if level == 1:
            if self.in_zone:
                return None
            self.in_zone, self.entry_dir = True, direction
            return None
        if not self.in_zone:
            return None
        self.in_zone = False
        entry, self.entry_dir = self.entry_dir, None
        if entry is None:
            # started on the target: leaving it either way is within the
            # zone width of the start
            if not self.anchored:
                return self._crossing(t, direction, hall_count)
            return None
        if direction != entry:
            self.bounces += 1
            return 'bounce'
        return self._crossing(t, direction, hall_count)

    def _crossing(self, t, d, hall):
        if not self.anchored:
            self.anchored = True
            self.pre_counts = hall - self.hall0
            self.pre_time = t - self.t0
            self._anchor(t, d, hall)
            return 'first'
        if d == self.last_dir:
            if t - self.last_t < self.min_period_s:
                self.rejected += 1
                return 'rejected'
            self.turns += d
            n = abs(hall - self.anchor_hall)
            self.last_turn_counts = n
            if n < SHORT_FRAC * self.cpr:
                self.short_turns += 1
            self.hall_ok = HALL_OK_MIN_FRAC * self.cpr <= n <= HALL_OK_MAX_FRAC * self.cpr
            self.scale = self.C / n if self.hall_ok else self.nominal_scale
            self.speed = self.C / (t - self.last_t)
            self._anchor(t, d, hall)
            return 'cross+' if d > 0 else 'cross-'
        self.returns += 1
        self._anchor(t, d, hall)
        return 'return'

    def _anchor(self, t, d, hall):
        self.crossings += 1
        self.last_dir, self.last_t, self.anchor_hall = d, t, hall

    # ---- readout ----
    @property
    def mode(self):
        return 'hall' if self.hall_ok else 'time'

    def _clamp_side(self, v, d):
        return min(max(v, 0.0), self.C) if d > 0 else min(max(v, -self.C), 0.0)

    def offset_m(self):
        """Start -> first crossing, capped at one turn."""
        if self.hall_ok:
            v = self.pre_counts * self.scale
        else:
            v = self.last_dir * self.pre_time * self.speed
        return min(max(v, -self.C), self.C)

    def anchor_m(self):
        """Distance at the last crossing: exact turns plus the start offset."""
        return self.offset_m() + self.turns * self.C

    def distance(self, hall_count, t):
        """Best distance from the start, metres."""
        if not self.anchored:
            return self.hall_only(hall_count)
        if self.hall_ok:
            h = (hall_count - self.anchor_hall) * self.scale
        else:
            h = self.last_dir * (t - self.last_t) * self.speed
        return self.anchor_m() + self._clamp_side(h, self.last_dir)

    def time_estimate(self, drive_t):
        """Distance from drive time at the measured (or nominal) speed —
        for backstops only."""
        return drive_t * self.speed

    def hall_only(self, hall_count):
        return (hall_count - self.hall0) * self.nominal_scale
