#!/usr/bin/env python3
"""
============================================================
BLDC HALL ODOMETRY — COUNT, DIRECTION, CALIBRATION
============================================================
Turns your drive motor's existing hall sensors into a wheel
encoder. No new sensor hardware — you are reading the three
signals the controller already uses for commutation.

WIRING (BSS138 4-channel level shifter)
    HV   <- Pi 5 V            LV   <- Pi 3.3 V
    GND  <- hall black        GND  <- Pi GND
    HV1  <- hall A (yellow)   LV1  -> GPIO17
    HV2  <- hall B (green)    LV2  -> GPIO27
    HV3  <- hall C (blue)     LV3  -> GPIO22

  * TAP IN PARALLEL. Never cut the hall cable — the controller
    needs those signals to commutate.
  * Halls are 5 V, Pi GPIO is 3.3 V and is NOT 5 V tolerant —
    the shifter is mandatory.
  * Hall red (+5 V from the controller) stays unconnected. Do
    not draw power from it.

HOW IT COUNTS
  Three halls give six unique states per electrical cycle. Every
  state transition is a count. Counts per wheel revolution
  = 6 x pole pairs x gear ratio. You never need those numbers:
  --calibrate measures metres per count directly.

  Direction comes from the state SEQUENCE, so it stays correct
  even if the AGV rolls backwards on a slope with no power.

  The state is built from the kernel's edge events (level and
  timestamp per pin), not by re-reading the pins when Python
  gets round to it. Each pin has a kernel debounce (--debounce-us)
  so ringing on a slow edge is not counted as motion. Real edges
  on one pin are milliseconds apart, so 300 us costs nothing.

TWO DECODERS
  abc  all three halls, 6 counts per cycle (HallCounter). Exact by
       hand, but on this AGV hall A (yellow, GPIO17) drops pulses
       when the motor is driving: 2026-10-03, 6 s at ~0.18 m/s gave
       70 counts (0.45 m) where B/C gave 27.5 cycles (1.06 m).
       --check always uses it: it is the wiring test for all three.
  bc   halls B and C only, as a quadrature pair, 4 counts per cycle
       (HallCounterBC), 0.0096315 m/count. Default for --calibrate
       and --odom, and what the missions use.

THREE MODES
  --check       verify wiring: shows live hall states and counts
  --calibrate   roll a measured distance, get metres per count
  --odom        live distance readout using a saved calibration

TYPICAL SESSION
  1. python3 hall_odometry.py --check
        Rotate the wheel by hand. All six states must appear,
        invalid must stay 0, and the count must rise one way
        and fall the other.
  2. python3 hall_odometry.py --calibrate --distance 5.0
        Push the AGV exactly 5 m along a tape measure.
  3. python3 hall_odometry.py --odom --m-per-count 0.0080

DEPENDENCIES
  pip install lgpio --break-system-packages
============================================================
"""

import argparse
import signal
import threading
import time

import lgpio

# ---- default pins (free in the AGV's current map) ----
HALL_A = 17
HALL_B = 27
HALL_C = 22

DEBOUNCE_US = 300

# 3 x 5.00 m hand-pushed, all three halls, 2026-10-03: 6 counts per electrical cycle
M_PER_COUNT_ABC = 0.006421
# the same metres per cycle over the 4 counts of the B/C decoder
M_PER_COUNT_BC = M_PER_COUNT_ABC * 6.0 / 4.0        # 0.0096315
RATE_WINDOW_S = 0.05


def find_header_chip():
    """gpiochip0 on Raspberry Pi OS, gpiochip4 on Ubuntu 24.04."""
    for n in range(8):
        try:
            h = lgpio.gpiochip_open(n)
        except Exception:
            continue
        try:
            info = lgpio.gpio_get_chip_info(h)
            if isinstance(info, (list, tuple)) and len(info) >= 4:
                lines, label = info[1], str(info[3])
            else:
                lines, label = getattr(info, 'lines', 0), str(getattr(info, 'label', ''))
            if 'rp1' in label.lower() or lines == 54:
                return n
        except Exception:
            pass
        finally:
            try:
                lgpio.gpiochip_close(h)
            except Exception:
                pass
    return 0


class _HallEdges:
    """Edge capture shared by both decoders: claims the three pins, builds
    the raw 3-bit state (A B C) from kernel edge events, keeps the raw log
    and the counters. A subclass turns state changes into counts."""

    # the six valid 3-bit hall states, in commutation order
    RING = [0b001, 0b011, 0b010, 0b110, 0b100, 0b101]

    def __init__(self, h, pins, debounce_us=DEBOUNCE_US):
        self.h = h
        self.pins = list(pins)
        self.shift = {self.pins[0]: 2, self.pins[1]: 1, self.pins[2]: 0}
        self.lock = threading.Lock()
        self.count = 0            # signed, direction-aware
        self.transitions = 0      # unsigned, every counted state change
        self.invalid = 0          # illegal 3-bit states (000 / 111)
        self.missed = 0           # jumps of half a cycle: direction unknown, not counted
        self.state = None         # raw 3-bit state, built from edge events
        self.win_t = None         # start of the current rate window
        self.win_count = 0        # signed count at the start of that window
        self.max_rate = 0.0       # peak NET count rate, counts/s
        self.seen = set()         # every raw state observed, valid or not
        self.idx = {s: i for i, s in enumerate(self.RING)}
        self.log = None           # list of raw (tick_ns, gpio, level) when --log
        self.cbs = []

        for p in self.pins:
            lgpio.gpio_claim_alert(self.h, p, lgpio.BOTH_EDGES)
            if debounce_us > 0:
                lgpio.gpio_set_debounce_micros(self.h, p, debounce_us)
        for p in self.pins:
            self.cbs.append(lgpio.callback(self.h, p, lgpio.BOTH_EDGES,
                                           self._on_edge))
        self._resync()

    def read_state(self):
        a = lgpio.gpio_read(self.h, self.pins[0])
        b = lgpio.gpio_read(self.h, self.pins[1])
        c = lgpio.gpio_read(self.h, self.pins[2])
        return (a << 2) | (b << 1) | c

    def _resync(self):
        s = self.read_state()
        with self.lock:
            self.state = s
            self.start_state = s
            if self.log is not None:
                self.log.clear()
            self._sync(s)
            self.win_t = None
            self.seen.add(s)

    def _on_edge(self, chip, gpio, level, tick):
        if level not in (0, 1) or gpio not in self.shift:
            return                         # 2 = watchdog, not an edge
        bit = 1 << self.shift[gpio]
        with self.lock:
            if self.log is not None:
                self.log.append((tick, gpio, level))
            s = (self.state | bit) if level else (self.state & ~bit)
            if s == self.state:
                return
            self.state = s
            self.seen.add(s)
            if s not in self.idx:
                self.invalid += 1          # never valid on a good 3-hall motor
            if not self._decode(s):
                return
            self.transitions += 1

            # rate = net counts over a window, so chatter (+1/-1 pairs)
            # and bunched event delivery cannot inflate it
            now = time.monotonic()
            if self.win_t is None:
                self.win_t, self.win_count = now, self.count
            elif now - self.win_t >= RATE_WINDOW_S:
                r = abs(self.count - self.win_count) / (now - self.win_t)
                if r > self.max_rate:
                    self.max_rate = r
                self.win_t, self.win_count = now, self.count

    def snapshot(self):
        with self.lock:
            return (self.count, self.transitions, self.invalid,
                    self.missed, self.max_rate, self.state)

    def zero(self):
        with self.lock:
            self.count = 0
            self.transitions = 0
            self.invalid = 0
            self.missed = 0
            self.max_rate = 0.0
            self.seen = set()
        self._resync()

    def cancel(self):
        for cb in self.cbs:
            try:
                cb.cancel()
            except Exception:
                pass


class HallCounter(_HallEdges):
    """All three halls: 6 counts per electrical cycle (M_PER_COUNT_ABC).

    The six valid states in order form a repeating ring. Moving to
    the next state in the ring is +1, the previous is -1. A jump of
    two ring steps (the state between was skipped or read as 000/111)
    is unambiguous and counts as +2 / -2. A jump of three is half a
    cycle either way: direction unknown, nothing is counted, and it
    is reported as missed.

    UNDER-READS UNDER MOTOR POWER on this AGV: hall A drops pulses when
    the motor is driving (see the header). Use it for --check only."""

    def _sync(self, s):
        self.last_state = s if s in self.idx else None    # last VALID state

    def _decode(self, s):
        if s not in self.idx:
            return False
        if self.last_state is None:
            self.last_state = s
            return False
        if s == self.last_state:
            return False
        step = (self.idx[s] - self.idx[self.last_state]) % 6
        if step == 3:
            self.missed += 1
        else:
            self.count += (0, 1, 2, 0, -2, -1)[step]
        self.last_state = s
        return True


class HallCounterBC(_HallEdges):
    """Halls B and C only, as a quadrature pair: 4 counts per electrical
    cycle (M_PER_COUNT_BC). Hall A is still captured and logged, and
    `invalid` still counts 000/111 (a measure of hall A's health), but A
    plays no part in the count.

    B C go 01 -> 11 -> 10 -> 00 -> 01 driving forward. The next state is
    +1, the previous is -1, so a bounce cancels itself. Both bits changing
    at once is half a cycle either way: direction unknown, nothing is
    counted, and it is reported as missed."""

    QUAD = [0b01, 0b11, 0b10, 0b00]

    def _sync(self, s):
        self.qidx = {q: i for i, q in enumerate(self.QUAD)}
        self.last_q = s & 0b011

    def _decode(self, s):
        q = s & 0b011
        if q == self.last_q:
            return False
        step = (self.qidx[q] - self.qidx[self.last_q]) % 4
        if step == 2:
            self.missed += 1
        else:
            self.count += 1 if step == 1 else -1
        self.last_q = q
        return True


def bits(state):
    if state is None:
        return '---'
    return format(state, '03b')


def main():
    ap = argparse.ArgumentParser(description='BLDC hall wheel odometry')
    ap.add_argument('--check', action='store_true', help='verify the wiring')
    ap.add_argument('--calibrate', action='store_true',
                    help='roll a measured distance to get metres per count')
    ap.add_argument('--odom', action='store_true', help='live distance readout')
    ap.add_argument('--distance', type=float, default=5.0,
                    help='the measured distance you will roll, in metres')
    ap.add_argument('--m-per-count', type=float, default=None,
                    help='calibration value for --odom')
    ap.add_argument('--pins', type=int, nargs=3, default=[HALL_A, HALL_B, HALL_C],
                    metavar=('A', 'B', 'C'))
    ap.add_argument('--debounce-us', type=int, default=DEBOUNCE_US,
                    help='per-pin kernel glitch filter in microseconds; 0 = off')
    ap.add_argument('--log', default=None, metavar='FILE',
                    help='write every raw edge (tick_ns,gpio,level) to a CSV')
    ap.add_argument('--decode', choices=('bc', 'abc'), default='bc',
                    help='decoder for --calibrate / --odom (--check is always abc)')
    ap.add_argument('--gpiochip', type=int, default=-1)
    a = ap.parse_args()

    if not (a.check or a.calibrate or a.odom):
        ap.print_help()
        return

    chip = a.gpiochip if a.gpiochip >= 0 else find_header_chip()
    h = lgpio.gpiochip_open(chip)
    print(f'[gpiochip{chip}]  halls on GPIO {a.pins[0]}/{a.pins[1]}/{a.pins[2]}'
          f'  debounce {a.debounce_us} us')

    decode = 'abc' if a.check else a.decode
    hc = (HallCounter if decode == 'abc' else HallCounterBC)(h, a.pins, a.debounce_us)
    print(f'decoder {decode}: ' + ('all three halls, 6 counts per cycle' if decode == 'abc'
                                  else 'halls B and C, 4 counts per cycle'))
    if a.log:
        hc.log = []
    stop = threading.Event()

    def on_sig(_s, _f):
        stop.set()
    signal.signal(signal.SIGINT, on_sig)

    try:
        # ---------------- wiring check ----------------
        if a.check:
            print('=' * 62)
            print('  WIRING CHECK — rotate the drive wheel BY HAND')
            print('  All three bits must toggle. Count must rise and fall')
            print('  with direction. Ctrl+C to finish.')
            print('=' * 62)
            while not stop.is_set():
                cnt, tr, inv, mis, rate, st = hc.snapshot()
                print(f'\r  state {bits(st)}  count {cnt:+7d}  edges {tr:6d}  '
                      f'invalid {inv:4d}  missed {mis:4d}  peak {rate:6.0f} Hz  ',
                      end='', flush=True)
                time.sleep(0.1)
            print()
            cnt, tr, inv, mis, rate, st = hc.snapshot()
            with hc.lock:
                seen = set(hc.seen)
            valid = sorted(bits(s) for s in seen if s in hc.idx)
            bad = sorted(bits(s) for s in seen if s not in hc.idx)
            print(f'\n  valid states seen  : {len(valid)} of 6  {valid}')
            print(f'  invalid states seen: {bad if bad else "none"}')
            print(f'  net count {cnt:+d} from {tr} counted edges '
                  f'({tr - abs(cnt)} cancelled out as back-and-forth)')
            if len(valid) < 6:
                print('  !! Fewer than 6 valid states — a hall tap is bad,')
                print('     or you did not rotate far enough.')
            if inv > 0:
                print('  note: 000/111 seen — one hall edge is arriving late.')
                print('     The count stays exact as long as missed is 0.')
            if mis > 0:
                print('  !! Missed (3-step jumps) — counts were lost; '
                      'check the taps and the shared ground.')
            if len(valid) == 6 and mis == 0:
                print('  OK — wiring is good and the count is exact BY HAND. Under motor')
                print('     power hall A drops pulses; the missions count on B and C.')
            return

        # ---------------- calibration ----------------
        if a.calibrate:
            print('=' * 62)
            print('  CALIBRATION')
            print(f'  You will roll the AGV exactly {a.distance:.2f} m.')
            print('  Mark the start on the floor with tape, measure the end.')
            print('  Push it by hand or drive it — straight line either way.')
            print('=' * 62)
            input('  Position the AGV at the START mark, then press Enter...')
            hc.zero()
            print(f'\n  counting... roll it {a.distance:.2f} m forward, '
                  f'then press Enter')
            done = threading.Event()
            threading.Thread(target=lambda: (input(), done.set()),
                             daemon=True).start()
            while not done.is_set() and not stop.is_set():
                cnt, tr, inv, mis, rate, st = hc.snapshot()
                print(f'\r  count {cnt:+7d}   peak edge rate {rate:6.0f} Hz  ',
                      end='', flush=True)
                time.sleep(0.1)
            cnt, tr, inv, mis, rate, st = hc.snapshot()
            print()
            if abs(cnt) < 10:
                print('\n  Almost no counts — check the wiring with --check first.')
                return
            mpc = a.distance / abs(cnt)
            print()
            print('=' * 62)
            print('  RESULT')
            print('=' * 62)
            print(f'  distance rolled   : {a.distance:.3f} m')
            print(f'  counts            : {cnt:+d}')
            print(f'  METRES PER COUNT  : {mpc:.6f}')
            print(f'  resolution        : {mpc * 1000.0:.2f} mm per count')
            print(f'  peak edge rate    : {rate:.0f} Hz')
            print(f'  missed edges      : {mis}   invalid states: {inv}')
            if mis > 0:
                print('  !! Missed edges — counts were lost. DO NOT USE this')
                print('     value; fix --check first.')
            if rate > 2000:
                print('  !! Peak rate above 2 kHz — too fast for reliable')
                print('     counting in Python. Use a microcontroller.')
            print()
            print('  Use it with:')
            print(f'    python3 hall_odometry.py --odom --decode {decode} '
                  f'--m-per-count {mpc:.6f}')
            print('=' * 62)
            return

        # ---------------- live odometry ----------------
        if a.odom:
            if a.m_per_count is None:
                a.m_per_count = M_PER_COUNT_ABC if decode == 'abc' else M_PER_COUNT_BC
            print('=' * 62)
            print(f'  LIVE ODOMETRY   {a.m_per_count * 1000:.2f} mm per count')
            print('  Ctrl+C to stop.')
            print('=' * 62)
            hc.zero()
            t0 = time.monotonic()
            last_cnt, last_t = 0, t0
            while not stop.is_set():
                cnt, tr, inv, mis, rate, st = hc.snapshot()
                now = time.monotonic()
                dist = cnt * a.m_per_count
                dt = now - last_t
                speed = ((cnt - last_cnt) * a.m_per_count / dt) if dt > 0.2 else None
                if dt > 0.2:
                    last_cnt, last_t = cnt, now
                sp = f'{speed:+5.2f} m/s' if speed is not None else '  --   '
                print(f'\r  distance {dist:+8.3f} m   {sp}   '
                      f'count {cnt:+7d}   missed {mis:4d}  ', end='', flush=True)
                time.sleep(0.1)
            print()
            return

    finally:
        hc.cancel()
        if a.log:
            with hc.lock:
                rows = list(hc.log)
            with open(a.log, 'w') as f:
                f.write(f'# pins {a.pins[0]},{a.pins[1]},{a.pins[2]} '
                        f'start_state {bits(hc.start_state)} '
                        f'debounce_us {a.debounce_us}\n')
                for t, g, lv in rows:
                    f.write(f'{t},{g},{lv}\n')
            print(f'  [{len(rows)} raw edges written to {a.log}]')
        try:
            lgpio.gpiochip_close(h)
        except Exception:
            pass


if __name__ == '__main__':
    main()
