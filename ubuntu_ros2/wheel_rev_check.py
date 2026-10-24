#!/usr/bin/env python3
"""
============================================================
 wheel_rev_check.py — rev sensor + hall fused distance check
============================================================
READ-ONLY. Claims input pins only, publishes nothing, never moves the AGV.

HARDWARE
  24 V proximity sensor on the body, target on the REAR RIGHT wheel,
  through an optocoupler to GPIO26 (header pin 37, GND pin 39). Line is
  HIGH while the target is under the sensor. Hub motor on the rear axle
  between the rear wheels: halls B/C give 160 counts per wheel turn,
  rolling circumference 1.541 m.

  Fusion logic and its limits: see wheel_distance.py.

DIRECTION SOURCE (--dir)
  halls   (default) sign of the hall B/C count over the last 0.5 s.
          Good by hand. Under power the count drops pulses but the sign
          is still expected to hold.
  bridge  'direction' field of /agv/status (the relay). Use with the
          bridge running. It is what was COMMANDED: wrong if the AGV is
          pushed or rolls against the relay.
  The halls (GPIO 17/27/22) are always claimed for the fusion: do NOT
  run this alongside agv_roam / agv_column_lap / agv_wheel_odom /
  hall_odometry.

USAGE
  python3 wheel_rev_check.py --level             # raw pin level only
  python3 wheel_rev_check.py --log revs.csv      # hand push
  python3 wheel_rev_check.py --dir bridge        # bridge running
============================================================
"""

import argparse
import json
import signal
import threading
import time

import lgpio

from hall_odometry import HALL_A, HALL_B, HALL_C, HallCounterBC, find_header_chip
from wheel_distance import CIRCUMFERENCE_M, COUNTS_PER_REV_BC, MIN_PERIOD_S, FusedDistance

REV_PIN = 26
DEBOUNCE_US = 1000            # optocoupler edges; a target pass lasts many ms
HALL_DIR_WINDOW_S = 0.5
HALL_DIR_MIN_COUNTS = 2       # fewer than this: direction unclear, keep the last one


class HallDirection:
    """Direction from the sign of the B/C count over a short window.
    sample() must be called regularly (main loop)."""

    def __init__(self, hc):
        self.hc = hc
        self.hist = []
        self.lock = threading.Lock()
        self.last = 1

    def sample(self):
        cnt, now = self.hc.snapshot()[0], time.monotonic()
        with self.lock:
            self.hist.append((now, cnt))
            while self.hist and now - self.hist[0][0] > HALL_DIR_WINDOW_S:
                self.hist.pop(0)

    def get(self):
        cnt = self.hc.snapshot()[0]
        with self.lock:
            old = self.hist[0][1] if self.hist else cnt
        if abs(cnt - old) >= HALL_DIR_MIN_COUNTS:
            self.last = 1 if cnt > old else -1
        return self.last

    def stale(self):
        return False


class BridgeDirection:
    """Direction from /agv/status 'direction' (relay state)."""

    def __init__(self):
        import rclpy
        from std_msgs.msg import String
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node('wheel_rev_check')
        self.dir, self.stamp = None, 0.0
        self.node.create_subscription(String, 'agv/status', self._cb, 10)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def _cb(self, msg):
        try:
            d = json.loads(msg.data).get('direction')
        except Exception:
            return
        if d in ('forward', 'reverse'):
            self.dir, self.stamp = (1 if d == 'forward' else -1), time.monotonic()

    def sample(self):
        pass

    def get(self):
        return self.dir if self.dir is not None else 1

    def stale(self):
        return time.monotonic() - self.stamp > 0.5

    def close(self):
        try:
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser(description='rev sensor + hall fused distance check (read-only)')
    ap.add_argument('--pin', type=int, default=REV_PIN)
    ap.add_argument('--circumference', type=float, default=CIRCUMFERENCE_M, help='rolling, metres')
    ap.add_argument('--counts-per-rev', type=int, default=COUNTS_PER_REV_BC, help='hall B/C counts per wheel turn')
    ap.add_argument('--active-low', action='store_true', help='line is LOW while the target is under the sensor')
    ap.add_argument('--dir', choices=('halls', 'bridge'), default='halls')
    ap.add_argument('--debounce-us', type=int, default=DEBOUNCE_US)
    ap.add_argument('--min-period', type=float, default=MIN_PERIOD_S)
    ap.add_argument('--log', default=None, metavar='FILE', help='CSV of every rev-sensor edge')
    ap.add_argument('--level', action='store_true', help='only show the raw pin level')
    ap.add_argument('--gpiochip', type=int, default=-1)
    a = ap.parse_args()

    chip = a.gpiochip if a.gpiochip >= 0 else find_header_chip()
    h = lgpio.gpiochip_open(chip)
    print(f'[gpiochip{chip}]  rev sensor GPIO{a.pin} ({"active LOW" if a.active_low else "active HIGH"})  '
          f'debounce {a.debounce_us} us  C {a.circumference:.3f} m  {a.counts_per_rev} counts/turn  dir={a.dir}')

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())

    lgpio.gpio_claim_alert(h, a.pin, lgpio.BOTH_EDGES)
    if a.debounce_us > 0:
        lgpio.gpio_set_debounce_micros(h, a.pin, a.debounce_us)

    def zone_level(raw):
        return (1 - raw) if a.active_low else raw

    hc = src = None
    cb = None
    lock = threading.Lock()
    rows = []

    try:
        if a.level:
            print('  raw level — pass the target under the sensor. Ctrl+C to stop.')
            while not stop.is_set():
                print(f'\r  GPIO{a.pin} = {lgpio.gpio_read(h, a.pin)}  ', end='', flush=True)
                time.sleep(0.05)
            print()
            return

        hc = HallCounterBC(h, [HALL_A, HALL_B, HALL_C])
        src = HallDirection(hc) if a.dir == 'halls' else BridgeDirection()
        fd = FusedDistance(a.circumference, a.counts_per_rev, a.min_period)
        fd.reset(hc.snapshot()[0], time.monotonic(), in_zone=bool(zone_level(lgpio.gpio_read(h, a.pin))))
        if fd.in_zone:
            print('  note: started ON the target — its first exit is the zero (exact start)')

        def on_edge(_chip, _gpio, raw, _tick):
            if raw not in (0, 1):
                return                         # 2 = watchdog
            t, d, hall = time.monotonic(), src.get(), hc.snapshot()[0]
            lv = zone_level(raw)
            with lock:
                ev = fd.on_edge(t, lv, d, hall)
                dist = fd.distance(hall, t)
                rows.append((t, lv, d, hall, ev or '', dist))
                turn_n = fd.last_turn_counts
            if ev is None:
                return
            msg = {'first': 'FIRST CROSSING — anchored',
                   'cross+': f'+1 turn ({turn_n} hall counts)',
                   'cross-': f'-1 turn ({turn_n} hall counts)',
                   'return': 'came back through the target -> +0',
                   'bounce': 'entered and backed out -> not a crossing',
                   'rejected': 'REJECTED (too soon after the last crossing)'}[ev]
            short = ''
            if ev in ('cross+', 'cross-') and turn_n is not None and turn_n < 0.98 * a.counts_per_rev:
                short = '  << HALLS SHORT'
            print(f'\n  {"FWD" if d > 0 else "REV"}  {msg}{short}  -> {dist:+.3f} m')

        cb = lgpio.callback(h, a.pin, lgpio.BOTH_EDGES, on_edge)

        print('=' * 72)
        print('  Push / drive the AGV. "fused" = rev sensor + halls, from the start.')
        print('  "hall" = halls alone. Ctrl+C to finish.')
        print('=' * 72)
        t0 = time.monotonic()
        while not stop.is_set():
            src.sample()
            hall = hc.snapshot()[0]
            with lock:
                fused, honly, anch, mode = (fd.distance(hall, time.monotonic()), fd.hall_only(hall),
                                            fd.anchored, fd.mode)
            warn = '  [no /agv/status!]' if src.stale() else ''
            tag = '' if anch else ' (no crossing yet: hall only)'
            print(f'\r  {time.monotonic() - t0:6.1f}s  pin {lgpio.gpio_read(h, a.pin)}  '
                  f'fused {fused:+8.3f} m [{mode}]{tag}  hall {honly:+8.3f} m{warn}   ', end='', flush=True)
            time.sleep(0.05)
        print()

        hall = hc.snapshot()[0]
        with lock:
            print('\n' + '=' * 72)
            print(f'  fused distance  : {fd.distance(hall, time.monotonic()):+.3f} m   (at last crossing {fd.anchor_m():+.3f} m)')
            print(f'  hall only       : {fd.hall_only(hall):+.3f} m')
            print(f'  turns {fd.turns:+d}   crossings {fd.crossings}   returns {fd.returns}   '
                  f'bounces {fd.bounces}   rejected {fd.rejected}')
            print(f'  short turns (hall dropouts): {fd.short_turns}   '
                  f'last turn {fd.last_turn_counts} counts (nominal {a.counts_per_rev})')
            if fd.rejected:
                print('  !! rejected crossings: noise / double triggers — check wiring and debounce')
            print('=' * 72)

    finally:
        if cb:
            try:
                cb.cancel()
            except Exception:
                pass
        if hc:
            hc.cancel()
        if isinstance(src, BridgeDirection):
            src.close()
        if a.log and rows:
            with open(a.log, 'w') as f:
                f.write('t_monotonic,zone,dir,hall_bc,event,fused_m\n')
                for r in rows:
                    f.write(f'{r[0]:.4f},{r[1]},{r[2]},{r[3]},{r[4]},{r[5]:.3f}\n')
            print(f'  [{len(rows)} edges written to {a.log}]')
        try:
            lgpio.gpiochip_close(h)
        except Exception:
            pass


if __name__ == '__main__':
    main()
