#!/usr/bin/env python3
"""Stall demo, one go (2026-11-20). Start: AGV in the entry stem facing the top tape, ~43 cm from the
left stem tape, gripper open, drum at the right end of the bar.

  1 straight   creep to the top tape near-edge 1.12 m (lane_hop, camera)            [turn point]
  2 steer      standing, wheel to +44 (bridge limit)
  3 arc        forward full left to ~89 deg of yaw (stall_turn arc, corner guard)
  4 steer      wheel straight (+4)
  5 open       gripper open 6 s (already open; makes sure)
  6 approach   smooth_approach --grip (rear lidar)                                  [drum gripped]
  7 carry      creep forward until the far-left end tape near-edge is 0.55 m ahead (lane_hop, drum watch)
  8 return     reverse until the entry-opening corner is 1.66 m ahead (lane_hop, drum watch)
  9 trim       creep fix if the corner reads outside 1.60..1.76
 10 drop       gripper open 6 s

Each step must print its success marker, else the run stops (AGV halted by the step's own stop).
  demo_loop.py [--from STEP] [--dry-run]"""
import sys, subprocess, time, re, argparse, json
T = '/home/sargunjit/aegis_agv/tools'
FAR = ['--xmin', '0.45', '--xmax', '4.2', '--ymin', '-0.45', '--ymax', '0.45', '--bin', '0.02', '--min-span', '0.3']
CORNER = ['--xmin', '1.25', '--xmax', '3.2', '--ymin', '0.60', '--ymax', '0.85']
GRIP_PY = r'''
import time, rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('demo_grip'); p = n.create_publisher(String, 'agv/gripper_cmd', 10)
t0 = time.monotonic()
while time.monotonic() - t0 < 1.0: rclpy.spin_once(n, timeout_sec=0.05)
p.publish(String(data='open')); t0 = time.monotonic()
while time.monotonic() - t0 < 6.0: rclpy.spin_once(n, timeout_sec=0.05)
p.publish(String(data='stop'))
for _ in range(10): rclpy.spin_once(n, timeout_sec=0.05)
print('GRIP open 6 s done')
'''
STEPS = [
    ('straight', [f'{T}/lane_hop.py', 'forward', '--stop-at', '1.12', '--coast', '0.05', *FAR, '--max-s', '30'], r'RESULT ok'),
    ('steer_left', [f'{T}/stall_turn.py', 'steer', '44'], r'STOP \(done\)'),
    ('arc', [f'{T}/stall_turn.py', 'arc', '--yaw', '89', '--coast-yaw', '4', '--min-clear', '0.03', '--steer-max', '44', '--no-prime', '--max-s', '30'], r'STOP \(yaw [+-]?\d'),
    ('steer_straight', [f'{T}/stall_turn.py', 'steer', '4'], r'STOP \(done\)'),
    ('open', ['-c', GRIP_PY], r'GRIP open'),
    ('approach', [f'{T}/smooth_approach.py', '--yes', '--grip', '--max-s', '90'], r'RESULT: gripped'),
    ('carry', [f'{T}/lane_hop.py', 'forward', '--stop-at', '0.55', '--coast', '0.05', *FAR, '--absent-ok-s', '20', '--lost-s', '4', '--must-move', '--watch-drum', '--max-s', '60'], r'RESULT ok'),
    ('return', [f'{T}/lane_hop.py', 'reverse', '--stop-at', '1.66', '--coast', '0.10', *CORNER, '--min-valid', '1.35', '--absent-ok-s', '35', '--lost-s', '3', '--must-move', '--watch-drum', '--max-s', '60'], r'RESULT ok'),
    ('trim', None, None),
    ('drop', ['-c', GRIP_PY], r'GRIP open'),
]
ap = argparse.ArgumentParser(); ap.add_argument('--from', dest='frm', default='straight'); ap.add_argument('--dry-run', action='store_true')
a = ap.parse_args()
names = [s[0] for s in STEPS]
if a.frm not in names: sys.exit(f'--from must be one of {names}')

def run(name, args, ok_re):
    print(f"\n===== {time.strftime('%H:%M:%S')} STEP {name}: {' '.join(x if len(x) < 60 else '<grip>' for x in args)}", flush=True)
    if a.dry_run: return True, ''
    p = subprocess.run([sys.executable] + args, capture_output=True, text=True, timeout=200)
    out = p.stdout + p.stderr
    tail = '\n'.join(out.strip().splitlines()[-8:])
    print(tail, flush=True)
    return bool(re.search(ok_re, out)), out

def corner_now():
    p = subprocess.run([sys.executable, f'{T}/lane_hop.py', 'forward', '--stop-at', '0', *CORNER, '--dry-run'], capture_output=True, text=True, timeout=60)
    m = re.search(r'landmark ([\d.]+) m', p.stdout)
    return float(m.group(1)) if m else None

t_start = time.monotonic()
for name, args, ok_re in STEPS[names.index(a.frm):]:
    if name == 'trim':
        if a.dry_run: print('\n===== STEP trim (measure corner, creep if outside 1.60..1.76)'); continue
        c = corner_now(); print(f"\n===== {time.strftime('%H:%M:%S')} STEP trim: corner {c}", flush=True)
        if c is None: print('STOPPED: corner not seen for the trim check — not dropping'); sys.exit(1)
        if c > 1.76:
            ok, _ = run('trim_fwd', [f'{T}/lane_hop.py', 'forward', '--stop-at', '1.66', '--coast', '0.05', *CORNER, '--watch-drum', '--max-s', '25'], r'RESULT ok')
            if not ok: print('STOPPED at trim_fwd'); sys.exit(1)
        elif c < 1.60:
            ok, _ = run('trim_rev', [f'{T}/lane_hop.py', 'reverse', '--stop-at', '1.66', '--coast', '0.08', *CORNER, '--watch-drum', '--max-s', '25'], r'RESULT ok')
            if not ok: print('STOPPED at trim_rev'); sys.exit(1)
        continue
    ok, out = run(name, args, ok_re)
    if not ok:
        print(f"\nSTOPPED at step '{name}' — AGV halted by that step. Resume after fixing with: demo_loop.py --from {name}")
        sys.exit(1)
    if name == 'arc':
        m = re.search(r'yaw\(\+left\) ([+-]?[\d.]+)', out)
        if m and float(m.group(1)) < 80:
            print(f"\nSTOPPED: arc ended at only {m.group(1)} deg — resume with demo_loop.py --from arc after checking"); sys.exit(1)
print(f"\n===== DEMO COMPLETE in {time.monotonic() - t_start:.0f} s")
