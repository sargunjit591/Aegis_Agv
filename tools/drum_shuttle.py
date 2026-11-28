#!/usr/bin/env python3
"""Drum shuttle (2026-11-09). Starts with the drum ON THE GROUND behind the AGV, gripper open.
Each round:
  1  (drum > 3.2 m: pad-reverse aimed at it to ~2.8 m) smooth_approach.py --grip: continuous reverse onto the drum, close 6 s
  2  forward METRES with the drum (drum watch)                 -> d_out (pads)
  3  reverse the same pad count with the drum (drum watch) = back to the pickup point
  4  open the gripper 6 s (drum left on the pickup point)
  5  forward d_out empty
An approach that ends OUT of tolerance is retried after a 1 m empty forward (max 2 retries).
Anything else unexpected stops the whole loop with the AGV stopped.
usage: drum_shuttle.py ROUNDS [--metres 5]"""
import sys, re, math, time, subprocess, argparse

p = argparse.ArgumentParser()
p.add_argument('rounds', type=int)
p.add_argument('--metres', type=float, default=5.0)
p.add_argument('--approach-max-s', type=float, default=90.0)
p.add_argument('--drop-here', action='store_true',
               help='drum gripped: round 1 just releases it here and drives METRES forward empty')
p.add_argument('--start-gripped-here', action='store_true',
               help='drum just gripped at the pickup point: round 1 skips the approach')
p.add_argument('--start-holding', type=float, default=None,
               help='drum already gripped after a forward carry of this many m: round 1 starts at the reverse')
p.add_argument('--max-ey', type=float, default=0.6, help='approach: refuse if the drum is this far off centre, m')
p.add_argument('--pre-if', type=float, default=3.2, help='pre-position when the drum is farther than this, m')
a = p.parse_args()
PRE_IF, PRE_TO = a.pre_if, 2.8   # pre-position when the drum is farther than PRE_IF, to ~PRE_TO
FULL_LOG = '/home/sargunjit/aegis_agv/tools/drum_shuttle_full.log'

T = '/home/sargunjit/aegis_agv/tools'
PAD = ['python3', f'{T}/pad_drive.py', '--pads', '8', '--front-ignore', '0.6']   # user rule: ignore front < 0.6 m
APPROACH = ['python3', f'{T}/smooth_approach.py', '--yes', '--grip', '--grip-s', '6.0',
            '--max-s', f'{a.approach_max_s:.0f}', '--max-ey', f'{a.max_ey:.2f}']


def log(msg):
    print(time.strftime('%H:%M:%S'), msg, flush=True)


def run(cmd, timeout=300):
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    out = r.stdout + r.stderr
    with open(FULL_LOG, 'a') as f:   # full output of every step, for post-mortems
        f.write(f'\n##### {time.strftime("%H:%M:%S")} {" ".join(cmd)}\n{out}')
    return out


class Stop(Exception):
    pass


LAST = {}


def measure_front():
    """Front-lidar wall range (pad_drive wall metric) from a pad_drive dry run, m."""
    out = run(PAD + ['forward', '0.1', '--dry-run'], 60)
    m = re.search(r'wall ([\d.]+) m', out)
    if not m:
        raise Stop(f'could not read the front range\n{out[-300:]}')
    return float(m.group(1))


def pad(direction, metres, *extra, obstacle_ok=None):
    """obstacle_ok: fraction of METRES after which an obstacle stop counts as done (None = never)."""
    out = run(PAD + [direction, f'{metres:.2f}'] + list(extra))
    m = re.search(r'STOP \((.*?)\) \| pads (\d+) = ([\d.]+) m', out)
    fe = re.search(r'WALL_END ([\d.]+)', out)
    if fe:
        LAST['front'] = float(fe.group(1))
    if not m:
        raise Stop(f'pad_drive {direction}: no result\n{out[-600:]}')
    why, dist = m.group(1), float(m.group(3))
    log(f'  {direction} {metres:.2f} m -> {dist:.2f} m ({why})')
    # forward legs may end at the obstacle stop (wall ahead) once 90 % of the way there
    ok = why == 'done' or (obstacle_ok is not None and why.startswith('obstacle') and dist >= obstacle_ok * metres)
    if not ok:
        raise Stop(f'{direction} stopped: {why} after {dist:.2f} m')
    return dist


def grip(cmd, secs):
    run(['ros2', 'topic', 'pub', '--once', '/agv/gripper_cmd', 'std_msgs/msg/String', f'{{data: {cmd}}}'], 30)
    time.sleep(secs)
    run(['ros2', 'topic', 'pub', '--once', '/agv/gripper_cmd', 'std_msgs/msg/String', '{data: stop}'], 30)
    log(f'  gripper {cmd} {secs:g} s')


def measure():
    """Drum (behind lidar m, right of centreline m) from the approach dry run."""
    for _ in range(3):
        out = run(['python3', f'{T}/smooth_approach.py', '--dry-run'], 60)
        m = re.search(r'DRUM ([\d.]+) m behind lidar, ([-+\d.]+) m right of centreline', out)
        if m:
            return float(m.group(1)), float(m.group(2))
        time.sleep(3)
    raise Stop('could not measure the drum')


def preposition():
    """Far drum: pad-reverse aimed at it to ~PRE_TO m, so the approach starts where it
    worked (3.06 m on 2026-11-09 15:27); at 4.7 m its fix walked onto another object."""
    x, y_right = measure()
    log(f'  drum {x:.2f} m behind, {y_right:+.3f} m right of centreline')
    if x <= PRE_IF:
        return
    off = math.degrees(math.atan2(y_right, x + 0.133))      # + = turn left = tail swings right
    off = max(-8.0, min(8.0, off))
    pad('reverse', x - PRE_TO, '--lead', '0.8', '--yaw-offset', f'{off:.1f}', '--stop-dist', '1.2', '--force-prime',
        obstacle_ok=0.0)   # the 1.2 m stop on the drum itself is fine
    x, y_right = measure()
    log(f'  after pre-position: drum {x:.2f} m behind, {y_right:+.3f} m right')


def approach():
    for attempt in range(3):
        preposition()
        out = run(APPROACH, a.approach_max_s + 120)
        res = re.search(r'RESULT: (.*)', out)
        res = res.group(1).strip() if res else out[-300:]
        s = re.search(r'SETTLED: (.*)', out)
        log(f'  approach: {res}' + (f' | {s.group(1)}' if s else ''))
        if res == 'gripped':
            return
        if res == 'OUT of tolerance' and attempt < 2:
            pad('forward', 1.0, '--lead', '0.25', '--force-prime', obstacle_ok=0.0)   # back off empty and try again
            continue
        raise Stop(f'approach failed: {res}\n{out[-800:]}')


try:
    if a.start_holding is None and not a.start_gripped_here and not a.drop_here:
        grip('open', 6.0)        # jaws fully open before the first approach
    for r in range(1, a.rounds + 1):
        log(f'=== ROUND {r}/{a.rounds}')
        if r == 1 and a.start_holding is not None:
            raise Stop('--start-holding needs the pickup wall distance; not supported with the lidar return')
        if r == 1 and a.drop_here:
            log('  drum gripped here: this is the drop point')
            grip('open', 6.0)
            pad('forward', a.metres, '--lead', '0.25', '--force-prime', obstacle_ok=0.0)
            log(f'=== ROUND {r} DONE')
            continue
        if not (r == 1 and a.start_gripped_here):
            approach()
        d = pad('forward', a.metres, '--lead', '0.25', '--watch-drum', '--force-prime', obstacle_ok=0.9)
        # back to the pickup point by the same pad count (user 2026-11-09 17:25: 2 pads had fallen off,
        # refitted, pads are accurate again; the lidar wall metric caught side objects and overshot)
        pad('reverse', d, '--lead', '0.05', '--watch-drum', '--rear-ignore', '0.75', '--force-prime')
        grip('open', 6.0)
        pad('forward', d, '--lead', '0.25', '--force-prime', obstacle_ok=0.0)   # empty: the wall stop is fine
        log(f'=== ROUND {r} DONE')
    log('LOOP COMPLETE')
except Stop as e:
    log(f'LOOP STOPPED: {e}')
    sys.exit(1)
except KeyboardInterrupt:
    log('LOOP INTERRUPTED')
    sys.exit(1)
