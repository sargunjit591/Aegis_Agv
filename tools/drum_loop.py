#!/usr/bin/env python3
"""Drum shuttle loop (2026-11-06). Starts with the drum GRIPPED.
Each round:
  1  reverse METRES with the drum (drum watch), open the gripper 4 s
  2  forward the same pad distance (empty)
  3  measure the drum, pad-reverse aimed at it to ~APPROACH m, pickup script grips it
  4  forward METRES with the drum (drum watch)
After the last round: reverse METRES with the drum and drop it.
Stops the whole loop on the first unexpected result.
usage: drum_loop.py ROUNDS [--metres 5]"""
import sys, re, math, time, subprocess, argparse

p = argparse.ArgumentParser()
p.add_argument('rounds', type=int)
p.add_argument('--metres', type=float, default=5.0)
p.add_argument('--start-with-grab', action='store_true', help='drum is on the ground: round 1 starts at the approach')
p.add_argument('--start-at-drop', type=float, default=None, help='already at the drop point: round 1 opens, then forward this many m')
p.add_argument('--no-final-drop', action='store_true', help='end holding the drum after the last forward carry')
p.add_argument('--approach', type=float, default=1.9, help='drum centre distance to hand over to the pickup, m')
a = p.parse_args()

T = '/home/sargunjit/aegis_agv/tools'
U = '/home/sargunjit/aegis_agv/ubuntu_ros2'
PAD = ['python3', f'{T}/pad_drive.py', '--front-ignore', '0.6']  # user 2026-11-09: ignore front returns < 0.4 m
PICK = ['python3', f'{U}/agv_drum_pickup.py', '--grip-back', '0.362', '--grip-left', '-0.006',
        '--tol-x', '0.01', '--grip-s', '6.0', '--forward', '0', '--front-ignore', '0.6', '--side-clear', '0.45', '--rate-check-s', '1.5']  # user OK 2026-11-06: steering slow to start (option B)


def log(msg):
    print(time.strftime('%H:%M:%S'), msg, flush=True)


def run(cmd, timeout=300):
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    return r.stdout + r.stderr


class Stop(Exception):
    pass


def pad(direction, metres, *extra):
    out = run(PAD + [direction, f'{metres:.2f}', '--pads', '8'] + list(extra))
    m = re.search(r'STOP \((.*?)\) \| pads (\d+) = ([\d.]+) m', out)
    if not m:
        raise Stop(f'pad_drive {direction}: no result\n{out[-600:]}')
    why, dist = m.group(1), float(m.group(3))
    log(f'  {direction} {metres:.2f} m -> {dist:.2f} m ({why})')
    ok = why == 'done' or (direction == 'forward' and why.startswith('obstacle') and dist >= 0.8 * metres)
    if not ok:
        raise Stop(f'{direction} stopped: {why} after {dist:.2f} m')
    return dist


def grip(cmd, secs=4.0):
    out = run(['ros2', 'topic', 'pub', '--once', '/agv/gripper_cmd', 'std_msgs/msg/String', f'{{data: {cmd}}}'], 30)
    time.sleep(secs)
    run(['ros2', 'topic', 'pub', '--once', '/agv/gripper_cmd', 'std_msgs/msg/String', '{data: stop}'], 30)
    log(f'  gripper {cmd} {secs:g} s')


def measure():
    for _ in range(3):
        out = run(PICK + ['--dry-run'], 60)
        m = re.search(r'DRUM ([\d.]+) m behind the rear lidar, ([-+\d.]+) m right of it = ([-+\d.]+) m right of the AGV', out)
        if m:
            return float(m.group(1)), float(m.group(3))
        time.sleep(3)
    raise Stop('could not measure the drum')


def pickup():
    for attempt in range(4):
        out = run(PICK + ['--yes'], 400)
        res = re.search(r'RESULT: (.*)', out)
        res = res.group(1) if res else out[-300:]
        g = re.search(r'gripped: drum ([\d.]+) m behind, ([-+\d.]+) m right', out)
        log(f'  pickup: {res}' + (f' | gripped at {g.group(1)} m' if g else ''))
        if res.startswith('DONE'):
            return
        if 'would miss the jaws' in res:
            pad('forward', 1.0, '--lead', '0.25')
            continue
        if 'unsteady' in res:
            time.sleep(4)
            continue
        raise Stop(f'pickup failed: {res}')
    raise Stop('pickup: out of retries')


def carry_back_and_drop():
    d = pad('reverse', a.metres, '--lead', '0.35', '--watch-drum', '--rear-ignore', '0.75')
    grip('open')
    return d


try:
    for r in range(1, a.rounds + 1):
        log(f'=== ROUND {r}/{a.rounds}')
        if r == 1 and a.start_at_drop is not None:
            grip('open')
            pad('forward', a.start_at_drop, '--lead', '0.25', '--swerve')
        elif r == 1 and a.start_with_grab:
            grip('open', 6.0)                 # make sure the jaws are fully open before the approach
        else:
            d = carry_back_and_drop()
            pad('forward', d, '--lead', '0.25', '--swerve')
        x, y_right = measure()
        log(f'  drum {x:.2f} m behind, {y_right:+.3f} m right of centreline')
        back = x - a.approach
        if back > 0.3:
            off = math.degrees(math.atan2(y_right - 0.006, x + 0.133))   # grip line is 6 mm right; turn left (+) toward a drum on the right
            off = max(-8.0, min(8.0, off))
            pad('reverse', back, '--lead', '0.8', '--yaw-offset', f'{off:.1f}', '--stop-dist', '1.2')
        pickup()
        pad('forward', a.metres, '--lead', '0.25', '--watch-drum', '--swerve')
    if a.no_final_drop:
        log('=== FINAL: holding the drum (no drop)')
    else:
        log('=== FINAL: back and drop')
        carry_back_and_drop()
    log('LOOP COMPLETE')
except Stop as e:
    log(f'LOOP STOPPED: {e}')
    sys.exit(1)
