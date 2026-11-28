"""Step table (exact tool commands) and tool-output parsing for the stall supervisor.

Pure Python, no ROS.  Argv elements start with the tool file name; the runner executes
`python3 <argv...>` with cwd = TOOLS_DIR.
"""
import re
from dataclasses import dataclass, field
from typing import Callable, Literal

TOOLS_DIR = '/home/sargunjit/aegis_agv/tools'
KICK_CAP = 1.45
STEER_TOL_DEG = 4.0
STEER_TARGET = {'steer_left': 44.0, 'steer_straight': 4.0}
INTERNAL_STEPS = {'grip_open', 'grip_close', 'centre_check', 'home_check', 'preflight_reverse_volts'}
INTERNAL_TIMEOUT_S = 12.0
STEER_TIMEOUT_S = 30.0


@dataclass
class StepCtx:
    lane: float
    imu: float
    resumed: bool = False
    kick_extra: float = 0.0


def _g(x: float) -> str:
    s = f'{x:.1f}'.rstrip('0').rstrip('.')
    return '0' if s in ('-0', '') else s


def _kick(base: float, ctx: StepCtx) -> str:
    return f'{min(base + ctx.kick_extra, KICK_CAP):.2f}'


def _lane_leg(argv: list[str], ctx: StepCtx) -> list[str]:
    """On resume (restart of a leg already moving): no --must-move; lane_hop legs get a short
    absent-ok (oak_hop legs keep the tool's own default)."""
    if not ctx.resumed:
        return argv
    out, skip = [], False
    for a in argv:
        if skip:
            skip = False
            continue
        if a == '--must-move':
            continue
        if a == '--absent-ok-s':
            skip = True
            continue
        out.append(a)
    return out + ['--absent-ok-s', '15'] if argv[0] == 'lane_hop.py' else out


def _carry(ctx: StepCtx, watch: bool) -> list[str]:
    a = ['lane_hop.py', 'forward', '--stop-at', '0.55', '--coast', '0.05', '--xmin', '0.45', '--xmax', '4.2',
         '--ymin', '-0.45', '--ymax', '0.45', '--bin', '0.02', '--min-span', '0.3', '--must-move',
         '--absent-ok-s', '15', '--lost-s', '4', '--max-s', '40', '--hold-yaw', _g(ctx.lane),
         '--max-yaw', '12', '--clip', '8']
    if watch:
        a.append('--watch-drum')
    return _lane_leg(a, ctx)


def _return(ctx: StepCtx, watch: bool) -> list[str]:
    a = ['oak_hop.py', '--hold-yaw', _g(ctx.lane), '--max-yaw', '12', '--clip', '8',
         '--kick-v', _kick(1.31, ctx), '--hold-v', '1.28', '--rest-v', '1.28']
    if watch:
        a.append('--watch-drum')
    return _lane_leg(a, ctx)


def _jog(ctx: StepCtx, off: float) -> list[str]:
    return ['oak_hop.py', '--hold-yaw', _g(ctx.lane + off), '--max-yaw', '25', '--clip', '15',
            '--max-m', '1.0', '--absent-ok-s', '60', '--max-s', '20', '--kick-v', _kick(1.31, ctx),
            '--hold-v', '1.28', '--rest-v', '1.28']


TOOL_STEPS: dict[str, Callable[[StepCtx], list[str]]] = {
    'steer_left': lambda c: ['stall_turn.py', 'steer', '44'],
    'steer_straight': lambda c: ['stall_turn.py', 'steer', '4'],
    'arc_out': lambda c: ['stall_turn.py', 'arc', '--yaw', f'{c.imu - c.lane:.1f}', '--coast-yaw', '5',
                          '--min-clear', '0.03', '--steer-max', '44', '--max-s', '30'],
    'arc_in': lambda c: ['stall_turn.py', 'revarc', '--yaw', f'{c.lane + 90 - c.imu:.1f}', '--coast-yaw', '12',
                         '--min-clear', '0.03', '--steer-max', '44', '--lin', '0.5', '--max-s', '30'],
    'grab': lambda c: ['smooth_approach.py', '--yes', '--grip', '--max-s', '90', '--max-ey', '1.4',
                       '--kick-v', _kick(1.31, c), '--hold-v', '1.28', '--rev-default-v', '1.28'],
    'grab_dry': lambda c: ['smooth_approach.py', '--dry-run', '--max-ey', '1.4'],
    'carry': lambda c: _carry(c, True),
    'fwd_empty': lambda c: _carry(c, False),
    'return': lambda c: _return(c, True),
    'return_empty': lambda c: _return(c, False),
    'park_creep': lambda c: _lane_leg(
        ['lane_hop.py', 'forward', '--stop-at', '0.5', '--coast', '0.08', '--xmin', '0.45', '--xmax', '4.2',
         '--ymin', '-0.45', '--ymax', '0.45', '--bin', '0.02', '--min-span', '0.3', '--must-move',
         '--lost-s', '1.0', '--max-s', '25', '--hold-yaw', _g(c.lane), '--max-yaw', '10', '--clip', '8'], c),
    'backup': lambda c: ['oak_hop.py', '--max-m', '0.3', '--kick-v', _kick(1.28, c), '--hold-v', '1.28',
                         '--rest-v', '1.28', '--absent-ok-s', '60', '--max-s', '10', '--hold-yaw', _g(c.lane),
                         '--max-yaw', '12', '--clip', '8'],
    'jog_south': lambda c: _jog(c, 14),
    'jog_north': lambda c: _jog(c, -14),
}

# --max-s of each tool step (tool default where the command does not give one)
_MAX_S = {'arc_out': 30, 'arc_in': 30, 'grab': 90, 'grab_dry': 10, 'carry': 40, 'fwd_empty': 40,
          'return': 60, 'return_empty': 60, 'park_creep': 25, 'backup': 10, 'jog_south': 20, 'jog_north': 20}


def step_timeout(step: str) -> float:
    if step in INTERNAL_STEPS:
        return INTERNAL_TIMEOUT_S
    if step in STEER_TARGET:
        return STEER_TIMEOUT_S
    return _MAX_S[step] + 20.0


@dataclass
class StepResult:
    ok: bool
    reason: str
    data: dict = field(default_factory=dict)


_NUM = r'([+-]?\d+(?:\.\d+)?)'
_PAD_OK_STEPS = {'backup', 'jog_south', 'jog_north'}


def _last_float(pattern: str, text: str):
    m = re.findall(pattern, text)
    return float(m[-1]) if m else None


def _lines(output: str) -> list[str]:
    return [ln.strip() for ln in output.splitlines()]


def parse_result(step: str, output: str, exit_code: int | None) -> StepResult:
    lines = _lines(output)
    data: dict = {}
    v = _last_float(r'yaw\(\+left\)\s*' + _NUM, output)
    if v is not None:
        data['final_yaw_left'] = v
    v = _last_float(r'landmark now\s*' + _NUM + r'\s*m', output)
    if v is not None:
        data['landmark'] = v

    if step.startswith('steer_') or step in ('arc_out', 'arc_in'):
        stops = [ln for ln in lines if ln.startswith('STOP (')]
        if not stops:
            return StepResult(False, 'no result', data)
        s = stops[-1]
        w = re.search(r'wheel\s*' + _NUM, s)
        if w:
            data['wheel'] = float(w.group(1))
        if step.startswith('steer_'):
            if s.startswith('STOP (done)'):
                return StepResult(True, 'done', data)
            if 'steer timeout' in s:
                tgt = STEER_TARGET[step]
                if 'wheel' in data and abs(data['wheel'] - tgt) <= STEER_TOL_DEG:
                    return StepResult(True, 'steer timeout but wheel within tolerance', data)
                return StepResult(False, 'steer timeout', data)
            return StepResult(False, s, data)
        if 'reached' in s:
            return StepResult(True, s, data)
        return StepResult(False, s, data)

    if step == 'grab':
        res = [ln for ln in lines if ln.startswith('RESULT')]
        if not res:
            return StepResult(False, 'no result', data)
        r = res[-1]
        if re.match(r'RESULT:?\s*gripped', r):
            data['gripped'] = True
            return StepResult(True, 'gripped', data)
        data['gripped'] = False
        m = re.match(r'RESULT:?\s*HALT:\s*(.*)', r)
        if m:
            data['halt'] = m.group(1).strip()
            return StepResult(False, 'HALT: ' + data['halt'], data)
        return StepResult(False, r, data)

    if step == 'grab_dry':
        if parse_drum_dry_run(output) is None:
            return StepResult(False, 'no result', data)
        return StepResult(True, 'dry run', data)

    res = [ln for ln in lines if re.match(r'RESULT\b', ln)]
    if not res:
        return StepResult(False, 'no result', data)
    r = res[-1]
    if re.match(r'RESULT:?\s*ok\b', r):
        return StepResult(True, 'ok', data)
    m = re.match(r'RESULT:?\s*fail:?\s*(.*)', r)
    reason = m.group(1).strip() if m else r
    if step in _PAD_OK_STEPS and reason.startswith('pad backstop'):
        return StepResult(True, reason, data)
    return StepResult(False, reason, data)


def classify_failure(step: str, r: StepResult) -> Literal['retry_landmark', 'retry_stall', 'grab_at_depth', 'fatal']:
    text = r.reason
    if 'landmark lost' in text:
        return 'fatal'
    if 'landmark never seen' in text:
        return 'retry_landmark'
    if step == 'grab' and 'HALT: wheel angle' in text:
        return 'grab_at_depth'
    if any(k in text for k in ('no motion', 'stalled', 'kick')):
        return 'retry_stall'
    return 'fatal'


def parse_drum_dry_run(output: str) -> dict | None:
    """From a smooth_approach line 'rem -0.009 m, ey -6 mm' -> {'rem': m, 'ey': m}."""
    m = None
    for m in re.finditer(r'rem\s*' + _NUM + r'\s*m,\s*ey\s*' + _NUM + r'\s*mm', output):
        pass
    if m is None:
        return None
    return {'rem': float(m.group(1)), 'ey': float(m.group(2)) / 1000.0}


def parse_tape_lines(output: str) -> list[dict]:
    pat = re.compile(r'line:\s*(\d+)\s*px,\s*dir\s*' + _NUM + r'\s*deg vs forward,\s*perp dist\s*' + _NUM +
                     r'\s*m,\s*x\s*' + _NUM + r'\.\.' + _NUM + r',\s*y\s*' + _NUM + r'\.\.' + _NUM)
    out = []
    for m in pat.finditer(output):
        n, d, dist, x0, x1, y0, y1 = m.groups()
        out.append({'n': int(n), 'dir': float(d), 'dist': float(dist), 'x0': float(x0), 'x1': float(x1),
                    'y0': float(y0), 'y1': float(y1)})
    return out
