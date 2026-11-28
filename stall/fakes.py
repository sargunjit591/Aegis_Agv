"""Fakes for the mission engine: FakeClock, FakeIO, FakeRunner.

Importable (tests and the supervisor's --mock mode). No ROS. FakeIO and
FakeRunner share one event log (io.log) so tests can check ordering, e.g.
that estop(True) comes before runner stop.

FakeIO keeps a tiny "world": gripper state, IMU yaw, whether the AGV is at
Home (which camera lines it sees), and scripted obstructions. FakeRunner
plays canned tool outputs (stall/tests/data/*.txt) per step, releasing the
lines over the step's duration on the fake clock, and updates the world on
success (grab -> gripped, arc_out/arc_in -> yaw, at_home).
"""
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional

import numpy as np

from stall.steps import parse_drum_dry_run, parse_tape_lines

DATA_DIR = Path(__file__).parent / 'tests' / 'data'


def canned(name: str) -> str:
    return (DATA_DIR / name).read_text()


class FakeClock:
    """Callable clock; sleep() advances it (tests run instantly)."""

    def __init__(self, t: float = 1000.0):
        self.t = t

    def __call__(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        self.t += max(0.0, dt)


class FakeIO:
    def __init__(self, clock: Callable[[], float], lane: float = 0.0, yaw: Optional[float] = None,
                 at_home: bool = True, gripped: bool = False):
        self.clock = clock
        self.log: list = []
        self.lane = lane
        self.yaw = lane + 90.0 if yaw is None else yaw
        self.at_home = at_home
        self.gripped = gripped
        self.status_d = {'estopped': False, 'steer_fault': None, 'steer_angle_deg': 4.0,
                         'drive_v_reverse': 1.28, 'drive_v_forward': 1.6, 'grip': 'stop', 'brake': 'auto'}
        self.health = {k: True for k in ('status', 'imu', 'scan', 'scan_rear', 'oak')}
        self.imu_ok = True
        self.estop_stuck = False   # estop(False) does not clear status estopped
        self.grip_works = True     # status 'grip' follows commands
        self.arc_err = {'arc_out': 0.0, 'arc_in': 0.0}   # final yaw error after each arc
        self.front_block: Callable[[float], bool] = lambda t: False
        self.rear_block: Callable[[float], bool] = lambda t: False
        self.person: Callable[[float], bool] = lambda t: False
        self.oak_none = False
        self.lines_queue: list = []   # camera_lines() results popped first
        self.west_lines = parse_tape_lines(canned('tape_line_west_centred.txt'))
        self.home_lines = parse_tape_lines(canned('tape_line_home.txt'))
        self.on_gripper: Optional[Callable[[str], None]] = None
        self.on_front_scan: Optional[Callable[[], None]] = None

    def _rec(self, *ev):
        self.log.append(ev)

    # --- commands -------------------------------------------------------
    def estop(self, on: bool) -> None:
        self._rec('estop', bool(on))
        if on or not self.estop_stuck:
            self.status_d['estopped'] = bool(on)

    def gripper(self, cmd: str) -> None:
        self._rec('gripper', cmd)
        if self.grip_works:
            self.status_d['grip'] = cmd
        if cmd == 'close':
            self.gripped = True
        elif cmd == 'open':
            self.gripped = False
        if self.on_gripper:
            self.on_gripper(cmd)

    def brake(self, cmd: str) -> None:
        self._rec('brake', cmd)
        self.status_d['brake'] = cmd

    def set_reverse_volts(self, v: float) -> None:
        self._rec('reverse_volts', v)
        self.status_d['drive_v_reverse'] = v

    def set_forward_volts(self, v: float) -> None:
        self._rec('forward_volts', v)
        self.status_d['drive_v_forward'] = v

    # --- readings -------------------------------------------------------
    def status(self) -> dict:
        return dict(self.status_d)

    def imu_yaw(self) -> Optional[float]:
        return self.yaw

    def imu_state(self) -> dict:
        return {'ok': self.imu_ok, 'yaw_deg': self.yaw, 'yaw_rate_dps': 0.0}

    def health_snapshot(self) -> dict:
        return dict(self.health)

    def step_health_snapshot(self) -> dict:
        return dict(self.health)

    def front_scan(self):
        """(angles_deg, ranges) in the AGV frame (0 = ahead)."""
        if self.on_front_scan:
            self.on_front_scan()
        a, r = [], []
        if self.front_block(self.clock()):
            a, r = [0.0] * 10, [0.7] * 10
        return np.array(a, dtype=float), np.array(r, dtype=float)

    def rear_scan(self):
        """(xs, ys): x = metres behind the AGV, y lateral."""
        n = 165 if self.gripped else 6
        xs, ys = [0.15] * n, [0.0] * n
        if self.rear_block(self.clock()):
            xs += [0.4] * 10   # 51 deg off the axis: outside the drum cone
            ys += [0.5] * 10
        return np.array(xs, dtype=float), np.array(ys, dtype=float)

    def oak_frame(self):
        return None if self.oak_none else np.zeros((1280, 720, 3), np.uint8)

    def camera_lines(self) -> list:
        if self.lines_queue:
            return self.lines_queue.pop(0)
        return list(self.home_lines if self.at_home else self.west_lines)

    def drum_dry_run(self):
        return parse_drum_dry_run(canned('smooth_dry_run.txt'))


def fake_person_check(io: FakeIO) -> Callable:
    return lambda frame: io.person(io.clock())


@dataclass
class Res:
    text: str            # tool output (or a canned file name ending in .txt)
    duration: float = 1.0


DEFAULT_OUT = {
    'steer_left': 'stall_turn_steer.txt', 'steer_straight': 'stall_turn_steer.txt',
    'arc_out': 'stall_turn_arc.txt', 'arc_in': 'stall_turn_revarc.txt',
    'grab': 'smooth_gripped.txt', 'grab_dry': 'smooth_dry_run.txt',
    'carry': 'lane_hop_ok.txt', 'fwd_empty': 'lane_hop_ok.txt', 'park_creep': 'lane_hop_ok.txt',
    'return': 'oak_hop_ok.txt', 'return_empty': 'oak_hop_ok.txt', 'backup': 'oak_hop_ok.txt',
    'jog_south': 'oak_hop_ok.txt', 'jog_north': 'oak_hop_ok.txt',
}


def step_of(argv: list, lane: Optional[float] = None) -> str:
    """Identify the step from a TOOL_STEPS argv."""
    tool, rest = argv[0], argv[1:]

    def val(flag):
        return rest[rest.index(flag) + 1] if flag in rest else None

    if tool == 'stall_turn.py':
        if rest[0] == 'steer':
            return 'steer_left' if float(rest[1]) > 20 else 'steer_straight'
        return 'arc_out' if rest[0] == 'arc' else 'arc_in'
    if tool == 'smooth_approach.py':
        return 'grab_dry' if '--dry-run' in rest else 'grab'
    if tool == 'lane_hop.py':
        if '--watch-drum' in rest:
            return 'carry'
        return 'park_creep' if val('--stop-at') == '0.5' else 'fwd_empty'
    if tool == 'oak_hop.py':
        if '--watch-drum' in rest:
            return 'return'
        if val('--max-m') == '0.3':
            return 'backup'
        if val('--max-m') == '1.0':
            if lane is None:
                return 'jog'
            return 'jog_south' if float(val('--hold-yaw')) > lane else 'jog_north'
        return 'return_empty'
    return 'unknown'


class FakeRunner:
    """Same interface as stall.runner.StepRunner: start/poll/stop/running."""

    def __init__(self, io: FakeIO, on_line: Optional[Callable[[str], None]] = None):
        self.io = io
        self.clock = io.clock
        self.on_line = on_line
        self.script: dict = {}         # step -> list of Res / str, consumed in order
        self.starts: list = []         # (step, argv)
        self.timeouts: list = []       # timeout passed to each start
        self.on_poll: Optional[Callable[[str, float], None]] = None
        self._step = None
        self._lines: list = []
        self._t0 = 0.0
        self._dur = 1.0
        self._stopped = False
        self._done = True
        self._sent = 0
        self._final = ''
        self._mu = threading.RLock()   # abort stops from a background thread

    @property
    def running(self) -> bool:
        return not self._done

    def _next(self, step):
        q = self.script.get(step)
        r = q.pop(0) if q else None
        if r is None:
            r = Res(DEFAULT_OUT.get(step, 'stall_turn_steer.txt'))
        if isinstance(r, str):
            r = Res(r)
        text = canned(r.text) if r.text.endswith('.txt') and '\n' not in r.text else r.text
        return text, r.duration

    def start(self, argv, timeout: float) -> None:
        if self.running:
            raise RuntimeError('a step is already running')
        step = step_of(list(argv), self.io.lane)
        text, dur = self._next(step)
        self._step, self._lines, self._dur = step, text.splitlines(), dur
        self._t0, self._stopped, self._done, self._sent = self.clock(), False, False, 0
        self.starts.append((step, list(argv)))
        self.timeouts.append(timeout)
        self.io.log.append(('start', step, self.clock()))

    def _released(self) -> list:
        el = self.clock() - self._t0
        n = len(self._lines) if el >= self._dur else int(len(self._lines) * el / self._dur)
        out = self._lines[:n]
        while self._sent < n:
            if self.on_line:
                self.on_line(self._lines[self._sent])
            self._sent += 1
        return out

    def poll(self):
        if self._done:
            return True, self._final, -2 if self._stopped else 0
        if self.on_poll:
            self.on_poll(self._step, self.clock() - self._t0)
        with self._mu:
            return self._poll_locked()

    def _poll_locked(self):
        if self._done:   # stopped (hook or another thread)
            return True, self._final, -2
        lines = self._released()
        if self.clock() - self._t0 >= self._dur:
            self._done = True
            self._final = '\n'.join(lines) + '\n'
            self.io.log.append(('done', self._step, self.clock()))
            self._world(self._step, self._final)
            return True, self._final, 0
        return False, '\n'.join(lines) + ('\n' if lines else ''), None

    def stop(self, grace: float = 3.0) -> None:
        with self._mu:
            self._stop_locked()

    def _stop_locked(self) -> None:
        if self._done:
            return
        lines = self._released()
        self._done, self._stopped = True, True
        self._final = '\n'.join(lines) + '\nSTOP (interrupted)\n'
        self.io.log.append(('stop', self._step, self.clock()))

    def _world(self, step, out):
        io = self.io
        if step == 'grab' and 'RESULT: gripped' in out:
            io.gripped = True
        elif step == 'arc_out' and 'reached' in out:
            io.yaw, io.at_home = io.lane + io.arc_err.get('arc_out', 0.0), False
        elif step == 'arc_in' and 'reached' in out:
            io.yaw, io.at_home = io.lane + 90.0 + io.arc_err.get('arc_in', 0.0), True
