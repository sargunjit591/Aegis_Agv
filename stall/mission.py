"""Mission engine: the stall-demo state machine (spec sections 6-10).

Pure Python; all hardware goes through an injected `io` object and an
injected step runner, so it runs against fakes (stall/fakes.py).

Threads:
  * the mission thread runs `run_forever()` and executes queued missions;
  * any thread may call the request_* methods.  `request_abort()` acts on the
    calling thread at once (mark aborted + ABORTED, then estop) and returns; the
    step process is stopped on a background thread and again by the mission
    thread as it unwinds (which also re-asserts the estop).

One `threading.Lock` (self._lock) guards the state.  The lock is never held
while calling io or the runner, so an abort can never queue behind a step.
`_run_lock` makes "check the abort flag, then act" atomic for runner.start,
estop(False) and gripper(cmd) against abort's estop(True).

io interface (all non-blocking unless noted):
  estop(on), gripper(cmd), brake(cmd), set_reverse_volts(v), set_forward_volts(v),
  status() -> dict (bridge /agv/status), imu_yaw() -> float | None,
  imu_state() -> {'ok', 'yaw_deg', 'yaw_rate_dps'}  (for preflight),
  health_snapshot() -> {source: fresh} (preflight limits, 0.5 s),
  step_health_snapshot() -> {source: fresh} (while a step runs, 1.5 s),
  front_scan() -> (angles_deg, ranges) AGV frame, rear_scan() -> (xs, ys) AGV rear frame,
  oak_frame() -> upright BGR ndarray | None, camera_lines() -> list[dict] (tape_line, blocking),
  drum_dry_run() -> {'rem', 'ey'} | None (unused here: the mission runs grab_dry via the runner).
runner_factory(on_line) -> object with start(argv, timeout), poll() -> (done, out, code),
  stop(), running (stall.runner.StepRunner, or stall.fakes.FakeRunner).
"""
import logging
import queue
import re
import threading
import time
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from typing import Callable, Optional

from stall import intrusion
from stall.health import NEED_GRIPPED, NEED_NOT_GRIPPED, REVERSE_STEPS, drum_points, preflight
from stall.planner import allowed_actions, effect_on_start, effect_on_success, plan_home, plan_loop
from stall.state import StallState, _wrap180, boot_restore, load_state, save_state
from stall.steps import TOOL_STEPS, StepCtx, classify_failure, parse_drum_dry_run, parse_result, step_timeout

log = logging.getLogger('stall.mission')

FWD_V = 1.6
REV_V = 1.28
POLL_S = 0.1
GRIP_S = 6.0
GRIP_SEEN_S = 1.0
ESTOP_RELEASE_S = 2.0
VISITOR_WAIT_S = 30.0
VISITOR_CLEAR_S = 3.0
MAX_WAITS = 5
PERSON_PERIOD_S = 0.3
KICK_RETRY_V = 0.02
RUNNER_TIMEOUT_EXTRA_S = 5.0
ARC_WINDOW = {'arc_out': 12.0, 'arc_in': 8.0}
CROSSWISE_DEG = 80.0          # |dir| >= this = tape across the lane
HOME_SQUARE_DEG = 82.0        # spec 7: home tape within +-8 deg of square
HOME_DIST = (1.2, 1.6)
CENTRE_MIN_DIST = 0.6
CENTRE_CORNER = 0.64
GRAB_DEPTH_REM = 0.03
GRAB_DEPTH_EY = 0.03
HOME_IMU_DRIFT_DEG = 8.0      # mission start at Home: IMU vs the anchored home heading
DEFAULT_FRONT_MASK = [0.6] * 360   # = the user's blanket 0.6 m front ignore until a mask is calibrated

FWD_LEGS = {'carry', 'fwd_empty', 'park_creep'}
LANE_LEGS = {'carry', 'fwd_empty', 'return', 'return_empty', 'park_creep'}   # restart with resumed=True
ARCS = {'arc_out', 'arc_in'}
MOVING = LANE_LEGS | {'backup', 'jog_south', 'jog_north'}   # interrupted -> pose LANE
STOP_AT = {'carry': 0.55, 'fwd_empty': 0.55, 'park_creep': 0.5}

MESSAGES = {
    'busy': "The AGV is busy with a mission. Wait for it to finish, or press Abort.",
    'bad_loop': "Choose a loop count from 1 to 5.",
    'needs_ack': "The AGV has an error. Staff: acknowledge it with the PIN first.",
    'in_manual': "Staff are using Manual control. Leave Manual first.",
    'already_parking': "The AGV is already going home.",
    'park_requested': "The AGV will stop this move and go home.",
    'at_home': "The AGV is already parked at Home.",
    'loop_started': "Starting the loop.",
    'park_started': "Going home.",
    'pose_unknown': "The AGV's position is unknown. Staff: put the AGV at Home, then confirm in Manual.",
    'drum_unknown': "The drum state is unknown. Staff: set the drum state in Manual.",
    'aborted': "Stopped. Press Park to send it home.",
    'aborted_loop': "Stopped. Press Loop to start again.",
    'aborted_unknown': "Staff: open Manual, put the AGV at Home and confirm.",
    'aborted_drum': "Stopped. Staff: set the drum state in Manual.",
    'imu_drift': "The AGV's heading has drifted. Staff: check the AGV is parked straight at Home, "
                 "then confirm in Manual.",
    'ready': "Ready.",
    'parked': "Parked at Home. Ready.",
    'manual': "Staff are using Manual control.",
    'visitor': "Someone is in the AGV's path. Staff: clear the stall, then press Park.",
    'waiting': "Waiting for the path to clear — try {n} of 5",
    'no_drum': "The AGV cannot see the drum. Staff: put the drum back at the pickup spot, then press Park.",
    'grab_failed': "The AGV could not pick up the drum. Staff: put the drum back at the pickup spot, "
                   "then press Park.",
    'home_check': "The AGV did not park correctly. Staff: put the AGV at Home, then confirm in Manual.",
    'centre': "The AGV could not centre itself in the lane. Staff: put the AGV at Home, then confirm in Manual.",
    'estop_stuck': "The emergency stop did not release. Staff: check the E-stop and the motor bridge, "
                   "then press Park.",
    'gripper': "The gripper did not respond. Staff: check the gripper, then press Park.",
    'landmark_lost': "The AGV lost sight of the floor tape. Staff: check where the AGV is, then press Park.",
    'tape_not_found': "The AGV could not find the floor tape. Staff: check the tape and the front camera, "
                      "then press Park.",
    'no_motion': "The AGV did not move when asked. Staff: check the wheels and the battery, then press Park.",
    'arc_window': "The AGV's turn ended at the wrong angle. Staff: check the AGV, then press Park.",
    'timeout': "The AGV took too long {what}. Staff: check the AGV, then press Park.",
    'step_failed': "The AGV stopped while {what} ({why}). Staff: check the AGV and the stall, then press Park.",
    'not_ready': "The AGV is not ready to move. {problems}",
    'not_ready_tail': " Staff: fix this, then press Park.",
    'imu': "The AGV's IMU is not giving a heading. Staff: check the IMU, then press Park.",
    'internal': "The supervisor hit an unexpected problem. Staff: put the AGV at Home, then confirm in Manual.",
}

HEALTH_MSG = {
    'status': "The AGV's motor controller stopped sending status. Staff: check the motor bridge, then press Park.",
    'imu': "The IMU stopped sending data. Staff: check the IMU cable, then press Park.",
    'scan': "The front lidar stopped sending data. Staff: check the front lidar cable, then press Park.",
    'scan_rear': "The rear lidar stopped sending data. Staff: check the rear lidar cable, then press Park.",
    'oak': "The rear camera stopped sending pictures. Staff: check the rear camera cable, then press Park.",
}

STEP_TEXT = {
    'steer_left': "turning the wheel left",
    'steer_straight': "straightening the wheel",
    'arc_out': "turning out of the parking spot into the lane",
    'arc_in': "turning into the parking spot",
    'grab_dry': "looking for the drum",
    'grab': "picking up the drum",
    'carry': "carrying the drum to the far end",
    'return': "bringing the drum back",
    'return_empty': "driving back to the pickup end",
    'grip_open': "putting the drum down",
    'grip_close': "closing the gripper on the drum",
    'fwd_empty': "driving to the far end",
    'centre_check': "checking it is centred in the lane",
    'park_creep': "moving up to the parking spot",
    'backup': "backing up a little to see the tape",
    'jog_south': "moving over to centre in the lane",
    'jog_north': "moving over to centre in the lane",
    'home_check': "checking it is parked correctly",
}

_LANDMARK = re.compile(r'\blandmark\s+([+-]?\d+(?:\.\d+)?)\s*m\b')


class _Aborted(Exception):
    pass


class _Replan(Exception):
    pass


class _Fail(Exception):
    def __init__(self, msg: str):
        super().__init__(msg)
        self.msg = msg


@dataclass
class _Token:
    abort: threading.Event = field(default_factory=threading.Event)
    park: threading.Event = field(default_factory=threading.Event)


@dataclass
class _Job:
    kind: str             # 'loop' | 'park' | 'abort' | 'shutdown'
    x: int = 0
    token: Optional[_Token] = None
    from_aborted: bool = False


class Mission:
    def __init__(self, io, runner_factory: Callable, store_path, clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep, *, initial: Optional[StallState] = None,
                 front_mask: Optional[list] = None, person_check: Optional[Callable] = None):
        self._io = io
        self._path = Path(store_path)
        self._clock = clock
        self._sleep = sleep
        self._mask = list(front_mask) if front_mask is not None else list(DEFAULT_FRONT_MASK)
        self._person_check = person_check
        self._lock = threading.Lock()          # guards self._st (and the fields below it)
        # check-then-act guard: the mission thread holds it while it checks the abort flag and
        # then starts a step / releases the estop / moves the gripper; abort publishes its
        # estop under it, so an abort can never be undone by an action that already passed
        # its check.  Held only for one publish or Popen, never during a step.  Re-entrant
        # because io/runner hooks (tests, --mock) may call request_abort from inside.
        self._run_lock = threading.RLock()
        self._q: 'queue.Queue[_Job]' = queue.Queue()
        self._runner = runner_factory(lambda line: None)
        self._st = initial if initial is not None else boot_restore(load_state(self._path), io.imu_yaw())
        self._latest: Optional[_Token] = None  # token of the newest accepted mission
        self._tok: Optional[_Token] = None     # token of the mission being executed
        self._waiting = False
        self._pending_regrip = ''               # interrupted grip_open/close: repeat at next start
        self._park_ok = False                   # park pre-emption honoured only inside the step loop
        self._end_tape: Optional[float] = None
        self._person_t = -1e9
        self._person_v = False
        self.plans: list = []      # (state snapshot, plan) each time a plan is made (this mission)
        self.step_log: list = []   # plan steps in the order they began (this mission)
        with self._lock:
            self._persist()

    # ------------------------------------------------------------------ state
    def _persist(self) -> None:
        """Caller holds self._lock."""
        self._st.updated = time.time()
        try:
            save_state(self._st, self._path)
        except Exception:
            log.exception('saving state failed')

    def _set(self, **kw) -> None:
        with self._lock:
            for k, v in kw.items():
                setattr(self._st, k, v)
            self._persist()

    def _snap(self) -> StallState:
        with self._lock:
            return replace(self._st)

    def state(self) -> dict:
        with self._lock:
            st = replace(self._st)
            waiting = self._waiting
        text = MESSAGES['waiting'].format(n=st.wait_try) if waiting else STEP_TEXT.get(st.step, '')
        if st.mode == 'ERROR':
            msg = st.last_error
        elif st.mode == 'ABORTED':
            msg = self._aborted_msg(st)
        elif st.mode == 'MANUAL':
            msg = MESSAGES['manual']
        elif st.busy and st.mode == 'LOOP':
            msg = (f"Loop {st.cycle} of {st.cycles_total} — {text}" if st.cycle
                   else f"Getting ready for the loop — {text}")
        elif st.busy:
            msg = f"Going home — {text}"
        else:
            msg = MESSAGES['parked'] if st.pose == 'HOME' else MESSAGES['ready']
        try:
            health = self._io.health_snapshot()
        except Exception:
            health = {}
        return dict(asdict(st), allowed=sorted(allowed_actions(st)), message=msg, step_text=text,
                    health=health)

    @staticmethod
    def _aborted_msg(st: StallState) -> str:
        """The ABORTED sentence names a button that is actually enabled."""
        acts = allowed_actions(st)
        if st.pose == 'UNKNOWN':
            return MESSAGES['aborted_unknown']
        if st.pose == 'HOME' and 'loop' in acts:
            return MESSAGES['aborted_loop']
        if 'park' in acts:
            return MESSAGES['aborted']
        if 'loop' in acts:
            return MESSAGES['aborted_loop']
        return MESSAGES['aborted_drum']

    # --------------------------------------------------------------- requests
    def _blocked_reason(self, st: StallState) -> Optional[str]:
        if st.busy:
            return MESSAGES['busy']
        if st.mode == 'ERROR':
            return MESSAGES['needs_ack']
        if st.mode == 'MANUAL':
            return MESSAGES['in_manual']
        return None

    def request_loop(self, x) -> tuple:
        if isinstance(x, bool) or not isinstance(x, int) or not 1 <= x <= 5:
            return False, MESSAGES['bad_loop']
        with self._lock:
            st = self._st
            why = self._blocked_reason(st)
            if why:
                return False, why
            if plan_loop(st, x) is None:
                return False, MESSAGES['drum_unknown'] if st.drum == 'UNKNOWN' and plan_home(st) is not None \
                    else MESSAGES['pose_unknown']
            tok = _Token()
            job = _Job('loop', x, tok, from_aborted=st.mode == 'ABORTED')
            st.mode, st.busy, st.cycle, st.cycles_total = 'LOOP', True, 0, x
            st.wait_try, st.last_error = 0, ''
            self._latest = tok
            self._persist()
        self._q.put(job)
        return True, MESSAGES['loop_started']

    def request_park(self) -> tuple:
        with self._lock:
            st = self._st
            if st.busy and st.mode == 'LOOP' and self._latest is not None:
                if self._latest.park.is_set():
                    return False, MESSAGES['already_parking']
                self._latest.park.set()
                return True, MESSAGES['park_requested']
            if st.busy and st.mode == 'PARKING':
                return False, MESSAGES['already_parking']
            why = self._blocked_reason(st)
            if why:
                return False, why
            route = plan_home(st)
            if route is None:
                return False, MESSAGES['pose_unknown']
            if not route:
                return False, MESSAGES['at_home']
            tok = _Token()
            job = _Job('park', 0, tok, from_aborted=st.mode == 'ABORTED')
            st.mode, st.busy, st.wait_try, st.last_error = 'PARKING', True, 0, ''
            self._latest = tok
            self._persist()
        self._q.put(job)
        return True, MESSAGES['park_started']

    def request_abort(self) -> None:
        """Immediate, from any thread. Order: mark the mission aborted and set ABORTED
        (under the state lock, so a racing Loop/Park request is either aborted too or is
        accepted afterwards as a new mission), then publish estop, then return. The step
        process is stopped on a background thread (it can take ~8 s) and again by the
        mission thread when it unwinds."""
        with self._lock:
            for tok in (self._latest, self._tok):
                if tok is not None:
                    tok.abort.set()
            # only a running (or accepted) mission becomes ABORTED; when nothing runs the
            # estop is still published but the mode stays (IDLE at Home survives a shutdown)
            if self._st.busy and self._st.mode not in ('ERROR', 'MANUAL'):
                self._st.mode = 'ABORTED'
            self._st.busy = False
            self._waiting = False
            self._persist()
        try:
            with self._run_lock:
                self._io.estop(True)
        except Exception:
            log.exception('estop failed')
        threading.Thread(target=self._bg_stop, name='stall-abort-stop', daemon=True).start()
        self._q.put(_Job('abort'))

    def _mask_now(self) -> list:
        with self._lock:
            return self._mask

    def set_front_mask(self, mask) -> None:
        """Use a newly calibrated front-lidar mask from now on (any thread)."""
        with self._lock:
            self._mask = list(mask) if mask is not None else list(DEFAULT_FRONT_MASK)

    def _bg_stop(self) -> None:
        with self._run_lock:   # barrier: a start that passed its check has finished
            pass
        try:
            self._runner.stop()
        except Exception:
            log.exception('runner stop failed')

    def ack_error(self) -> None:
        with self._lock:
            if self._st.mode == 'ERROR':
                self._st.mode, self._st.last_error, self._st.busy = 'ABORTED', '', False
                self._persist()

    def enter_manual(self) -> bool:
        with self._lock:
            if 'manual' not in allowed_actions(self._st):
                return False
            self._st.mode, self._st.step = 'MANUAL', ''
            self._persist()
            return True

    def mark_manual_moved(self) -> None:
        """Spec 11: a drive/steer/grip command in Manual makes the pose UNKNOWN."""
        with self._lock:
            st = self._st
            if st.mode != 'MANUAL' or (st.pose == 'UNKNOWN' and not st.pose_confirmed):
                return
            st.pose, st.pose_confirmed = 'UNKNOWN', False
            self._persist()

    def exit_manual(self, at_home: bool, drum: str) -> None:
        if drum not in ('GRIPPED', 'AT_PICKUP', 'IN_LANE', 'UNKNOWN'):
            raise ValueError(f'bad drum state {drum!r}')
        imu = self._io.imu_yaw() if at_home else None
        with self._lock:
            st = self._st
            if st.mode != 'MANUAL':
                return
            self._pending_regrip = ''
            st.step, st.busy, st.cycle, st.cycles_total, st.wait_try = '', False, 0, 0, 0
            if at_home and imu is not None:
                st.mode, st.pose, st.pose_confirmed, st.drum = 'IDLE', 'HOME', True, drum
                st.lane_axis_imu, st.home_imu, st.last_error = _wrap180(imu - 90.0), imu, ''
            elif at_home:
                st.mode, st.pose, st.pose_confirmed, st.drum = 'ERROR', 'UNKNOWN', False, drum
                st.last_error = MESSAGES['imu']
            else:
                st.mode, st.pose, st.pose_confirmed = 'ERROR', 'UNKNOWN', False
                st.last_error = MESSAGES['pose_unknown']
            self._persist()

    # ------------------------------------------------------------ the thread
    def run_forever(self) -> None:
        while True:
            job = self._q.get()
            if job.kind == 'shutdown':
                return
            self._handle(job)

    def run_pending(self) -> None:
        """Process every queued job on the calling thread (tests, --mock)."""
        while True:
            try:
                job = self._q.get_nowait()
            except queue.Empty:
                return
            if job.kind != 'shutdown':
                self._handle(job)

    def shutdown(self) -> None:
        self._q.put(_Job('shutdown'))

    def _handle(self, job: _Job) -> None:
        if job.kind == 'abort':
            with self._lock:
                self._persist()
            return
        self._execute(job)

    # -------------------------------------------------------------- missions
    def _execute(self, job: _Job) -> None:
        tok = job.token
        with self._lock:
            self._tok = tok
        if tok.abort.is_set():
            return
        self._park_ok = False
        self.plans, self.step_log = [], []
        try:
            self._check_home_heading()
            # leaving ABORTED, or any start with the estop held (e.g. Manual exit at Home)
            if job.from_aborted or self._io.status().get('estopped'):
                self._leave_aborted()
            self._io.set_forward_volts(FWD_V)
            self._io.set_reverse_volts(REV_V)
            self._regrip_if_pending()
            kind = job.kind
            plan, marks = self._plan(kind, job.x)
            i = 0
            self._park_ok = True
            while i < len(plan):
                try:
                    self._check()
                    if i in marks:
                        with self._lock:
                            self._st.cycle += 1
                            self._persist()
                    self._run_plan_step(plan[i])
                    i += 1
                except _Replan:
                    tok.park.clear()
                    kind = 'park'
                    self._set(mode='PARKING', wait_try=0)
                    self._park_ok = False
                    self._regrip_if_pending()
                    plan, marks = self._plan('park', 0)
                    i = 0
                    self._park_ok = True
            self._park_ok = False
            with self._lock:
                if not tok.abort.is_set():
                    self._st.mode, self._st.busy, self._st.step, self._st.wait_try = 'IDLE', False, '', 0
                    self._persist()
        except _Aborted:
            self._halt()   # re-assert: nothing published before the abort may undo it
            with self._lock:
                self._waiting = False
                self._persist()
        except _Fail as e:
            self._error(e.msg)
        except Exception:
            log.exception('mission failed unexpectedly')
            self._halt()
            with self._lock:       # unknown failure: never trust the pose afterwards
                self._st.pose, self._st.pose_confirmed = 'UNKNOWN', False
                self._persist()
            self._error(MESSAGES['internal'])
        finally:
            self._park_ok = False

    def _plan(self, kind: str, x: int):
        st = self._snap()
        plan = plan_loop(st, x) if kind == 'loop' else plan_home(st)
        if plan is None:
            raise _Fail(MESSAGES['drum_unknown'] if st.drum == 'UNKNOWN' and st.pose != 'UNKNOWN'
                        else MESSAGES['pose_unknown'])
        self.plans.append((st, list(plan)))
        marks = set()
        if kind == 'loop':
            for i, s in enumerate(plan):
                if s == 'grab' or (s == 'carry' and (i == 0 or plan[i - 1] != 'grab')):
                    marks.add(i)
        return plan, marks

    def _error(self, msg: str) -> None:
        self._halt()
        with self._lock:
            self._waiting = False
            tok = self._tok
            if tok is None or not tok.abort.is_set():
                self._st.mode = 'ERROR'
                self._st.last_error = msg
            if tok is None or tok is self._latest:   # never clear a newer mission's busy
                self._st.busy = False
            self._persist()

    def _check_home_heading(self) -> None:
        """Spec 7: a start from Home re-checks the IMU against the anchored home heading."""
        st = self._snap()
        if st.pose != 'HOME' or st.home_imu is None:
            return
        imu = self._io.imu_yaw()
        if imu is None:
            raise _Fail(MESSAGES['imu'])
        if abs(_wrap180(imu - st.home_imu)) > HOME_IMU_DRIFT_DEG:
            self._set(pose='UNKNOWN', pose_confirmed=False)
            raise _Fail(MESSAGES['imu_drift'])

    def _halt(self) -> None:
        """estop first, then stop the step process."""
        try:
            self._io.estop(True)
        except Exception:
            log.exception('estop failed')
        try:
            self._runner.stop()
        except Exception:
            log.exception('runner stop failed')

    def _check(self) -> None:
        tok = self._tok
        if tok.abort.is_set():
            raise _Aborted()
        if self._park_ok and tok.park.is_set():
            raise _Replan()

    def _wait(self, seconds: float) -> None:
        """Sleep in POLL_S slices, honouring abort / park."""
        end = self._clock() + seconds
        while True:
            self._check()
            left = end - self._clock()
            if left <= 1e-9:
                return
            self._sleep(min(POLL_S, left))

    def _leave_aborted(self) -> None:
        with self._run_lock:
            self._check()
            self._io.estop(False)
        t0 = self._clock()
        while True:
            self._check()
            if self._io.status().get('estopped') is False:
                break
            if self._clock() - t0 > ESTOP_RELEASE_S:
                raise _Fail(MESSAGES['estop_stuck'])
            self._sleep(POLL_S)
        self._io.brake('release')

    def _regrip_if_pending(self) -> None:
        if self._pending_regrip:
            cmd = self._snap().last_grip_cmd or self._pending_regrip
            self._grip(cmd)

    # ----------------------------------------------------------------- steps
    def _run_plan_step(self, step: str) -> None:
        self.step_log.append(step)
        if step == 'grab':
            self._grab()
        elif step in ('grip_open', 'grip_close'):
            self._grip('open' if step == 'grip_open' else 'close')
        elif step == 'centre_check':
            self._centre_check()
        elif step == 'home_check':
            self._home_check()
        elif step in ARCS:
            self._arc(step)
        else:
            self._tool_step(step)
        self._set(wait_try=0)

    def _apply_success(self, step: str) -> None:
        with self._lock:
            for k, v in effect_on_success(step, self._st).items():
                setattr(self._st, k, v)
            self._persist()

    def _moved(self, step: str, out: str) -> None:
        """A moving step ended without success: the AGV is somewhere between."""
        with self._lock:
            st = self._st
            if step in MOVING:
                st.pose = 'LANE'
            elif step == 'grab':
                if 'closing gripper' in out:
                    st.pose, st.last_grip_cmd = 'LANE_EAST', 'close'
                    self._pending_regrip = 'close'
                else:
                    st.pose = 'LANE'
                    if st.drum != 'GRIPPED':
                        st.drum = 'IN_LANE'
            self._persist()

    def _fail_step(self, step: str, out: str, msg: str):
        self._moved(step, out)
        raise _Fail(msg)

    def _fail_msg(self, step: str, r) -> str:
        if 'landmark lost' in r.reason:
            return MESSAGES['landmark_lost']
        if 'landmark never seen' in r.reason:
            return MESSAGES['tape_not_found']
        if classify_failure(step, r) == 'retry_stall':
            return MESSAGES['no_motion']
        return MESSAGES['step_failed'].format(what=STEP_TEXT.get(step, step), why=r.reason)

    def _tool_step(self, step: str, resumed: bool = False) -> None:
        """A tool step with the spec's one automatic retry."""
        pose_before = self._snap().pose
        r, out = self._tool(step, resumed=resumed)
        if not r.ok and pose_before == 'LANE' and (
                (step in FWD_LEGS and r.reason.startswith('already at the target'))
                or (step in ('return', 'return_empty') and r.reason.startswith('already at the tape'))):
            r.ok = True   # a restarted leg that had already arrived
        if not r.ok:
            kind = classify_failure(step, r)
            if kind == 'retry_landmark' and step in FWD_LEGS and self._target_visible(step):
                r, out = self._tool(step, resumed=True)
            elif kind == 'retry_stall':
                r, out = self._tool(step, resumed=resumed, kick_extra=KICK_RETRY_V)
            else:
                self._fail_step(step, out, self._fail_msg(step, r))
            if not r.ok:
                self._fail_step(step, out, self._fail_msg(step, r))
        self._apply_success(step)

    def _ctx(self, step: str, resumed: bool, kick_extra: float) -> StepCtx:
        st = self._snap()
        lane = st.lane_axis_imu
        if lane is None:
            raise _Fail(MESSAGES['pose_unknown'])
        imu = self._io.imu_yaw()
        if imu is None:
            raise _Fail(MESSAGES['imu'])
        if step == 'arc_in':   # keep (LANE + 90 - imu) wrapped to (-180, 180]
            imu_c = lane + 90.0 - _wrap180(lane + 90.0 - imu)
        else:                  # keep (imu - LANE) wrapped
            imu_c = lane + _wrap180(imu - lane)
        return StepCtx(lane=lane, imu=imu_c, resumed=resumed, kick_extra=kick_extra)

    def _tool(self, step: str, resumed: bool = False, kick_extra: float = 0.0):
        """Run one tool step to completion (restarting after visitor waits).
        Returns (StepResult, output). Raises _Aborted / _Replan / _Fail."""
        out, started = '', False
        try:
            while True:
                self._check()
                self._preflight(step)
                ctx = self._ctx(step, resumed, kick_extra)
                argv = TOOL_STEPS[step](ctx)
                with self._lock:
                    self._st.step = step
                    for k, v in effect_on_start(step, self._st).items():
                        setattr(self._st, k, v)
                    self._persist()
                self._end_tape = None
                with self._run_lock:
                    self._check()
                    # runner's own limit is a backstop: the mission deadline (estop first) fires first
                    self._runner.start(argv, step_timeout(step) + RUNNER_TIMEOUT_EXTRA_S)
                started = True
                what, out, code = self._watch(step)
                with self._lock:
                    self._persist()
                if what == 'intrusion':
                    self._visitor_wait(step)
                    if step in LANE_LEGS:
                        resumed = True
                    continue
                break
        except _Fail:
            if started:
                self._halt()
                self._moved(step, out)
            raise
        except (_Aborted, _Replan):
            if started:
                self._moved(step, out)
            raise
        if 'RUNNER: timeout' in out:
            self._halt()
            self._fail_step(step, out, MESSAGES['timeout'].format(what=STEP_TEXT.get(step, step)))
        return parse_result(step, out, code), out

    def _watch(self, step: str):
        deadline = self._clock() + step_timeout(step)
        out = ''
        while True:
            done, out, code = self._runner.poll()
            tok = self._tok
            if tok.abort.is_set():
                raise _Aborted()
            if done:
                return 'done', out, code
            if self._park_ok and tok.park.is_set():
                self._runner.stop()      # SIGINT, the tool's own finally stops the AGV; no estop
                raise _Replan()
            if self._clock() > deadline:
                raise _Fail(MESSAGES['timeout'].format(what=STEP_TEXT.get(step, step)))
            self._check_health(step)
            m = None
            for m in _LANDMARK.finditer(out):
                pass
            if m is not None:
                self._end_tape = float(m.group(1))
            if self._intruded(step):
                self._runner.stop()      # clean stop, no estop: a visitor wait
                return 'intrusion', out, None
            self._sleep(POLL_S)

    def _needs(self, step: str) -> list:
        need = ['status', 'imu']
        if step in FWD_LEGS or step in ARCS:
            need.append('scan')
        if step in REVERSE_STEPS:
            need.append('scan_rear')
            if step == 'grab' or self._snap().drum == 'GRIPPED':
                need.append('oak')
        return need

    def _check_health(self, step: str) -> None:
        snap = self._io.step_health_snapshot()     # 1.5 s limit while running (preflight: 0.5 s)
        for src in self._needs(step):
            if not snap.get(src, False):
                raise _Fail(HEALTH_MSG[src])

    def _preflight(self, step: str) -> None:
        for attempt in range(2):
            snap = self._io.health_snapshot()
            status = self._io.status()
            imu = self._io.imu_state()
            drum_n = rear_n = None
            st = self._snap()
            if step in NEED_GRIPPED or step in NEED_NOT_GRIPPED or step in REVERSE_STEPS:
                sc = self._io.rear_scan()
                if step in NEED_GRIPPED or step in NEED_NOT_GRIPPED:
                    drum_n = drum_points(sc[0], sc[1]) if sc is not None else 0
                if step in REVERSE_STEPS and sc is not None:
                    cone = step == 'grab' or st.drum == 'GRIPPED'
                    rear_n = intrusion.rear_intrusion(sc[0], sc[1], cone)
            problems = preflight(step, snap, status, imu, st, drum_n, rear_n)
            if not problems:
                return
            volts = [p for p in problems if p.startswith(('reverse volts', 'forward volts'))]
            if attempt == 0 and volts and len(volts) == len(problems):
                for p in volts:
                    if p.startswith('reverse'):
                        self._io.set_reverse_volts(REV_V)
                    else:
                        self._io.set_forward_volts(FWD_V)
                continue
            text = ' '.join(p[0].upper() + p[1:] for p in problems)
            msg = MESSAGES['not_ready'].format(problems=text)
            if 'Staff:' not in text:
                msg += MESSAGES['not_ready_tail']
            raise _Fail(msg)

    # ------------------------------------------------------------- intrusion
    def _intruded(self, step: str) -> bool:
        io = self._io
        count = 0
        if step in FWD_LEGS or step in ARCS:
            sc = io.front_scan()
            if sc is None:
                return True
            arc = step in ARCS
            count = max(count, intrusion.front_intrusion(sc[0], sc[1], self._mask_now(),
                                                         None if arc else self._end_tape, arc))
        if step in REVERSE_STEPS:
            sc = io.rear_scan()
            if sc is None:
                return True
            # grab reverses onto the drum: exclude the drum cone like a gripped drum, watch it with the OAK
            cone = step == 'grab' or self._snap().drum == 'GRIPPED'
            count = max(count, intrusion.rear_intrusion(sc[0], sc[1], cone))
            if cone and self._person():
                return True
        return count >= intrusion.INTRUSION_MIN_POINTS

    def _person(self) -> bool:
        now = self._clock()
        if now - self._person_t < PERSON_PERIOD_S:
            return self._person_v
        self._person_t = now
        frame = self._io.oak_frame()
        if frame is None or not self._io.health_snapshot().get('oak', False):
            self._person_v = intrusion.OAK_STALE_BLOCKS
        else:
            if self._person_check is None:
                det = intrusion.PersonDetector()

                def check(f, det=det):
                    h, w = f.shape[:2]
                    return det.person_in_path(det.detect(f), h, w)
                self._person_check = check
            self._person_v = bool(self._person_check(frame))
        return self._person_v

    def _visitor_wait(self, step: str) -> None:
        try:
            while True:
                with self._lock:
                    self._st.wait_try += 1
                    n = self._st.wait_try
                    self._waiting = True
                    self._persist()
                if n > MAX_WAITS:
                    raise _Fail(MESSAGES['visitor'])
                self._wait(VISITOR_WAIT_S)
                t0 = self._clock()
                clear = True
                while self._clock() - t0 < VISITOR_CLEAR_S:
                    self._check()
                    if self._intruded(step):
                        clear = False
                        break
                    self._sleep(POLL_S)
                if clear:
                    return
        finally:
            with self._lock:
                self._waiting = False

    # ---------------------------------------------------------- composites
    def _grab(self) -> None:
        r, out = self._tool('grab_dry')
        if not r.ok:
            raise _Fail(MESSAGES['no_drum'])
        r, out = self._tool('grab')
        if not r.ok and classify_failure('grab', r) == 'retry_stall':
            r, out = self._tool('grab', kick_extra=KICK_RETRY_V)
        if not r.ok:
            if classify_failure('grab', r) == 'grab_at_depth':
                r2, out2 = self._tool('grab_dry')
                d = parse_drum_dry_run(out2) if r2.ok else None
                if d and abs(d['rem']) <= GRAB_DEPTH_REM and abs(d['ey']) < GRAB_DEPTH_EY:
                    self._set(pose='LANE_EAST')
                    self._grip('close')
                    return
            self._fail_step('grab', out, MESSAGES['grab_failed'])
        self._apply_success('grab')

    def _grip(self, cmd: str) -> None:
        step = 'grip_open' if cmd == 'open' else 'grip_close'
        self._check()
        self._preflight(step)
        self._set(step=step)
        try:
            with self._run_lock:
                self._check()
                with self._lock:
                    self._st.last_grip_cmd = cmd      # before publishing (decision 6)
                    self._pending_regrip = cmd
                self._io.gripper(cmd)
            self._set()                               # persist last_grip_cmd
            t0 = self._clock()
            seen = False
            while True:
                self._check()
                el = self._clock() - t0
                if not seen and self._io.status().get('grip') == cmd:
                    seen = True
                if not seen and el > GRIP_SEEN_S:
                    raise _Fail(MESSAGES['gripper'])
                if el >= GRIP_S:
                    break
                self._check_health(step)
                self._sleep(min(POLL_S, GRIP_S - el))
        finally:
            try:
                self._io.gripper('stop')
            except Exception:
                log.exception('gripper stop failed')
        self._pending_regrip = ''
        self._apply_success(step)

    def _arc(self, step: str) -> None:
        for attempt in range(2):
            r, out = self._tool(step)
            if not r.ok:
                self._fail_step(step, out, self._fail_msg(step, r))
            yaw = self._io.imu_yaw()
            if yaw is None:
                raise _Fail(MESSAGES['imu'])
            lane = self._snap().lane_axis_imu
            target = lane if step == 'arc_out' else lane + 90.0
            if abs(_wrap180(yaw - target)) <= ARC_WINDOW[step]:
                self._apply_success(step)
                return
        raise _Fail(MESSAGES['arc_window'])

    def _lines(self) -> list:
        return [ln for ln in (self._io.camera_lines() or []) if abs(ln['dir']) >= CROSSWISE_DEG]

    def _target_visible(self, step: str) -> bool:
        return any(ln['dist'] > STOP_AT[step] for ln in self._lines())

    def _centre_check(self) -> None:
        for attempt in range(2):
            self._check()
            self._set(step='centre_check')
            near = [ln for ln in self._lines() if ln['dist'] >= CENTRE_MIN_DIST]
            if not near:   # the west tape is under the camera: back up first
                self._tool_step('backup')
                self._set(step='centre_check')
                near = [ln for ln in self._lines() if ln['dist'] >= CENTRE_MIN_DIST]
            if not near:
                raise _Fail(MESSAGES['centre'])
            ln = max(near, key=lambda d: d['n'])
            north_in = ln['y0'] + CENTRE_CORNER     # > 0: north corner inside 0.64 m
            south_in = CENTRE_CORNER - ln['y1']     # > 0: south corner inside 0.64 m
            if north_in <= 0 and south_in <= 0:
                return
            if attempt == 1:
                raise _Fail(MESSAGES['centre'])
            jog = 'jog_south' if north_in > 0 and north_in >= south_in else 'jog_north'
            self._tool_step(jog)
            self._tool_step('fwd_empty', resumed=True)

    def _home_check(self) -> None:
        self._check()
        self._set(step='home_check')
        lines = self._io.camera_lines() or []
        if any(abs(ln['dir']) >= HOME_SQUARE_DEG and HOME_DIST[0] <= ln['dist'] <= HOME_DIST[1]
               for ln in lines):
            imu = self._io.imu_yaw()
            if imu is None:
                raise _Fail(MESSAGES['imu'])
            self._apply_success('home_check')
            self._set(home_imu=imu, lane_axis_imu=_wrap180(imu - 90.0))   # re-anchor at every park
            return
        raise _Fail(MESSAGES['home_check'])
