"""Sensor freshness and preflight checks (spec section 10). Pure logic, injected clock."""
import time
from typing import Optional

from stall.state import StallState

MAX_AGE = {'status': 0.5, 'imu': 0.5, 'scan': 0.5, 'scan_rear': 0.5, 'oak': 1.5}   # preflight
STEP_MAX_AGE = {'status': 1.5, 'imu': 1.5, 'scan': 1.5, 'scan_rear': 1.5, 'oak': 1.5}  # during a step (spec 10)
REVERSE_STEPS = {'grab', 'return', 'return_empty', 'backup', 'jog_south', 'jog_north', 'arc_in'}
FORWARD_STEPS = {'carry', 'fwd_empty', 'park_creep', 'arc_out'}
FWD_V = 1.6
REV_V = 1.28
REAR_BLOCKED = 'Something is behind the AGV.'
NEED_GRIPPED = {'carry', 'return'}
NEED_NOT_GRIPPED = {'grab'}
_NAMES = {
    'status': 'The AGV motor bridge is not sending status.',
    'imu': 'The IMU is not sending data.',
    'scan': 'The front lidar is not sending data.',
    'scan_rear': 'The rear lidar is not sending data.',
    'oak': 'The rear camera (OAK) is not sending pictures.',
}


class Health:
    def __init__(self, clock=time.monotonic):
        self._clock = clock
        self._last: dict[str, float] = {}

    def note(self, source: str, t: Optional[float] = None) -> None:
        self._last[source] = self._clock() if t is None else t

    def stale(self, source: str, max_age: float) -> bool:
        t = self._last.get(source)
        return t is None or (self._clock() - t) > max_age

    def snapshot(self, ages: Optional[dict] = None) -> dict[str, bool]:
        return {s: not self.stale(s, a) for s, a in (ages or MAX_AGE).items()}


def drum_points(xs, ys) -> int:
    """Rear-lidar points 0.08-0.25 m behind the AGV, |y| < 0.5 m."""
    return int(((xs >= 0.08) & (xs <= 0.25) & (abs(ys) < 0.5)).sum())


def drum_consistent(drum: str, n: int, last_grip_cmd: str = '') -> bool:
    if drum == 'GRIPPED':
        return n >= 100
    if drum in ('AT_PICKUP', 'IN_LANE'):
        return n <= 40 or last_grip_cmd == 'open'
    return True


def drum_check_problem(st: StallState, n: int) -> Optional[str]:
    if st.drum == 'GRIPPED' and n < 100:
        return ("The AGV thinks it is holding the drum, but the rear lidar does not see it. "
                "Staff: check the drum, then set the drum state in Manual.")
    if st.drum in ('AT_PICKUP', 'IN_LANE') and not drum_consistent(st.drum, n, st.last_grip_cmd):
        return ("The AGV thinks the drum is not gripped, but the rear lidar sees something in "
                "the jaws. Staff: check the drum, then set the drum state in Manual.")
    return None


def preflight(step: str, health_snap: dict, status: dict, imu: dict, st: StallState,
              drum_n: Optional[int] = None, rear_n: Optional[int] = None) -> list[str]:
    """rear_n: foreign points in the rear corridor of the current rear scan (intrusion.rear_intrusion,
    with the drum cone rule); reverse steps need it to be 0."""
    problems: list[str] = []
    for src, msg in _NAMES.items():
        if not health_snap.get(src, False):
            problems.append(msg)
    if status.get('estopped'):
        problems.append('The emergency stop is active.')
    if status.get('steer_fault') is not None:
        problems.append(f"The steering reports a fault: {status.get('steer_fault')}.")
    ang = status.get('steer_angle_deg')
    if ang is None or abs(ang) > 50:
        problems.append('The steering wheel angle is unknown or beyond 50 degrees.')
    if not imu.get('ok'):
        problems.append('The IMU reports it is not OK.')
    elif abs(imu.get('yaw_rate_dps') or 0.0) > 2.0:
        problems.append('The AGV is still turning. Wait for it to stand still.')
    if step in REVERSE_STEPS:
        v = status.get('drive_v_reverse')
        if v is None or abs(v - REV_V) > 0.01:
            problems.append(f'reverse volts are {v} V instead of 1.28 V.')
        if rear_n is not None and rear_n > 0:
            problems.append(REAR_BLOCKED)
    if step in FORWARD_STEPS:
        v = status.get('drive_v_forward')
        if not isinstance(v, (int, float)) or abs(round(v, 2) - FWD_V) > 0.01 + 1e-9:
            problems.append(f'forward volts are {v} V instead of 1.6 V.')
    if drum_n is not None:
        if step in NEED_GRIPPED:
            if st.drum != 'GRIPPED':
                problems.append('The drum is not gripped, so this step cannot run. '
                                'Staff: set the drum state in Manual.')
            else:
                p = drum_check_problem(st, drum_n)
                if p:
                    problems.append(p)
        elif step in NEED_NOT_GRIPPED:
            if st.drum == 'GRIPPED':
                problems.append('The drum is already gripped, so it cannot be picked up again. '
                                'Staff: set the drum state in Manual.')
            else:
                p = drum_check_problem(st, drum_n)
                if p:
                    problems.append(p)
    return problems
