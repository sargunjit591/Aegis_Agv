"""Persisted state model for the stall mission supervisor (spec section 6)."""
import json
import os
import time
from dataclasses import asdict, dataclass, fields
from pathlib import Path
from typing import Literal, Optional

Mode = Literal['IDLE', 'LOOP', 'PARKING', 'ABORTED', 'ERROR', 'MANUAL']
Pose = Literal['HOME', 'ARC_OUT', 'LANE_WEST', 'LANE_EAST', 'LANE', 'ARC_IN', 'UNKNOWN']
Drum = Literal['GRIPPED', 'AT_PICKUP', 'IN_LANE', 'UNKNOWN']

STATE_PATH = Path(__file__).parent / 'state' / 'stall_state.json'


@dataclass
class StallState:
    mode: str = 'ERROR'
    pose: str = 'UNKNOWN'
    drum: str = 'UNKNOWN'
    cycle: int = 0
    cycles_total: int = 0
    step: str = ''
    busy: bool = False
    last_error: str = ''
    last_grip_cmd: str = ''
    lane_axis_imu: Optional[float] = None
    home_imu: Optional[float] = None
    pose_confirmed: bool = False
    wait_try: int = 0
    updated: float = 0.0


def save_state(st: StallState, path: Path) -> None:
    """Atomic write: tmp file then os.replace."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + '.tmp')
    with open(tmp, 'w') as f:
        json.dump(asdict(st), f)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def load_state(path: Path) -> Optional[StallState]:
    """Return the saved state, or None if missing or corrupt. Never raises."""
    try:
        with open(path) as f:
            d = json.load(f)
        names = {f.name for f in fields(StallState)}
        return StallState(**{k: v for k, v in d.items() if k in names})
    except Exception:
        return None


def _wrap180(a: float) -> float:
    """Wrap to (-180, 180]."""
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


def boot_restore(saved: Optional[StallState], imu_now: Optional[float]) -> StallState:
    """State to use after power-up. Only IDLE+HOME survives a reboot."""
    now = time.time()
    if saved is not None and saved.mode == 'IDLE' and saved.pose == 'HOME':
        if imu_now is None:
            return StallState(
                mode='ERROR', updated=now,
                last_error="The AGV's IMU is not responding. Staff: check the IMU, "
                           "put the AGV at Home and confirm.")
        return StallState(
            mode='IDLE', pose='HOME', drum=saved.drum,
            cycle=0, cycles_total=0, step='', busy=False,
            last_grip_cmd=saved.last_grip_cmd,
            lane_axis_imu=_wrap180(imu_now - 90.0),
            home_imu=imu_now, pose_confirmed=True, updated=now)
    return StallState(
        mode='ERROR', pose='UNKNOWN', drum='UNKNOWN', busy=False, updated=now,
        last_error="The AGV was interrupted and its position is unknown. "
                   "Staff: put the AGV at Home and confirm.")
