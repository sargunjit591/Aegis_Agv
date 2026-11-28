"""Route planner and allowed buttons for the stall supervisor (spec section 8).

Pure Python.  `return` = drum-carrying run to the east end; `return_empty` is used
by missions for empty runs, the planner only emits `return` after a grip.
Mission inserts `grab_dry` before every `grab` itself.
"""
from stall.state import StallState

PARK_SEQ = ['centre_check', 'park_creep', 'steer_left', 'arc_in', 'steer_straight', 'home_check']
LEAVE_SEQ = ['steer_left', 'arc_out', 'steer_straight']
CYCLE = ['grab', 'carry', 'return', 'grip_open', 'fwd_empty']

_LANE = ('LANE_WEST', 'LANE_EAST', 'LANE')


def plan_home(st: StallState):
    """Steps to bring the AGV to HOME and park. [] = already there. None = no route."""
    pose, drum = st.pose, st.drum
    tail = ['grip_open', 'fwd_empty', *PARK_SEQ]
    if pose == 'HOME':
        return [*LEAVE_SEQ, 'return', *tail] if drum == 'GRIPPED' else []
    if pose in _LANE:
        if drum == 'GRIPPED':
            return ['steer_straight'] + ([] if pose == 'LANE_EAST' else ['return']) + tail
        if pose == 'LANE_WEST':
            return ['steer_straight', *PARK_SEQ]
        return ['steer_straight', 'fwd_empty', *PARK_SEQ]
    if pose == 'ARC_OUT':
        if drum == 'GRIPPED':
            return ['steer_left', 'arc_out', 'steer_straight', 'return', *tail]
        return ['steer_left', 'arc_out', 'steer_straight', *PARK_SEQ]
    if pose == 'ARC_IN':
        return ['steer_left', 'arc_in', 'steer_straight', 'home_check']
    return None


def plan_loop(st: StallState, x):
    """Steps for a Loop of x cycles. None when blocked."""
    if isinstance(x, bool) or not isinstance(x, int) or not 1 <= x <= 5:
        return None
    if st.drum == 'UNKNOWN':
        return None
    first_gripped = False
    if st.pose == 'HOME':
        pre = []
        first_gripped = st.drum == 'GRIPPED'
    else:
        pre = plan_home(st)
        if pre is None:
            return None
    cycles = []
    for i in range(x):
        cycles += CYCLE[1:] if (i == 0 and first_gripped) else CYCLE
    return [*pre, *LEAVE_SEQ, *cycles, *PARK_SEQ]


def effect_on_start(step: str, st: StallState) -> dict:
    if step == 'arc_out':
        return {'pose': 'ARC_OUT'}
    if step == 'arc_in':
        return {'pose': 'ARC_IN'}
    return {}


def effect_on_success(step: str, st: StallState) -> dict:
    if step == 'arc_out':
        return {'pose': 'LANE_WEST'}
    if step == 'grab':
        return {'drum': 'GRIPPED', 'pose': 'LANE_EAST'}
    if step in ('return', 'return_empty'):
        return {'pose': 'LANE_EAST'}
    if step in ('carry', 'fwd_empty', 'park_creep'):
        return {'pose': 'LANE_WEST'}
    if step == 'grip_open':
        return {'drum': 'AT_PICKUP' if st.pose == 'LANE_EAST' else 'IN_LANE'}
    if step == 'grip_close':
        return {'drum': 'GRIPPED'}
    if step == 'home_check':
        return {'pose': 'HOME', 'pose_confirmed': True}
    return {}


def allowed_actions(st: StallState) -> set:
    """Buttons enabled in the UI, from {'park','loop','abort','manual','ack_error'}."""
    acts = {'abort'}
    if st.mode == 'ERROR':
        return acts | {'ack_error', 'manual'}
    if st.busy and st.mode == 'LOOP':
        return acts | {'park'}      # user: Park leaves the loop and goes home (Mission replans)
    if st.busy or st.mode == 'MANUAL':
        return acts
    if st.mode in ('IDLE', 'ABORTED'):
        acts.add('manual')
        route = plan_home(st)
        if route is not None and not (st.pose == 'HOME' and st.drum != 'GRIPPED'):
            acts.add('park')
        if plan_loop(st, 1) is not None:
            acts.add('loop')
    return acts
