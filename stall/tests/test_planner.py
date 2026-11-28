import pytest
from stall.state import StallState
from stall.planner import (PARK_SEQ, LEAVE_SEQ, CYCLE, plan_home, plan_loop,
                           effect_on_start, effect_on_success, allowed_actions)


def S(pose='HOME', drum='AT_PICKUP', mode='IDLE', busy=False):
    return StallState(mode=mode, pose=pose, drum=drum, busy=busy)


GRIP_TAIL = ['grip_open', 'fwd_empty', *PARK_SEQ]
ROWS = [
    ('HOME', 'AT_PICKUP', []),
    ('HOME', 'IN_LANE', []),
    ('HOME', 'UNKNOWN', []),
    ('HOME', 'GRIPPED', [*LEAVE_SEQ, 'return', *GRIP_TAIL]),
    ('LANE_WEST', 'GRIPPED', ['steer_straight', 'return', *GRIP_TAIL]),
    ('LANE', 'GRIPPED', ['steer_straight', 'return', *GRIP_TAIL]),
    ('LANE_EAST', 'GRIPPED', ['steer_straight', *GRIP_TAIL]),
    *[(p, d, ['steer_straight', 'fwd_empty', *PARK_SEQ])
      for p in ('LANE', 'LANE_EAST') for d in ('AT_PICKUP', 'IN_LANE', 'UNKNOWN')],
    *[('LANE_WEST', d, ['steer_straight', *PARK_SEQ]) for d in ('AT_PICKUP', 'IN_LANE', 'UNKNOWN')],
    ('ARC_OUT', 'GRIPPED', ['steer_left', 'arc_out', 'steer_straight', 'return', *GRIP_TAIL]),
    *[('ARC_OUT', d, ['steer_left', 'arc_out', 'steer_straight', *PARK_SEQ])
      for d in ('AT_PICKUP', 'IN_LANE', 'UNKNOWN')],
    *[('ARC_IN', d, ['steer_left', 'arc_in', 'steer_straight', 'home_check'])
      for d in ('GRIPPED', 'AT_PICKUP', 'IN_LANE', 'UNKNOWN')],
    *[('UNKNOWN', d, None) for d in ('GRIPPED', 'AT_PICKUP', 'IN_LANE', 'UNKNOWN')],
]


@pytest.mark.parametrize('pose,drum,route', ROWS)
def test_plan_home_rows(pose, drum, route):
    assert plan_home(S(pose, drum)) == route


def test_loop_from_home_gripped_starts_at_carry():
    p = plan_loop(S('HOME', 'GRIPPED'), 2)
    assert p[:3] == LEAVE_SEQ and p[3] == 'carry'
    assert 'grab' not in p[:7]
    assert p.count('grab') == 1


def test_loop_unknown_drum_blocked():
    assert plan_loop(S('HOME', 'UNKNOWN'), 1) is None
    assert plan_loop(S('LANE_WEST', 'UNKNOWN'), 1) is None


def test_unknown_pose_no_route():
    assert plan_home(S('UNKNOWN', 'GRIPPED')) is None
    assert plan_loop(S('UNKNOWN', 'AT_PICKUP'), 1) is None


@pytest.mark.parametrize('x', [0, 6, 1.5, True])
def test_loop_bad_x(x):
    assert plan_loop(S(), x) is None


@pytest.mark.parametrize('drum', ['AT_PICKUP', 'IN_LANE'])
def test_loop_x5_length(drum):
    p = plan_loop(S('HOME', drum), 5)
    assert len(p) == 34
    assert p[:3] == LEAVE_SEQ and p[-6:] == PARK_SEQ
    assert p[3:8] == CYCLE


def test_loop_from_lane_routes_home_first():
    st = S('LANE_WEST', 'GRIPPED')
    p = plan_loop(st, 1)
    assert p == plan_home(st) + LEAVE_SEQ + CYCLE + PARK_SEQ


def test_no_grab_dry_emitted():
    assert 'grab_dry' not in plan_loop(S(), 3)


def test_allowed_idle_home():
    assert allowed_actions(S('HOME', 'AT_PICKUP')) == {'abort', 'loop', 'manual'}
    assert allowed_actions(S('HOME', 'GRIPPED')) == {'abort', 'loop', 'park', 'manual'}
    assert allowed_actions(S('HOME', 'UNKNOWN')) == {'abort', 'manual'}


def test_allowed_lane_and_aborted():
    assert allowed_actions(S('LANE_EAST', 'IN_LANE', mode='ABORTED')) == {'abort', 'park', 'loop', 'manual'}
    assert allowed_actions(S('UNKNOWN', 'UNKNOWN', mode='ABORTED')) == {'abort', 'manual'}


def test_allowed_busy_only_abort():
    assert allowed_actions(S(mode='PARKING', busy=True)) == {'abort'}
    assert allowed_actions(S(mode='IDLE', busy=True)) == {'abort'}


def test_allowed_busy_loop_abort_and_park():
    # user: Park during a Loop leaves the loop and goes home
    assert allowed_actions(S(mode='LOOP', busy=True)) == {'abort', 'park'}
    assert allowed_actions(S('LANE_WEST', 'GRIPPED', mode='LOOP', busy=True)) == {'abort', 'park'}


def test_allowed_error_abort_ack_manual():
    assert allowed_actions(S('UNKNOWN', mode='ERROR')) == {'abort', 'ack_error', 'manual'}


def test_allowed_error_ignores_stale_busy():
    assert allowed_actions(S('UNKNOWN', mode='ERROR', busy=True)) == {'abort', 'ack_error', 'manual'}


def test_loop_from_lane_west_no_fwd_empty_in_home_part():
    st = S('LANE_WEST', 'AT_PICKUP')
    assert 'fwd_empty' not in plan_home(st)
    p = plan_loop(st, 1)
    assert 'fwd_empty' not in p[:p.index('grab')]


def test_allowed_manual_only_abort():
    assert allowed_actions(S(mode='MANUAL')) == {'abort'}


def test_effects():
    s = S('LANE_WEST')
    assert effect_on_start('arc_out', s) == {'pose': 'ARC_OUT'}
    assert effect_on_start('arc_in', s) == {'pose': 'ARC_IN'}
    assert effect_on_start('carry', s) == {}
    assert effect_on_success('arc_out', s) == {'pose': 'LANE_WEST'}
    assert effect_on_success('grab', s) == {'drum': 'GRIPPED', 'pose': 'LANE_EAST'}
    assert effect_on_success('return', s) == {'pose': 'LANE_EAST'}
    assert effect_on_success('return_empty', s) == {'pose': 'LANE_EAST'}
    for t in ('carry', 'fwd_empty', 'park_creep'):
        assert effect_on_success(t, S('LANE_EAST')) == {'pose': 'LANE_WEST'}
    assert effect_on_success('grip_open', S('LANE_EAST')) == {'drum': 'AT_PICKUP'}
    assert effect_on_success('grip_open', S('LANE_WEST')) == {'drum': 'IN_LANE'}
    assert effect_on_success('grip_close', s) == {'drum': 'GRIPPED'}
    assert effect_on_success('home_check', s) == {'pose': 'HOME', 'pose_confirmed': True}
    assert effect_on_success('steer_left', s) == {}
