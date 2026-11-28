from pathlib import Path

import pytest

from stall.steps import (INTERNAL_STEPS, TOOL_STEPS, TOOLS_DIR, StepCtx, StepResult,
                         classify_failure, parse_drum_dry_run, parse_result,
                         parse_tape_lines, step_timeout)

D = Path(__file__).parent / 'data'


def T(n):
    return (D / (n + '.txt')).read_text()


def test_keys():
    assert set(TOOL_STEPS) == {'steer_left', 'steer_straight', 'arc_out', 'arc_in', 'grab', 'grab_dry',
                               'carry', 'fwd_empty', 'return', 'return_empty', 'park_creep', 'backup',
                               'jog_south', 'jog_north'}
    assert TOOLS_DIR == '/home/sargunjit/aegis_agv/tools'
    assert 'grip_open' in INTERNAL_STEPS


def test_argv_arc_out_uses_relative_yaw():
    a = TOOL_STEPS['arc_out'](StepCtx(lane=6, imu=102.7))
    assert a == ['stall_turn.py', 'arc', '--yaw', '96.7', '--coast-yaw', '5', '--min-clear', '0.03',
                 '--steer-max', '44', '--max-s', '30']


def test_argv_arc_in():
    a = TOOL_STEPS['arc_in'](StepCtx(lane=6, imu=6.46))
    assert a[:4] == ['stall_turn.py', 'revarc', '--yaw', '89.5']
    assert '--lin' in a and a[a.index('--lin') + 1] == '0.5'


def test_steer_argv():
    assert TOOL_STEPS['steer_left'](StepCtx(0, 0)) == ['stall_turn.py', 'steer', '44']
    assert TOOL_STEPS['steer_straight'](StepCtx(0, 0)) == ['stall_turn.py', 'steer', '4']


def test_resumed_drops_must_move():
    n = TOOL_STEPS['carry'](StepCtx(6, 0))
    r = TOOL_STEPS['carry'](StepCtx(6, 0, resumed=True))
    assert '--must-move' in n and '--must-move' not in r
    assert r[r.index('--absent-ok-s') + 1] == '15'
    assert r.count('--absent-ok-s') == 1
    p = TOOL_STEPS['park_creep'](StepCtx(6, 0, resumed=True))
    assert '--must-move' not in p and p[p.index('--absent-ok-s') + 1] == '15'
    for step in ('return', 'return_empty'):   # oak_hop keeps its own default absent-ok
        o = TOOL_STEPS[step](StepCtx(6, 0, resumed=True))
        assert '--absent-ok-s' not in o and o == TOOL_STEPS[step](StepCtx(6, 0))


def test_carry_return_variants():
    c = TOOL_STEPS['carry'](StepCtx(6, 0))
    assert '--watch-drum' in c and TOOL_STEPS['fwd_empty'](StepCtx(6, 0)) == [x for x in c if x != '--watch-drum']
    r = TOOL_STEPS['return'](StepCtx(6, 0))
    assert '--watch-drum' in r
    assert TOOL_STEPS['return_empty'](StepCtx(6, 0)) == [x for x in r if x != '--watch-drum']


def test_kick_extra_capped():
    a = TOOL_STEPS['return'](StepCtx(6, 0, kick_extra=0.5))
    assert a[a.index('--kick-v') + 1] == '1.45'
    a = TOOL_STEPS['return'](StepCtx(6, 0, kick_extra=0.02))
    assert a[a.index('--kick-v') + 1] == '1.33'
    a = TOOL_STEPS['grab'](StepCtx(6, 0))
    assert a[a.index('--kick-v') + 1] == '1.31'


def test_jog_and_backup_and_grab_dry():
    j = TOOL_STEPS['jog_south'](StepCtx(6, 0))
    assert j[j.index('--hold-yaw') + 1] == '20' and '--max-m' in j
    assert TOOL_STEPS['jog_north'](StepCtx(6, 0))[
        TOOL_STEPS['jog_north'](StepCtx(6, 0)).index('--hold-yaw') + 1] == '-8'
    b = TOOL_STEPS['backup'](StepCtx(6, 0))
    assert b[:3] == ['oak_hop.py', '--max-m', '0.3'] and b[b.index('--hold-yaw') + 1] == '6'
    assert TOOL_STEPS['grab_dry'](StepCtx(6, 0)) == ['smooth_approach.py', '--dry-run', '--max-ey', '1.4']


def test_timeouts():
    assert step_timeout('steer_left') == 30
    assert step_timeout('arc_out') == 50
    assert step_timeout('carry') == 60
    assert step_timeout('grab') == 110
    assert step_timeout('return') == 80
    assert step_timeout('grip_open') == 12


def test_parse_lane_hop():
    r = parse_result('carry', T('lane_hop_ok'), 0)
    assert r.ok and r.data['final_yaw_left'] == -0.3 and r.data['landmark'] == 0.59
    r = parse_result('carry', T('lane_hop_lost_near_ok'), 0)
    assert r.ok and r.data['landmark'] == 0.59
    r = parse_result('carry', T('lane_hop_never_seen'), 1)
    assert not r.ok and 'landmark never seen' in r.reason
    r = parse_result('carry', T('lane_hop_lost'), 1)
    assert not r.ok and 'landmark lost' in r.reason


def test_parse_oak_hop():
    r = parse_result('return', T('oak_hop_ok'), 0)
    assert r.ok and r.data['final_yaw_left'] == 0.6
    r = parse_result('return', T('oak_hop_backstop'), 1)
    assert not r.ok and 'pad backstop' in r.reason


def test_pad_backstop_ok_for_backup_and_jog():
    for s in ('backup', 'jog_south', 'jog_north'):
        assert parse_result(s, T('oak_hop_backstop'), 1).ok


def test_parse_smooth():
    r = parse_result('grab', T('smooth_gripped'), 0)
    assert r.ok and r.data['gripped'] is True
    r = parse_result('grab', T('smooth_halt_wheel'), 1)
    assert not r.ok and r.data['halt'] == 'wheel angle -26.7'
    assert classify_failure('grab', r) == 'grab_at_depth'
    assert classify_failure('return', r) == 'fatal'


def test_parse_dry_run():
    assert parse_drum_dry_run(T('smooth_dry_run')) == {'rem': -0.009, 'ey': -0.006}
    assert parse_drum_dry_run('nothing') is None
    d = parse_drum_dry_run(T('smooth_halt_wheel'))
    assert d == {'rem': 3.124, 'ey': -0.157}


def test_parse_stall_turn():
    r = parse_result('arc_out', T('stall_turn_arc'), 0)
    assert r.ok and r.data['final_yaw_left'] == 103.8
    r = parse_result('arc_in', T('stall_turn_revarc'), 0)
    assert r.ok and r.data['final_yaw_left'] == -87.3
    r = parse_result('steer_left', T('stall_turn_steer'), 0)
    assert r.ok and r.data['wheel'] == 43.9
    r = parse_result('steer_straight', T('stall_turn_steer_timeout'), 0)
    assert r.ok and r.data['wheel'] == 6.7


def test_steer_timeout_far_from_target_fails():
    r = parse_result('steer_left', T('stall_turn_steer_timeout'), 0)
    assert not r.ok and 'steer timeout' in r.reason


def test_parse_tape_lines():
    L = parse_tape_lines(T('tape_line_west_north_off'))
    assert len(L) == 2
    assert L[0] == {'n': 1167, 'dir': 90.0, 'dist': 0.876, 'x0': 0.85, 'x1': 0.90, 'y0': -0.54, 'y1': 0.59}
    assert L[1]['dir'] == -7.0 and parse_tape_lines('') == []


def test_no_marker_is_failure():
    r = parse_result('carry', '', 0)
    assert not r.ok and r.reason == 'no result'


def test_last_marker_wins():
    out = 'RESULT fail: landmark never seen in 15 s\nRESULT ok\n'
    assert parse_result('carry', out, 0).ok
    out = 'RESULT ok\nRESULT fail: landmark lost (0 px)\n'
    assert not parse_result('carry', out, 1).ok


def test_classify():
    lost = parse_result('carry', T('lane_hop_lost'), 1)
    assert classify_failure('carry', lost) == 'fatal'
    nv = parse_result('carry', T('lane_hop_never_seen'), 1)
    assert classify_failure('carry', nv) == 'retry_landmark'
    assert classify_failure('carry', StepResult(False, 'no motion after kick', {})) == 'retry_stall'
    assert classify_failure('carry', StepResult(False, 'whatever', {})) == 'fatal'
