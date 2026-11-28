import json
import threading
import time

import pytest

import stall.mission as mission_mod
from stall.fakes import FakeClock, FakeIO, FakeRunner, Res, fake_person_check
from stall.mission import MESSAGES, STEP_TEXT, Mission
from stall.planner import PARK_SEQ, plan_home
from stall.state import StallState

VISITOR = "Someone is in the AGV's path. Staff: clear the stall, then press Park."
OAK_MSG = "The rear camera stopped sending pictures. Staff: check the rear camera cable, then press Park."
HOME_MSG = "The AGV did not park correctly. Staff: put the AGV at Home, then confirm in Manual."
NO_DRUM = "The AGV cannot see the drum. Staff: put the drum back at the pickup spot, then press Park."


@pytest.fixture(autouse=True)
def _no_fsync(monkeypatch):
    """SD-card fsync is ~15 ms; tests keep tmp+os.replace but skip the flush."""
    import stall.state
    monkeypatch.setattr(stall.state.os, 'fsync', lambda fd: None)


def S(**kw):
    base = dict(mode='IDLE', pose='HOME', drum='AT_PICKUP', lane_axis_imu=0.0, home_imu=90.0,
                pose_confirmed=True)
    base.update(kw)
    return StallState(**base)


def make(tmp_path, st=None, clock=None, sleep=None, **io_kw):
    clk = clock or FakeClock()
    st = st or S()
    at_home = st.pose == 'HOME'
    yaw = {'HOME': 90.0}.get(st.pose, 0.0)
    io = FakeIO(clk, lane=0.0, yaw=yaw, at_home=at_home, gripped=st.drum == 'GRIPPED', **io_kw)
    runner = FakeRunner(io)
    m = Mission(io, lambda on_line: runner, tmp_path / 'state.json', clk,
                sleep or clk.sleep, initial=st, person_check=fake_person_check(io))
    return m, io, runner


def _until(cond, limit=3.0):
    end = time.monotonic() + limit
    while not cond():
        assert time.monotonic() < end, 'condition not reached'
        time.sleep(0.01)


def steps_started(runner):
    return [s for s, _ in runner.starts]


def idx(log, ev):
    return next(i for i, e in enumerate(log) if e[:len(ev)] == ev)


def test_loop_from_home_full_run_ends_home(tmp_path):
    m, io, r = make(tmp_path)
    ok, msg = m.request_loop(1)
    assert ok, msg
    m.run_pending()
    s = m.state()
    assert (s['mode'], s['pose'], s['drum'], s['cycle'], s['cycles_total']) == \
        ('IDLE', 'HOME', 'AT_PICKUP', 1, 1)
    assert s['busy'] is False
    assert steps_started(r) == ['steer_left', 'arc_out', 'steer_straight', 'grab_dry', 'grab', 'carry',
                                'return', 'fwd_empty', 'park_creep', 'steer_left', 'arc_in',
                                'steer_straight']
    # volts republished before the first step
    first = idx(io.log, ('start',))
    assert idx(io.log, ('forward_volts', 1.6)) < first
    assert idx(io.log, ('reverse_volts', 1.28)) < first
    assert ('gripper', 'open') in io.log and ('estop', True) not in io.log


def test_abort_preempts_running_step(tmp_path):
    m, io, r = make(tmp_path)
    r.on_poll = lambda step, el: m.request_abort() if step == 'steer_left' and el >= 0.3 else None
    m.request_loop(1)
    m.run_pending()
    assert idx(io.log, ('estop', True)) < idx(io.log, ('stop', 'steer_left'))
    s = m.state()
    assert s['mode'] == 'ABORTED' and s['busy'] is False
    assert (s['pose'], s['drum']) == ('HOME', 'AT_PICKUP')
    assert steps_started(r) == ['steer_left']
    assert s['message'] == MESSAGES['aborted_loop']   # at Home: Loop is the enabled button


def test_abort_from_other_thread_real_clock(tmp_path):
    m, io, r = make(tmp_path, clock=time.monotonic, sleep=time.sleep)
    r.script['steer_left'] = [Res('stall_turn_steer.txt', duration=20.0)]
    th = threading.Thread(target=m.run_forever, daemon=True)
    th.start()
    m.request_loop(1)
    t_end = time.monotonic() + 3
    while not r.running and time.monotonic() < t_end:
        time.sleep(0.01)
    assert r.running
    t0 = time.monotonic()
    m.request_abort()
    assert time.monotonic() - t0 < 0.5  # acts immediately, never queues behind the step
    _until(lambda: ('stop', 'steer_left') in [e[:2] for e in io.log])
    assert idx(io.log, ('estop', True)) < idx(io.log, ('stop', 'steer_left'))
    assert m.state()['mode'] == 'ABORTED'
    time.sleep(0.3)
    m.shutdown()
    th.join(2)
    assert not th.is_alive()
    assert steps_started(r) == ['steer_left'] and m.state()['mode'] == 'ABORTED'


def test_abort_mid_carry_marks_pose_lane(tmp_path):
    m, io, r = make(tmp_path, st=S(drum='GRIPPED'))
    r.on_poll = lambda step, el: m.request_abort() if step == 'carry' and el >= 0.3 else None
    m.request_loop(1)
    m.run_pending()
    s = m.state()
    assert (s['mode'], s['pose'], s['drum']) == ('ABORTED', 'LANE', 'GRIPPED')


def test_second_loop_rejected_while_busy(tmp_path):
    m, io, r = make(tmp_path)
    assert m.request_loop(1)[0]
    ok, msg = m.request_loop(2)
    assert not ok and msg.startswith('The AGV is busy')
    ok, msg = m.request_park()  # park during a loop is accepted (pre-empt)
    assert ok


def test_loop_rejects_bad_x(tmp_path):
    m, io, r = make(tmp_path)
    for x in (0, 6, 2.0, True, '3'):
        assert m.request_loop(x)[0] is False
    assert m.state()['busy'] is False


def test_park_at_home_rejected(tmp_path):
    m, io, r = make(tmp_path)
    ok, msg = m.request_park()
    assert not ok and m.state()['busy'] is False


def test_park_during_loop_replans_from_current(tmp_path):
    m, io, r = make(tmp_path, st=S(drum='GRIPPED'))
    r.on_poll = lambda step, el: m.request_park() if step == 'carry' and el >= 0.5 else None
    m.request_loop(2)
    m.run_pending()
    assert ('stop', 'carry') in [e[:2] for e in io.log]
    assert ('estop', True) not in io.log
    snap, plan = m.plans[-1]
    assert (snap.pose, snap.drum) == ('LANE', 'GRIPPED')
    assert plan == plan_home(snap)
    assert plan == ['steer_straight', 'return', 'grip_open', 'fwd_empty', *PARK_SEQ]
    assert m.step_log[-len(plan):] == plan
    s = m.state()
    assert (s['mode'], s['pose'], s['drum'], s['busy']) == ('IDLE', 'HOME', 'AT_PICKUP', False)


def test_leave_aborted_resets_estop(tmp_path):
    m, io, r = make(tmp_path, st=S(mode='ABORTED'))
    io.status_d['estopped'] = True
    m.request_loop(1)
    m.run_pending()
    e_off = idx(io.log, ('estop', False))
    assert e_off < idx(io.log, ('brake', 'release')) < idx(io.log, ('start',))
    assert m.state()['mode'] == 'IDLE'


def test_leave_aborted_estop_stuck_errors(tmp_path):
    m, io, r = make(tmp_path, st=S(mode='ABORTED'))
    io.status_d['estopped'] = True
    io.estop_stuck = True
    m.request_loop(1)
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and s['busy'] is False
    assert s['last_error'] == MESSAGES['estop_stuck']
    assert r.starts == [] and ('brake', 'release') not in io.log


def test_landmark_lost_goes_error(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST'))
    r.script['fwd_empty'] = [Res('lane_hop_lost.txt')]
    m.request_park()
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and s['busy'] is False and s['last_error'] == MESSAGES['landmark_lost']
    assert steps_started(r).count('fwd_empty') == 1
    assert io.log[-1][:2] == ('estop', True) or ('estop', True) in io.log


def test_never_seen_retries_once(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST'))
    r.script['fwd_empty'] = [Res('lane_hop_never_seen.txt')]
    io.lines_queue = [[{'n': 900, 'dir': 89.0, 'dist': 2.5, 'x0': 2.4, 'x1': 2.6, 'y0': -0.7, 'y1': 0.7}]]
    m.request_park()
    m.run_pending()
    fe = [a for s, a in r.starts if s == 'fwd_empty']
    assert len(fe) == 2
    assert '--must-move' in fe[0] and '--must-move' not in fe[1]
    assert m.state()['mode'] == 'IDLE' and m.state()['pose'] == 'HOME'


def test_never_seen_target_not_visible_errors(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST'))
    r.script['fwd_empty'] = [Res('lane_hop_never_seen.txt')]
    io.lines_queue = [[]]
    m.request_park()
    m.run_pending()
    assert m.state()['mode'] == 'ERROR' and m.state()['last_error'] == MESSAGES['tape_not_found']
    assert steps_started(r).count('fwd_empty') == 1


def test_never_seen_twice_errors(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST'))
    r.script['fwd_empty'] = [Res('lane_hop_never_seen.txt')] * 2
    io.lines_queue = [[{'n': 900, 'dir': 89.0, 'dist': 2.5, 'x0': 2.4, 'x1': 2.6, 'y0': -0.7, 'y1': 0.7}]]
    m.request_park()
    m.run_pending()
    assert m.state()['mode'] == 'ERROR'
    assert steps_started(r).count('fwd_empty') == 2


def test_already_at_target_from_lane_is_success(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE'))
    r.script['fwd_empty'] = [Res('RESULT fail: already at the target before moving — wrong landmark?\n')]
    m.request_park()
    m.run_pending()
    assert m.state()['mode'] == 'IDLE' and m.state()['pose'] == 'HOME'


def test_already_at_target_from_lane_east_errors(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST'))
    r.script['fwd_empty'] = [Res('RESULT fail: already at the target before moving — wrong landmark?\n')]
    m.request_park()
    m.run_pending()
    assert m.state()['mode'] == 'ERROR'


def test_grab_halt_at_depth_closes(tmp_path):
    m, io, r = make(tmp_path)
    r.script['grab'] = [Res('smooth_halt_wheel.txt')]
    r.script['grab_dry'] = [Res('smooth_dry_run.txt'),
                            Res('DRUM 0.36 m | rem +0.009 m, ey -6 mm -> grip\ndry run: no motion\n')]
    m.request_loop(1)
    m.run_pending()
    assert steps_started(r).count('grab_dry') == 2
    grips = [e[1] for e in io.log if e[0] == 'gripper']
    assert grips[:2] == ['close', 'stop']
    assert 'carry' in steps_started(r)
    s = m.state()
    assert (s['mode'], s['pose'], s['drum']) == ('IDLE', 'HOME', 'AT_PICKUP')


def test_grab_halt_not_at_depth_error(tmp_path):
    m, io, r = make(tmp_path)
    r.script['grab'] = [Res('smooth_halt_wheel.txt')]
    r.script['grab_dry'] = [Res('smooth_dry_run.txt'),
                            Res('DRUM 0.9 m | rem +0.500 m, ey -6 mm -> grip\ndry run: no motion\n')]
    m.request_loop(1)
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and s['last_error'] == MESSAGES['grab_failed']
    assert ('gripper', 'close') not in io.log
    assert (s['pose'], s['drum']) == ('LANE', 'IN_LANE')


def test_grab_dry_no_drum_errors(tmp_path):
    m, io, r = make(tmp_path)
    r.script['grab_dry'] = [Res('dry run: no drum found\n')]
    m.request_loop(1)
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and s['last_error'] == NO_DRUM
    assert 'grab' not in steps_started(r)


def test_stall_retry_adds_002_kick(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST', drum='GRIPPED'))
    r.script['return'] = [Res('STOP (no motion after kick)\nRESULT fail: no motion after kick 1.31 V\n')]
    m.request_park()
    m.run_pending()
    rets = [a for s, a in r.starts if s == 'return']
    assert len(rets) == 2
    assert rets[0][rets[0].index('--kick-v') + 1] == '1.31'
    assert rets[1][rets[1].index('--kick-v') + 1] == '1.33'
    assert m.state()['mode'] == 'IDLE'


def test_intrusion_wait_and_resume(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST'))
    t = {}
    r.script['fwd_empty'] = [Res('lane_hop_ok.txt', duration=5.0), Res('lane_hop_ok.txt', duration=5.0)]

    def hook(step, el):
        if step == 'fwd_empty' and 't0' not in t:
            t['t0'] = io.clock()
            io.front_block = lambda now: t['t0'] + 0.3 <= now < t['t0'] + 20.0
    r.on_poll = hook
    seen = []
    io.on_front_scan = lambda: seen.append(m.state())
    m.request_park()
    m.run_pending()
    fe = [(s, a) for s, a in r.starts if s == 'fwd_empty']
    assert len(fe) == 2
    assert '--must-move' in fe[0][1] and '--must-move' not in fe[1][1]  # resumed
    stop_t = next(e[2] for e in io.log if e[:2] == ('stop', 'fwd_empty'))
    restart_t = [e[2] for e in io.log if e[:2] == ('start', 'fwd_empty')][1]
    assert restart_t - stop_t >= 33.0 - 0.15
    assert ('estop', True) not in io.log
    assert any(s['wait_try'] == 1 and s['step_text'] == 'Waiting for the path to clear — try 1 of 5'
               for s in seen)
    s = m.state()
    assert s['mode'] == 'IDLE' and s['wait_try'] == 0


def test_intrusion_six_times_errors(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST'))
    r.script['fwd_empty'] = [Res('lane_hop_ok.txt', duration=5.0)]
    io.front_block = lambda now: True
    m.request_park()
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and s['last_error'] == VISITOR and s['busy'] is False
    assert MESSAGES['visitor'] == VISITOR
    assert steps_started(r).count('fwd_empty') == 1
    assert ('estop', True) in io.log


def test_rear_intrusion_with_drum_uses_oak(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST', drum='GRIPPED'))
    r.script['return'] = [Res('oak_hop_ok.txt', duration=5.0)]
    t = {}

    def hook(step, el):
        if step == 'return' and 't0' not in t:
            t['t0'] = io.clock()
            io.person = lambda now: t['t0'] + 0.5 <= now < t['t0'] + 10.0
    r.on_poll = hook
    m.request_park()
    m.run_pending()
    assert steps_started(r).count('return') == 2
    assert m.state()['mode'] == 'IDLE'


def _abort_on_grip(m, io, cmd):
    fired = []

    def on(c):
        if c == cmd and not fired:
            fired.append(1)
            m.request_abort()
    io.on_gripper = on


def test_interrupted_grip_close_recloses(tmp_path):
    m, io, r = make(tmp_path)
    r.script['grab'] = [Res('smooth_halt_wheel.txt')]
    _abort_on_grip(m, io, 'close')
    m.request_loop(1)
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ABORTED' and s['last_grip_cmd'] == 'close' and s['pose'] == 'LANE_EAST'
    n = len(r.starts)
    assert m.request_park()[0]
    m.run_pending()
    grips = [e[1] for e in io.log if e[0] == 'gripper']
    assert grips == ['close', 'stop', 'close', 'stop', 'open', 'stop']
    snap, plan = m.plans[-1]
    assert snap.drum == 'GRIPPED' and plan == plan_home(snap)
    assert steps_started(r)[n] == 'steer_straight'
    s = m.state()
    assert (s['mode'], s['pose'], s['drum']) == ('IDLE', 'HOME', 'AT_PICKUP')


def test_interrupted_drop_reopens(tmp_path):
    m, io, r = make(tmp_path)
    _abort_on_grip(m, io, 'open')
    m.request_loop(1)
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ABORTED' and s['last_grip_cmd'] == 'open'
    assert (s['pose'], s['drum']) == ('LANE_EAST', 'GRIPPED')
    assert m.request_park()[0]
    m.run_pending()
    grips = [e[1] for e in io.log if e[0] == 'gripper']
    assert grips == ['open', 'stop', 'open', 'stop']
    snap, plan = m.plans[-1]
    assert snap.drum == 'AT_PICKUP' and plan == plan_home(snap)
    assert 'grip_open' not in plan
    assert m.state()['mode'] == 'IDLE' and m.state()['drum'] == 'AT_PICKUP'


def test_gripper_no_status_errors(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST', drum='GRIPPED'))
    io.grip_works = False
    m.request_park()
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and s['last_error'] == MESSAGES['gripper']
    assert s['last_grip_cmd'] == 'open'


def test_health_stale_mid_step_estops_error(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST', drum='GRIPPED'))
    r.script['return'] = [Res('oak_hop_ok.txt', duration=5.0)]

    def hook(step, el):
        if step == 'return' and el >= 0.5:
            io.health['oak'] = False
    r.on_poll = hook
    m.request_park()
    m.run_pending()
    assert idx(io.log, ('estop', True)) < idx(io.log, ('stop', 'return'))
    s = m.state()
    assert s['mode'] == 'ERROR' and s['busy'] is False and s['last_error'] == OAK_MSG
    assert s['pose'] == 'LANE'


def test_preflight_republishes_reverse_volts(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST', drum='GRIPPED'))
    orig = io.set_reverse_volts
    calls = []

    def srv(v):  # first republish (mission start) is lost
        calls.append(v)
        if len(calls) > 1:
            orig(v)
        else:
            io.log.append(('reverse_volts', v))
    io.set_reverse_volts = srv
    io.status_d['drive_v_reverse'] = 1.40
    m.request_park()
    m.run_pending()
    assert len(calls) >= 2 and m.state()['mode'] == 'IDLE'


def test_preflight_problem_errors(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST'))
    io.status_d['steer_angle_deg'] = 70.0
    m.request_park()
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and 'Staff:' in s['last_error'] and r.starts == []


def test_step_timeout_estops_error(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST'))
    r.script['steer_straight'] = [Res('stall_turn_steer.txt', duration=999.0)]
    m.request_park()
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and 'too long' in s['last_error']
    assert idx(io.log, ('estop', True)) < idx(io.log, ('stop', 'steer_straight'))


def test_arc_out_out_of_window_corrects_once_then_error(tmp_path):
    m, io, r = make(tmp_path)
    io.arc_err['arc_out'] = 20.0
    m.request_loop(1)
    m.run_pending()
    arcs = [a for s, a in r.starts if s == 'arc_out']
    assert len(arcs) == 2
    assert arcs[0][arcs[0].index('--yaw') + 1] == '90.0'
    assert arcs[1][arcs[1].index('--yaw') + 1] == '20.0'  # recomputed from the IMU
    s = m.state()
    assert s['mode'] == 'ERROR' and s['last_error'] == MESSAGES['arc_window'] and s['pose'] == 'ARC_OUT'


def test_arc_out_corrective_run_succeeds(tmp_path):
    m, io, r = make(tmp_path)
    io.arc_err['arc_out'] = 20.0
    orig = r._world

    def world(step, out):
        orig(step, out)
        if step == 'arc_out':
            io.arc_err['arc_out'] = 3.0
    r._world = world
    m.request_loop(1)
    m.run_pending()
    assert steps_started(r).count('arc_out') == 2 and m.state()['mode'] == 'IDLE'


def test_home_check_fail_error(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST'))
    io.home_lines = []
    m.request_park()
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and s['last_error'] == HOME_MSG
    assert steps_started(r)[-1] == 'steer_straight'
    assert m.step_log[-1] == 'home_check'


def test_centre_check_north_off_jogs_south(tmp_path):
    from stall.fakes import canned
    from stall.steps import parse_tape_lines
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST'))
    io.lines_queue = [parse_tape_lines(canned('tape_line_west_north_off.txt'))]
    m.request_park()
    m.run_pending()
    st = steps_started(r)
    assert st[:4] == ['steer_straight', 'jog_south', 'fwd_empty', 'park_creep']
    fe = r.starts[2][1]
    assert '--must-move' not in fe
    assert m.state()['mode'] == 'IDLE'


def test_centre_check_backs_up_when_tape_too_close(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST'))
    io.lines_queue = [[{'n': 900, 'dir': 89.0, 'dist': 0.45, 'x0': 0.4, 'x1': 0.5, 'y0': -0.7, 'y1': 0.7}]]
    m.request_park()
    m.run_pending()
    assert steps_started(r)[:3] == ['steer_straight', 'backup', 'park_creep']


def test_centre_check_still_off_errors(tmp_path):
    from stall.fakes import canned
    from stall.steps import parse_tape_lines
    off = parse_tape_lines(canned('tape_line_west_north_off.txt'))
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST'))
    io.lines_queue = [off, off]
    m.request_park()
    m.run_pending()
    assert m.state()['mode'] == 'ERROR' and m.state()['last_error'] == MESSAGES['centre']
    assert 'park_creep' not in steps_started(r)


def test_state_persisted_on_every_transition(tmp_path, monkeypatch):
    m, io, r = make(tmp_path)
    real = mission_mod.save_state

    def spy(st, path):
        real(st, path)
        io.log.append(('save', st.step, st.mode, st.pose))
    monkeypatch.setattr(mission_mod, 'save_state', spy)
    m.request_loop(1)
    m.run_pending()
    log = io.log
    for i, e in enumerate(log):
        if e[0] == 'start':
            prev = [x for x in log[:i] if x[0] in ('save', 'done', 'start')][-1]
            assert prev[0] == 'save' and prev[1] == e[1], (e, prev)
        if e[0] == 'done':
            nxt = [x for x in log[i + 1:] if x[0] in ('save', 'start')]
            assert nxt and nxt[0][0] == 'save', e
    d = json.loads((tmp_path / 'state.json').read_text())
    assert d['mode'] == 'IDLE' and d['pose'] == 'HOME'


def test_error_ack_manual_exit(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST'))
    io.home_lines = []
    m.request_park()
    m.run_pending()
    assert m.state()['mode'] == 'ERROR'
    assert m.request_park()[0] is False
    m.ack_error()
    s = m.state()
    assert s['mode'] == 'ABORTED' and s['pose'] == 'ARC_IN'
    assert 'park' in s['allowed']
    assert m.enter_manual() is True and m.state()['mode'] == 'MANUAL'
    assert m.request_loop(1)[0] is False
    io.yaw = 95.0
    m.exit_manual(True, 'AT_PICKUP')
    s = m.state()
    assert (s['mode'], s['pose'], s['drum'], s['pose_confirmed']) == ('IDLE', 'HOME', 'AT_PICKUP', True)
    assert s['lane_axis_imu'] == pytest.approx(5.0)
    m.enter_manual()
    m.exit_manual(False, 'AT_PICKUP')
    s = m.state()
    assert (s['mode'], s['pose']) == ('ERROR', 'UNKNOWN')
    assert s['last_error'].endswith('Staff: put the AGV at Home, then confirm in Manual.')


def test_enter_manual_blocked_when_busy(tmp_path):
    m, io, r = make(tmp_path)
    m.request_loop(1)
    assert m.enter_manual() is False


def test_state_dict_shape(tmp_path):
    m, io, r = make(tmp_path)
    s = m.state()
    for k in ('mode', 'pose', 'drum', 'allowed', 'message', 'step_text', 'health', 'busy'):
        assert k in s
    assert s['allowed'] == sorted(s['allowed'])
    assert STEP_TEXT['carry'] == 'carrying the drum to the far end'
    assert STEP_TEXT['return'] == 'bringing the drum back'
    assert STEP_TEXT['grab'] == 'picking up the drum'
    assert STEP_TEXT['arc_in'] == 'turning into the parking spot'


def test_unexpected_exception_goes_error(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST'))

    def boom():
        raise RuntimeError('camera died')
    io.camera_lines = boom
    m.request_park()
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and s['busy'] is False and 'Staff:' in s['last_error']
    assert ('estop', True) in io.log


# ---------------------------------------------------------------- fix round 1
def _threaded(tmp_path, st):
    m, io, r = make(tmp_path, st=st, clock=time.monotonic, sleep=time.sleep)
    th = threading.Thread(target=m.run_forever, daemon=True)
    th.start()
    return m, io, r, th


def _settle(m, th):
    m.shutdown()
    th.join(5)
    assert not th.is_alive()


def _estops(io):
    return [e[1] for e in io.log if e[0] == 'estop']


def test_abort_inside_estop_release_is_not_undone(tmp_path):
    m, io, r, th = _threaded(tmp_path, S(mode='ABORTED'))
    io.status_d['estopped'] = True
    entered, go = threading.Event(), threading.Event()
    real = io.estop

    def slow_estop(on):
        if not on and not entered.is_set():
            entered.set()
            go.wait(3)
        real(on)
    io.estop = slow_estop
    m.request_loop(1)
    assert entered.wait(3)
    ab = threading.Thread(target=m.request_abort)
    ab.start()
    time.sleep(0.1)
    assert True not in _estops(io)        # abort's estop waits for the in-flight release
    go.set()
    ab.join(3)
    _settle(m, th)
    assert _estops(io)[0] is False and _estops(io)[-1] is True
    assert io.status_d['estopped'] is True
    assert r.starts == [] and ('brake', 'release') not in io.log
    assert m.state()['mode'] == 'ABORTED' and m.state()['busy'] is False


def test_abort_inside_gripper_publish_is_not_undone(tmp_path):
    m, io, r, th = _threaded(tmp_path, S(pose='LANE_EAST', drum='GRIPPED'))
    entered, go = threading.Event(), threading.Event()
    real = io.gripper

    def slow_grip(cmd):
        real(cmd)
        if cmd == 'open' and not entered.is_set():
            entered.set()
            go.wait(3)
    io.gripper = slow_grip
    m.request_park()
    assert entered.wait(5)
    ab = threading.Thread(target=m.request_abort)
    ab.start()
    time.sleep(0.1)
    go.set()
    ab.join(3)
    _settle(m, th)
    i_open = idx(io.log, ('gripper', 'open'))
    i_est = idx(io.log, ('estop', True))
    assert i_open < i_est                           # estop came after the publish
    assert ('gripper', 'stop') in io.log[i_open:]
    assert _estops(io)[-1] is True
    s = m.state()
    assert s['mode'] == 'ABORTED' and s['last_grip_cmd'] == 'open'


def test_abort_before_grip_publish_skips_it(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST', drum='GRIPPED'))
    real = io.imu_state
    fired = []

    def imu_state():   # called by the grip step's preflight, after its first _check
        if any(e[:2] == ('done', 'steer_straight') for e in io.log) and not fired:
            fired.append(1)
            m.request_abort()
        return real()
    io.imu_state = imu_state
    m.request_park()
    m.run_pending()
    assert fired and ('gripper', 'open') not in io.log
    assert m.state()['mode'] == 'ABORTED'


def test_abort_before_job_runs_does_nothing(tmp_path):
    m, io, r = make(tmp_path, st=S(mode='ABORTED'))
    io.status_d['estopped'] = True
    assert m.request_loop(1)[0]
    m.request_abort()
    m.run_pending()
    assert False not in _estops(io) and r.starts == []
    s = m.state()
    assert s['mode'] == 'ABORTED' and s['busy'] is False


def test_abort_returns_promptly_when_stop_blocks(tmp_path):
    m, io, r = make(tmp_path)
    released = threading.Event()
    stopped = threading.Event()

    def blocking_stop(grace=3.0):
        released.wait(5)
        stopped.set()
    r.stop = blocking_stop
    t0 = time.monotonic()
    m.request_abort()
    assert time.monotonic() - t0 < 0.5
    assert ('estop', True) in io.log and m.state()['mode'] == 'IDLE'   # nothing ran: mode kept
    assert not stopped.is_set()
    released.set()
    assert stopped.wait(3)   # the stop still happens, on a background thread


def test_start_with_estop_held_runs_leave_aborted(tmp_path):
    m, io, r = make(tmp_path)          # IDLE at Home (e.g. after Manual exit), estop still held
    io.status_d['estopped'] = True
    m.request_loop(1)
    m.run_pending()
    assert idx(io.log, ('estop', False)) < idx(io.log, ('brake', 'release')) < idx(io.log, ('start',))
    assert m.state()['mode'] == 'IDLE'


def test_park_replan_resets_wait_try(tmp_path):
    m, io, r = make(tmp_path, st=S(drum='GRIPPED'))
    t = {}

    def hook(step, el):
        if step == 'carry' and 't0' not in t:
            t['t0'] = io.clock()
            io.front_block = lambda now: now >= t['t0'] + 0.3
    r.on_poll = hook
    io.on_front_scan = lambda: m.request_park() if m.state()['wait_try'] == 1 else None
    seen = []
    orig_start = r.start

    def start(argv, timeout):
        orig_start(argv, timeout)
        if m.state()['mode'] == 'PARKING':
            seen.append(m.state()['wait_try'])
            io.front_block = lambda now: False
    r.start = start
    m.request_loop(1)
    m.run_pending()
    assert seen and seen[0] == 0
    assert m.state()['mode'] == 'IDLE'


def test_grab_stall_retry_then_halt_at_depth_closes(tmp_path):
    m, io, r = make(tmp_path)
    r.script['grab'] = [Res('RESULT: HALT: no motion after kick\n'), Res('smooth_halt_wheel.txt')]
    m.request_loop(1)
    m.run_pending()
    grabs = [a for s, a in r.starts if s == 'grab']
    assert len(grabs) == 2 and grabs[1][grabs[1].index('--kick-v') + 1] == '1.33'
    assert [e[1] for e in io.log if e[0] == 'gripper'][:2] == ['close', 'stop']
    assert m.state()['mode'] == 'IDLE'


def test_runner_timeout_longer_than_mission_deadline(tmp_path):
    from stall.steps import step_timeout
    m, io, r = make(tmp_path)
    m.request_loop(1)
    m.run_pending()
    for (step, _), to in zip(r.starts, r.timeouts):
        assert to == step_timeout(step) + 5.0


def test_plans_and_step_log_are_per_mission(tmp_path):
    m, io, r = make(tmp_path)
    m.request_loop(1)
    m.run_pending()
    m.request_loop(1)
    m.run_pending()
    assert len(m.plans) == 1 and m.step_log[0] == 'steer_left' and m.step_log[-1] == 'home_check'


def test_mark_manual_moved_only_in_manual(tmp_path):
    m, io, r = make(tmp_path)
    m.mark_manual_moved()                       # IDLE: no effect
    assert m.state()['pose'] == 'HOME'
    assert m.enter_manual() is True
    m.mark_manual_moved()
    s = m.state()
    assert s['pose'] == 'UNKNOWN' and s['pose_confirmed'] is False and s['mode'] == 'MANUAL'
    saved = json.loads((tmp_path / 'state.json').read_text())
    assert saved['pose'] == 'UNKNOWN'
    io.yaw = 95.0
    m.exit_manual(True, 'AT_PICKUP')
    assert m.state()['pose'] == 'HOME'


def test_park_accepted_during_running_loop(tmp_path):
    m, io, r = make(tmp_path)
    assert m.request_loop(2)[0] is True
    s = m.state()
    assert s['busy'] and s['mode'] == 'LOOP' and 'park' in s['allowed']
    assert m.request_park() == (True, MESSAGES['park_requested'])
    assert m.request_park() == (False, MESSAGES['already_parking'])


# ---------------------------------------------------------------- final fix wave
from stall.state import boot_restore, load_state  # noqa: E402


def test_abort_while_idle_at_home_keeps_idle(tmp_path):
    m, io, r = make(tmp_path)
    m.request_abort()
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'IDLE' and s['pose'] == 'HOME' and ('estop', True) in io.log
    assert boot_restore(load_state(tmp_path / 'state.json'), 90.0).mode == 'IDLE'


def test_abort_while_error_keeps_error(tmp_path):
    m, io, r = make(tmp_path, st=S(mode='ERROR', pose='UNKNOWN', last_error='x'))
    m.request_abort()
    assert m.state()['mode'] == 'ERROR' and ('estop', True) in io.log


def test_aborted_message_matches_buttons(tmp_path):
    m, _, _ = make(tmp_path, st=S(mode='ABORTED'))
    s = m.state()
    assert 'loop' in s['allowed'] and 'park' not in s['allowed']
    assert s['message'] == "Stopped. Press Loop to start again."
    m, _, _ = make(tmp_path, st=S(mode='ABORTED', pose='LANE_WEST'))
    s = m.state()
    assert 'park' in s['allowed'] and s['message'] == "Stopped. Press Park to send it home."
    m, _, _ = make(tmp_path, st=S(mode='ABORTED', pose='UNKNOWN', pose_confirmed=False))
    s = m.state()
    assert 'park' not in s['allowed']
    assert s['message'] == "Staff: open Manual, put the AGV at Home and confirm."


DRIFT = ("The AGV's heading has drifted. Staff: check the AGV is parked straight at Home, "
         "then confirm in Manual.")


def test_imu_drift_at_home_start_errors(tmp_path):
    m, io, r = make(tmp_path)
    io.yaw = 99.0                       # home_imu 90
    m.request_loop(1)
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and s['last_error'] == DRIFT and r.starts == []
    assert s['pose'] == 'UNKNOWN' and s['pose_confirmed'] is False


def test_imu_small_drift_at_home_runs(tmp_path):
    m, io, r = make(tmp_path)
    io.yaw = 97.0
    m.request_loop(1)
    m.run_pending()
    assert m.state()['mode'] == 'IDLE' and r.starts


def test_home_check_reanchors_imu(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST'))
    io.arc_err['arc_in'] = 3.0          # parks 3 deg off: lane axis is re-anchored to it
    m.request_park()
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'IDLE' and s['pose'] == 'HOME'
    assert abs(s['home_imu'] - 93.0) < 1e-9 and abs(s['lane_axis_imu'] - 3.0) < 1e-9


def test_unexpected_exception_in_step_makes_pose_unknown(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST'))

    def boom(step):
        raise RuntimeError('lidar parse')
    m._intruded = boom
    m.request_park()
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and s['pose'] == 'UNKNOWN' and s['pose_confirmed'] is False
    assert idx(io.log, ('estop', True)) < idx(io.log, ('stop',))


def test_error_of_superseded_mission_keeps_new_busy(tmp_path):
    m, io, r = make(tmp_path, st=S(mode='LOOP', busy=True))
    old = mission_mod._Token()
    old.abort.set()
    m._tok, m._latest = old, mission_mod._Token()
    m._error('boom')
    s = m.state()
    assert s['busy'] is True and s['mode'] == 'LOOP'


def test_already_at_tape_on_restarted_return_is_success(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE', drum='GRIPPED'))
    r.script['return'] = [Res('RESULT fail: already at the tape\n')]
    m.request_park()
    m.run_pending()
    assert m.state()['mode'] == 'IDLE' and m.state()['pose'] == 'HOME'


def test_already_at_tape_from_lane_west_errors(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST', drum='GRIPPED'))
    r.script['return'] = [Res('RESULT fail: already at the tape\n')]
    m.request_park()
    m.run_pending()
    assert m.state()['mode'] == 'ERROR'


def test_preflight_rear_blocked_errors_before_reverse(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_WEST', drum='GRIPPED'))
    io.rear_block = lambda t: True
    m.request_park()
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and 'Something is behind the AGV.' in s['last_error']
    assert 'return' not in steps_started(r)


def test_preflight_republishes_forward_volts(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST'))
    orig = io.set_forward_volts
    calls = []

    def sfv(v):  # first republish (mission start) is lost
        calls.append(v)
        if len(calls) > 1:
            orig(v)
        else:
            io.log.append(('forward_volts', v))
    io.set_forward_volts = sfv
    io.status_d['drive_v_forward'] = 1.5
    m.request_park()
    m.run_pending()
    assert len(calls) >= 2 and m.state()['mode'] == 'IDLE'


def test_preflight_forward_volts_wrong_errors(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST'))
    io.set_forward_volts = lambda v: io.log.append(('forward_volts', v))   # never takes effect
    io.status_d['drive_v_forward'] = 1.5
    m.request_park()
    m.run_pending()
    s = m.state()
    assert s['mode'] == 'ERROR' and 'forward volts' in s['last_error'].lower()
    assert 'fwd_empty' not in steps_started(r)


def test_in_step_health_uses_step_snapshot(tmp_path):
    m, io, r = make(tmp_path, st=S(pose='LANE_EAST'))
    calls = []
    io.step_health_snapshot = lambda: calls.append(1) or dict(io.health)
    m.request_park()
    m.run_pending()
    assert calls and m.state()['mode'] == 'IDLE'
