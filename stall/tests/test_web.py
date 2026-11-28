"""Web app tests: Flask test client + fake Mission + fake manual IO + injected clock."""
import re
from pathlib import Path

import bcrypt
import pytest
import yaml

from stall import web
from stall.fakes import FakeClock, FakeIO, FakeRunner
from stall.mission import MESSAGES, Mission
from stall.state import StallState

PIN = '2468'
INDEX = Path(web.__file__).parent / 'web' / 'index.html'


@pytest.fixture(autouse=True)
def _no_fsync(monkeypatch):
    import stall.state
    monkeypatch.setattr(stall.state.os, 'fsync', lambda fd: None)


class FakeMission:
    def __init__(self):
        self.calls = []
        self.st = dict(mode='IDLE', pose='HOME', drum='AT_PICKUP', cycle=0, cycles_total=0, step='',
                       busy=False, last_error='', wait_try=0, allowed=['abort', 'loop', 'manual'],
                       message='Parked at Home. Ready.', step_text='', health={})
        self.loop_result = (True, MESSAGES['loop_started'])
        self.park_result = (False, MESSAGES['at_home'])
        self.manual_ok = True
        self.state_raises = False

    def state(self):
        if self.state_raises:
            raise RuntimeError('boom')
        return dict(self.st)

    def request_loop(self, x):
        self.calls.append(('loop', x))
        return self.loop_result

    def request_park(self):
        self.calls.append(('park',))
        return self.park_result

    def request_abort(self):
        self.calls.append(('abort',))

    def ack_error(self):
        self.calls.append(('ack_error',))

    def enter_manual(self):
        self.calls.append(('enter_manual',))
        if self.manual_ok:
            self.st['mode'] = 'MANUAL'
        return self.manual_ok

    def mark_manual_moved(self):
        self.calls.append(('moved',))

    def exit_manual(self, at_home, drum):
        self.calls.append(('exit_manual', at_home, drum))
        self.st['mode'] = 'IDLE' if at_home else 'ERROR'


class FakeManualIO:
    """Manual side of RosIO (manual_active is a property there)."""

    def __init__(self):
        self.calls = []
        self._manual = False

    @property
    def manual_active(self):
        return self._manual

    def set_manual(self, active):
        self.calls.append(('set_manual', bool(active)))
        self._manual = bool(active)

    def manual(self, cmd):
        self.calls.append(('manual', dict(cmd)))
        if cmd.get('cmd') in ('estop', 'estop_reset'):
            return True, 'ok'
        if not self._manual:
            return False, 'Manual controls are locked. Staff: unlock Manual first.'
        return True, 'ok'

    def status(self):
        return {'steer_angle_deg': 1.5, 'throttle_v': 0.8, 'direction': 'forward', 'brake': 'released'}


def write_cfg(tmp_path, pin=PIN):
    p = tmp_path / 'config.yaml'
    h = bcrypt.hashpw(pin.encode(), bcrypt.gensalt(rounds=4)).decode() if pin else ''
    p.write_text(yaml.safe_dump({'pin_hash': h, 'port': 8080, 'mask': None}))
    return p


@pytest.fixture
def env(tmp_path):
    clk = FakeClock()
    m, io = FakeMission(), FakeManualIO()
    app = web.create_app(m, io, write_cfg(tmp_path), clock=clk)
    return app.test_client(), m, io, clk


def unlock(c):
    r = c.post('/api/manual/unlock', json={'pin': PIN})
    assert r.status_code == 200, r.get_json()
    return r.get_json()['token']


# ------------------------------------------------------------------ brief tests
@pytest.mark.parametrize('body', [{'x': '3', 'confirm': True}, {'x': 0, 'confirm': True},
                                  {'x': 6, 'confirm': True}, {'x': 2.5, 'confirm': True},
                                  {'confirm': True}, {'x': True, 'confirm': True}])
def test_loop_rejects_bad_x(env, body):
    c, m, io, clk = env
    r = c.post('/api/loop', json=body)
    assert r.status_code == 400
    assert r.get_json()['error'].endswith('.')
    assert m.calls == []


def test_loop_needs_confirm(env):
    c, m, io, clk = env
    for body in ({'x': 2}, {'x': 2, 'confirm': False}, {'x': 2, 'confirm': 'yes'}):
        assert c.post('/api/loop', json=body).status_code == 400
    assert m.calls == []
    r = c.post('/api/loop', json={'x': 2, 'confirm': True})
    assert r.status_code == 200 and m.calls == [('loop', 2)]


def test_loop_refused_by_mission_409(env):
    c, m, io, clk = env
    m.loop_result = (False, MESSAGES['busy'])
    r = c.post('/api/loop', json={'x': 1, 'confirm': True})
    assert r.status_code == 409 and r.get_json()['error'] == MESSAGES['busy']


def test_park_when_not_allowed_409(env):
    c, m, io, clk = env
    assert c.post('/api/park', json={}).status_code == 400          # needs confirm
    assert m.calls == []
    r = c.post('/api/park', json={'confirm': True})
    assert r.status_code == 409
    assert r.get_json()['error'] == MESSAGES['at_home']


def test_park_with_real_mission_at_home_409(tmp_path):
    clk = FakeClock()
    io = FakeIO(clk, yaw=90.0)
    st = StallState(mode='IDLE', pose='HOME', drum='AT_PICKUP', lane_axis_imu=0.0, home_imu=90.0,
                    pose_confirmed=True)
    m = Mission(io, lambda on_line: FakeRunner(io), tmp_path / 's.json', clk, clk.sleep, initial=st)
    c = web.create_app(m, io, write_cfg(tmp_path), clock=clk).test_client()
    r = c.post('/api/park', json={'confirm': True})
    assert r.status_code == 409 and r.get_json()['error'] == MESSAGES['at_home']
    s = c.get('/api/state').get_json()
    assert s['mode'] == 'IDLE' and 'park' not in s['allowed'] and s['manual_unlocked'] is False


def test_abort_always_200(env):
    c, m, io, clk = env
    for body in (None, {}, {'junk': 1}):
        r = c.post('/api/abort', json=body) if body is not None else c.post('/api/abort', data='not json')
        assert r.status_code == 200
    assert m.calls == [('abort',)] * 3

    def boom():
        raise RuntimeError('x')
    m.request_abort = boom
    assert c.post('/api/abort').status_code == 200


def test_abort_while_manual_active_estops_manual(env):
    c, m, io, clk = env
    unlock(c)
    io.calls.clear()
    assert c.post('/api/abort').status_code == 200
    assert ('manual', {'cmd': 'estop'}) in io.calls
    assert ('abort',) in m.calls


def test_pin_lockout_after_5(env):
    c, m, io, clk = env
    for i in range(4):
        assert c.post('/api/manual/unlock', json={'pin': '0000'}).status_code == 403
    assert c.post('/api/manual/unlock', json={'pin': '0000'}).status_code == 423   # 5th wrong
    r = c.post('/api/manual/unlock', json={'pin': PIN})
    assert r.status_code == 423
    assert 'error' in r.get_json()
    assert c.post('/api/ack_error', json={'pin': PIN}).status_code == 423
    clk.t += 59
    assert c.post('/api/manual/unlock', json={'pin': PIN}).status_code == 423
    clk.t += 2
    assert c.post('/api/manual/unlock', json={'pin': PIN}).status_code == 200
    assert m.calls == [('enter_manual',)]


def test_lockout_counts_across_unlock_and_ack(env):
    c, m, io, clk = env
    m.st.update(mode='ERROR', allowed=['abort', 'ack_error', 'manual'])
    for _ in range(3):
        assert c.post('/api/ack_error', json={'pin': '1111'}).status_code == 403
    assert c.post('/api/manual/unlock', json={'pin': '1111'}).status_code == 403
    assert c.post('/api/manual/unlock', json={'pin': '1111'}).status_code == 423
    assert c.post('/api/ack_error', json={'pin': PIN}).status_code == 423
    assert m.calls == []


def test_manual_cmd_needs_token(env):
    c, m, io, clk = env
    assert c.post('/api/manual/cmd', json={'cmd': 'brake', 'mode': 'apply'}).status_code == 403
    assert c.post('/api/manual/cmd', json={'token': 'f' * 32, 'cmd': 'brake', 'mode': 'apply'}).status_code == 403
    assert c.post('/api/manual/heartbeat', json={'drive': 'fwd'}).status_code == 403
    assert c.post('/api/manual/exit', json={'at_home': True, 'drum': 'GRIPPED'}).status_code == 403
    assert not [x for x in io.calls if x[0] == 'manual']
    tok = unlock(c)
    r = c.post('/api/manual/cmd', json={'token': tok, 'cmd': 'brake', 'mode': 'apply'})
    assert r.status_code == 200
    assert io.calls[-1] == ('manual', {'cmd': 'brake', 'mode': 'apply'})


def test_new_unlock_invalidates_old_token(env):
    c, m, io, clk = env
    t1 = unlock(c)
    t2 = unlock(c)                       # mode is MANUAL already: re-entry allowed
    assert t1 != t2 and re.fullmatch(r'[0-9a-f]{32}', t2)
    assert c.post('/api/manual/cmd', json={'token': t1, 'cmd': 'steer_center'}).status_code == 403
    assert c.post('/api/manual/cmd', json={'token': t2, 'cmd': 'steer_center'}).status_code == 200


def test_token_expires_after_180s(env):
    c, m, io, clk = env
    tok = unlock(c)
    assert io.manual_active
    clk.t += 170
    assert c.post('/api/manual/cmd', json={'token': tok, 'cmd': 'steer_cancel'}).status_code == 200
    clk.t += 170                         # idle timer restarted by the command
    s = c.get('/api/state').get_json()
    assert s['manual_unlocked'] is True and 9 <= s['manual_expires_in'] <= 10
    assert 'bridge_status' in s
    clk.t += 11
    s = c.get('/api/state').get_json()   # lazy expiry inside GET /api/state
    assert s['manual_unlocked'] is False and 'bridge_status' not in s
    assert io.calls[-1] == ('set_manual', False) and not io.manual_active
    assert s['mode'] == 'MANUAL'         # stays MANUAL until exit
    assert c.post('/api/manual/cmd', json={'token': tok, 'cmd': 'steer_cancel'}).status_code == 403


def test_token_expiry_on_next_request_calls_set_manual_false(env):
    c, m, io, clk = env
    tok = unlock(c)
    clk.t += 181
    r = c.post('/api/manual/heartbeat', json={'token': tok, 'drive': 'fwd'})
    assert r.status_code == 403
    assert ('set_manual', False) in io.calls
    assert not [x for x in io.calls if x[0] == 'manual']


def test_ack_error_needs_pin(env):
    c, m, io, clk = env
    m.st.update(mode='ERROR', allowed=['abort', 'ack_error', 'manual'])
    assert c.post('/api/ack_error', json={}).status_code == 403
    assert c.post('/api/ack_error', json={'pin': '9999'}).status_code == 403
    assert m.calls == []
    assert c.post('/api/ack_error', json={'pin': PIN}).status_code == 200
    assert m.calls == [('ack_error',)]


def test_ack_error_when_no_error_409(env):
    c, m, io, clk = env
    assert c.post('/api/ack_error', json={'pin': PIN}).status_code == 409
    assert m.calls == []


def test_index_has_no_external_urls(env):
    c, m, io, clk = env
    html = INDEX.read_text()
    assert 'http://' not in html and 'https://' not in html
    assert not re.search(r'(src|href)\s*=\s*["\']//', html)
    r = c.get('/')
    assert r.status_code == 200 and b'AEGIS' in r.data


# ------------------------------------------------------------------ decision tests
def test_unlock_refused_while_busy_409(env):
    c, m, io, clk = env
    m.manual_ok = False
    m.st.update(mode='LOOP', busy=True, allowed=['abort'])
    r = c.post('/api/manual/unlock', json={'pin': PIN})
    assert r.status_code == 409
    assert r.get_json()['error'] == "Manual is only available when the AGV is not running a mission."
    assert ('set_manual', True) not in io.calls


def test_unlock_sets_manual(env):
    c, m, io, clk = env
    unlock(c)
    assert m.calls == [('enter_manual',)] and io.calls == [('set_manual', True)]


def test_no_pin_set_refuses(tmp_path):
    m, io = FakeMission(), FakeManualIO()
    c = web.create_app(m, io, write_cfg(tmp_path, pin=''), clock=FakeClock()).test_client()
    m.st.update(mode='ERROR', allowed=['abort', 'ack_error', 'manual'])
    for url in ('/api/manual/unlock', '/api/ack_error'):
        r = c.post(url, json={'pin': ''})
        assert r.status_code == 403
        assert r.get_json()['error'] == "No staff PIN is set. Run set_pin.py."
    assert m.calls == []


def test_missing_config_refuses_pin(tmp_path):
    m, io = FakeMission(), FakeManualIO()
    c = web.create_app(m, io, tmp_path / 'nope.yaml', clock=FakeClock()).test_client()
    assert c.post('/api/manual/unlock', json={'pin': PIN}).status_code == 403


def test_lock_drops_token_keeps_manual_mode(env):
    c, m, io, clk = env
    tok = unlock(c)
    assert c.post('/api/manual/lock').status_code == 200
    assert io.calls[-1] == ('set_manual', False)
    assert c.post('/api/manual/cmd', json={'token': tok, 'cmd': 'steer_center'}).status_code == 403
    assert ('exit_manual',) not in [x[:1] for x in m.calls]


def test_heartbeat_maps_to_hold_commands(env):
    c, m, io, clk = env
    tok = unlock(c)
    io.calls.clear()
    assert c.post('/api/manual/heartbeat', json={'token': tok, 'drive': 'fwd', 'steer': None}).status_code == 200
    assert io.calls == [('manual', {'cmd': 'drive', 'dir': 'fwd', 'hold': True}),
                        ('manual', {'cmd': 'steer_hold', 'dir': 'left', 'hold': False})]
    io.calls.clear()
    c.post('/api/manual/heartbeat', json={'token': tok, 'drive': None, 'steer': 'right', 'grip': 'close'})
    assert io.calls == [('manual', {'cmd': 'drive', 'dir': 'fwd', 'hold': False}),
                        ('manual', {'cmd': 'steer_hold', 'dir': 'right', 'hold': True}),
                        ('manual', {'cmd': 'grip_hold', 'dir': 'close', 'hold': True})]
    io.calls.clear()
    assert c.post('/api/manual/heartbeat', json={'token': tok, 'drive': 'sideways'}).status_code == 400
    assert io.calls == []


def test_manual_cmd_bad_command_400(env):
    c, m, io, clk = env
    tok = unlock(c)
    io.manual = lambda cmd: (False, 'Volts must be a number from 0.8 to 2.2.')
    r = c.post('/api/manual/cmd', json={'token': tok, 'cmd': 'volts', 'v': 9})
    assert r.status_code == 400 and r.get_json()['error'] == 'Volts must be a number from 0.8 to 2.2.'
    assert c.post('/api/manual/cmd', json={'token': tok}).status_code == 400


def test_exit_manual(env):
    c, m, io, clk = env
    tok = unlock(c)
    for bad in ({'at_home': 'yes', 'drum': 'GRIPPED'}, {'at_home': True, 'drum': 'UNKNOWN'},
                {'at_home': True}, {'drum': 'GRIPPED'}):
        assert c.post('/api/manual/exit', json={'token': tok, **bad}).status_code == 400
    r = c.post('/api/manual/exit', json={'token': tok, 'at_home': True, 'drum': 'AT_PICKUP'})
    assert r.status_code == 200
    assert m.calls[-1] == ('exit_manual', True, 'AT_PICKUP')
    assert io.calls[-1] == ('set_manual', False)
    assert c.post('/api/manual/cmd', json={'token': tok, 'cmd': 'steer_center'}).status_code == 403


def test_exit_manual_unknown_position(env):
    c, m, io, clk = env
    tok = unlock(c)
    r = c.post('/api/manual/exit', json={'token': tok, 'at_home': False})
    assert r.status_code == 200 and m.calls[-1] == ('exit_manual', False, 'UNKNOWN')


def test_state_extras_and_never_500(env):
    c, m, io, clk = env
    s = c.get('/api/state').get_json()
    assert s['mode'] == 'IDLE' and s['manual_unlocked'] is False and s['manual_expires_in'] == 0
    assert isinstance(s['server_time'], float) and s['pin_set'] is True
    m.state_raises = True
    r = c.get('/api/state')
    assert r.status_code == 503 and r.get_json()['error'].endswith('.')


def test_bad_json_and_unknown_routes_are_plain_errors(env):
    c, m, io, clk = env
    r = c.post('/api/loop', data='{bad', content_type='application/json')
    assert r.status_code == 400 and 'error' in r.get_json()
    r = c.post('/api/loop', json=[1, 2])
    assert r.status_code == 400
    r = c.get('/api/nothing')
    assert r.status_code == 404 and 'error' in r.get_json()
    r = c.get('/api/loop')
    assert r.status_code == 405 and 'error' in r.get_json()


def test_mission_exception_is_not_500(env):
    c, m, io, clk = env

    def boom(x):
        raise RuntimeError('x')
    m.request_loop = boom
    r = c.post('/api/loop', json={'x': 1, 'confirm': True})
    assert r.status_code == 503 and r.get_json()['error'].endswith('.')


# ------------------------------------------------------------------ set_pin
def test_set_pin_writes_hash_and_keeps_other_keys(tmp_path):
    from stall import set_pin
    p = tmp_path / 'config.yaml'
    p.write_text(yaml.safe_dump({'pin_hash': '', 'port': 8080, 'mask': [0.5, 0.6]}))
    answers = iter(['13579', '13579'])
    assert set_pin.main(config_path=p, getpass_fn=lambda prompt: next(answers), rounds=4) == 0
    cfg = yaml.safe_load(p.read_text())
    assert bcrypt.checkpw(b'13579', cfg['pin_hash'].encode())
    assert cfg['port'] == 8080 and cfg['mask'] == [0.5, 0.6]


@pytest.mark.parametrize('a,b', [('123', '123'), ('1234567', '1234567'), ('12a4', '12a4'), ('1234', '1235')])
def test_set_pin_rejects_bad(tmp_path, a, b):
    from stall import set_pin
    p = tmp_path / 'config.yaml'
    p.write_text(yaml.safe_dump({'pin_hash': '', 'port': 8080, 'mask': None}))
    answers = iter([a, b])
    assert set_pin.main(config_path=p, getpass_fn=lambda prompt: next(answers), rounds=4) != 0
    assert yaml.safe_load(p.read_text())['pin_hash'] == ''


def test_config_file_loads():
    # The shipped template has no PIN; once staff run set_pin.py it holds a hash, so only check shape.
    cfg = web.load_config(Path(web.__file__).parent / 'config.yaml')
    assert isinstance(cfg['pin_hash'], str) and cfg['port'] == 8080 and 'mask' in cfg


def test_pin_set_while_running_is_picked_up(tmp_path):
    from stall import set_pin
    m, io = FakeMission(), FakeManualIO()
    p = write_cfg(tmp_path, pin='')
    c = web.create_app(m, io, p, clock=FakeClock()).test_client()
    assert c.post('/api/manual/unlock', json={'pin': '8642'}).status_code == 403
    answers = iter(['8642', '8642'])
    assert set_pin.main(config_path=p, getpass_fn=lambda prompt: next(answers), rounds=4) == 0
    assert c.post('/api/manual/unlock', json={'pin': '8642'}).status_code == 200


# ------------------------------------------------------------------ fix round 1
def test_heartbeat_seq_drops_stale_beats(env):
    c, m, io, clk = env
    tok = unlock(c)
    io.calls.clear()
    assert c.post('/api/manual/heartbeat', json={'token': tok, 'seq': 5, 'drive': None}).status_code == 200
    n = len(io.calls)
    r = c.post('/api/manual/heartbeat', json={'token': tok, 'seq': 4, 'drive': 'fwd'})   # late, older
    assert r.status_code == 200 and r.get_json().get('stale') is True
    r = c.post('/api/manual/heartbeat', json={'token': tok, 'seq': 5, 'drive': 'fwd'})   # duplicate
    assert r.get_json().get('stale') is True
    assert len(io.calls) == n
    assert c.post('/api/manual/heartbeat', json={'token': tok, 'seq': 6, 'drive': 'fwd'}).status_code == 200
    assert io.calls[-1] == ('manual', {'cmd': 'drive', 'dir': 'fwd', 'hold': True})
    for bad in ('7', -1, True, 1.5):
        assert c.post('/api/manual/heartbeat', json={'token': tok, 'seq': bad, 'drive': None}).status_code == 400


def test_heartbeat_seq_resets_with_new_token(env):
    c, m, io, clk = env
    tok = unlock(c)
    c.post('/api/manual/heartbeat', json={'token': tok, 'seq': 50, 'drive': None})
    tok2 = unlock(c)
    io.calls.clear()
    assert c.post('/api/manual/heartbeat', json={'token': tok2, 'seq': 1, 'drive': 'rev'}).get_json().get('stale') is None
    assert io.calls == [('manual', {'cmd': 'drive', 'dir': 'rev', 'hold': True})]


def test_heartbeat_refuses_direction_switch_without_release(env):
    c, m, io, clk = env
    tok = unlock(c)
    assert c.post('/api/manual/heartbeat', json={'token': tok, 'drive': 'fwd'}).status_code == 200
    io.calls.clear()
    r = c.post('/api/manual/heartbeat', json={'token': tok, 'drive': 'rev'})
    assert r.status_code == 409 and r.get_json()['error'].endswith('.')
    # the refused switch stops the held drive instead of leaving it running
    assert io.calls == [('manual', {'cmd': 'drive', 'dir': 'fwd', 'hold': False})]
    assert c.post('/api/manual/heartbeat', json={'token': tok, 'drive': None}).status_code == 200
    assert c.post('/api/manual/heartbeat', json={'token': tok, 'drive': 'rev'}).status_code == 200


def test_bridge_status_is_json_safe(env):
    c, m, io, clk = env
    unlock(c)
    io.status = lambda: {'steer_angle_deg': float('nan'), 'throttle_v': float('inf'), 'obj': object(),
                         'direction': 'forward', 'n': 3, 'b': True, 'none': None, 7: 'x',
                         'lst': [1, object()], 'nested': {'a': 1}}
    r = c.get('/api/state')
    assert r.status_code == 200
    b = r.get_json()['bridge_status']
    assert b == {'steer_angle_deg': None, 'throttle_v': None, 'direction': 'forward', 'n': 3, 'b': True,
                 'none': None}

    def boom():
        raise RuntimeError('x')
    io.status = boom
    assert c.get('/api/state').get_json()['bridge_status'] == {}
    io.status = lambda: 'not a dict'
    assert c.get('/api/state').get_json()['bridge_status'] == {}


@pytest.mark.parametrize('tok', [123, ['a'], 'é' * 32, 'ABCDEF' + '0' * 26, 'a' * 31, None, {'x': 1}])
def test_bad_token_format_403(env, tok):
    c, m, io, clk = env
    unlock(c)
    for url in ('/api/manual/cmd', '/api/manual/heartbeat', '/api/manual/exit'):
        r = c.post(url, json={'token': tok, 'cmd': 'steer_center', 'at_home': False})
        assert r.status_code == 403, (url, tok)


def test_motion_commands_mark_pose_unknown(env):
    c, m, io, clk = env
    tok = unlock(c)
    m.calls.clear()
    for cmd in ({'cmd': 'brake', 'mode': 'apply'}, {'cmd': 'speed', 'pct': 10}, {'cmd': 'volts', 'v': 1.6},
                {'cmd': 'steer_cancel'}, {'cmd': 'estop'}, {'cmd': 'drive', 'dir': 'fwd', 'hold': False},
                {'cmd': 'steer_zero', 'confirm': True}):
        assert c.post('/api/manual/cmd', json={'token': tok, **cmd}).status_code == 200
    c.post('/api/manual/heartbeat', json={'token': tok, 'drive': None, 'steer': None})
    assert ('moved',) not in m.calls
    for cmd in ({'cmd': 'drive', 'dir': 'fwd'}, {'cmd': 'steer_goto', 'deg': 5}, {'cmd': 'steer_center'},
                {'cmd': 'steer_timed', 'dir': 'left', 'secs': 1}, {'cmd': 'grip_timed', 'dir': 'open', 'secs': 1},
                {'cmd': 'grip_hold', 'dir': 'close'}, {'cmd': 'steer_hold', 'dir': 'left'}):
        m.calls.clear()
        assert c.post('/api/manual/cmd', json={'token': tok, **cmd}).status_code == 200
        assert m.calls == [('moved',)], cmd
    m.calls.clear()
    c.post('/api/manual/heartbeat', json={'token': tok, 'grip': 'open'})
    assert m.calls == [('moved',)]


def test_refused_motion_command_does_not_mark(env):
    c, m, io, clk = env
    tok = unlock(c)
    m.calls.clear()
    io.manual = lambda cmd: (False, 'Manual controls are locked. Staff: unlock Manual first.')
    c.post('/api/manual/cmd', json={'token': tok, 'cmd': 'drive', 'dir': 'fwd'})
    assert ('moved',) not in m.calls


def test_heartbeat_with_real_mission_makes_pose_unknown(tmp_path):
    clk = FakeClock()
    fio = FakeIO(clk, yaw=90.0)
    st = StallState(mode='IDLE', pose='HOME', drum='AT_PICKUP', lane_axis_imu=0.0, home_imu=90.0,
                    pose_confirmed=True)
    m = Mission(fio, lambda on_line: FakeRunner(fio), tmp_path / 's.json', clk, clk.sleep, initial=st)
    io = FakeManualIO()
    c = web.create_app(m, io, write_cfg(tmp_path), clock=clk).test_client()
    tok = unlock(c)
    assert c.get('/api/state').get_json()['pose'] == 'HOME'
    c.post('/api/manual/heartbeat', json={'token': tok, 'seq': 1, 'drive': 'fwd'})
    s = c.get('/api/state').get_json()
    assert s['mode'] == 'MANUAL' and s['pose'] == 'UNKNOWN'


def test_park_allowed_and_accepted_during_running_loop(tmp_path):
    clk = FakeClock()
    fio = FakeIO(clk, yaw=90.0)
    st = StallState(mode='IDLE', pose='HOME', drum='AT_PICKUP', lane_axis_imu=0.0, home_imu=90.0,
                    pose_confirmed=True)
    m = Mission(fio, lambda on_line: FakeRunner(fio), tmp_path / 's.json', clk, clk.sleep, initial=st)
    c = web.create_app(m, fio, write_cfg(tmp_path), clock=clk).test_client()
    assert c.post('/api/loop', json={'x': 3, 'confirm': True}).status_code == 200
    s = c.get('/api/state').get_json()
    assert s['busy'] and s['mode'] == 'LOOP' and 'park' in s['allowed'] and 'loop' not in s['allowed']
    r = c.post('/api/park', json={'confirm': True})
    assert r.status_code == 200 and r.get_json()['message'] == MESSAGES['park_requested']
    assert c.post('/api/park', json={'confirm': True}).status_code == 409   # already going home


def test_lock_during_slow_unlock_leaves_controls_locked(env):
    """Token change + io.set_manual are one critical section: a Lock racing an Unlock can never
    end with the controls live and no token."""
    import threading
    import time as _t
    c, m, io, clk = env
    app = c.application
    orig = io.set_manual

    def slow(active):
        if active:
            _t.sleep(0.3)
        orig(active)
    io.set_manual = slow
    t = threading.Thread(target=lambda: app.test_client().post('/api/manual/unlock', json={'pin': PIN}))
    t.start()
    _t.sleep(0.1)                          # unlock is inside set_manual(True) now
    app.test_client().post('/api/manual/lock')
    t.join()
    s = c.get('/api/state').get_json()
    assert s['manual_unlocked'] is False and io.manual_active is False


def test_config_header_kept_from_file(tmp_path):
    p = tmp_path / 'c.yaml'
    p.write_text('# my header line\n# second\npin_hash: \'\'\nport: 8080\nmask: null\n')
    cfg = web.load_config(p)
    cfg['mask'] = [0.5]
    web.save_config(p, cfg)
    text = p.read_text()
    assert text.startswith('# my header line\n# second\n')
    assert web.load_config(p)['mask'] == [0.5]
    assert 'Stall supervisor settings' not in Path(web.__file__).read_text()


def test_page_hold_safety_hooks_present():
    """Static check of the page's hold-to-run safety paths (no browser in the test env)."""
    html = INDEX.read_text()
    assert "window.addEventListener('pointerup'" in html
    assert "window.addEventListener('pointercancel'" in html
    assert 'seq: ++hbSeq' in html
    assert 'if (holds[g]) return;' in html                       # no direct direction switch
    assert 'hbFails >= 3' in html
    assert 'if (fails >= 2) releaseAll(false);' in html
    assert "function openM(id) { releaseAll(true);" in html


def test_ack_error_reply_follows_new_state(env):
    c, m, io, clk = env
    m.st.update(mode='ERROR', allowed=['abort', 'ack_error', 'manual'])

    def ack():
        m.st.update(mode='ABORTED', allowed=['abort', 'loop', 'manual'],
                    message='Stopped. Press Loop to start again.')
    m.ack_error = ack
    r = c.post('/api/ack_error', json={'pin': PIN})
    assert r.status_code == 200
    assert r.get_json()['message'] == 'Error cleared. Stopped. Press Loop to start again.'
    assert 'Park' not in r.get_json()['message']


def test_index_texts():
    html = INDEX.read_text()
    assert 'Calibrate with nothing within 1 m of the AGV, away from stall furniture.' in html
    assert 'Already parked at Home.' in html
    assert 'open Manual (PIN)' in html
