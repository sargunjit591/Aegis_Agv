"""End to end: the --mock supervisor (FakeRunner + FakeIO, real clock) behind the real web app."""
import json
import sys
import threading
import time
from pathlib import Path
import urllib.request

import pytest
from werkzeug.serving import make_server

from stall import stall_supervisor


def call(base, path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(base + path, data=data, headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def wait_for(base, pred, timeout):
    t0, s = time.time(), None
    while time.time() - t0 < timeout:
        s = call(base, '/api/state')[1]
        if pred(s):
            return s
        time.sleep(0.1)
    raise AssertionError('timeout; last state %r' % (s,))


@pytest.fixture
def sup(tmp_path):
    app, mission, stop = stall_supervisor.build_mock(tmp_path)
    srv = make_server('127.0.0.1', 0, app, threaded=True)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield 'http://127.0.0.1:%d' % srv.server_port
    srv.shutdown()
    stop()


def test_mock_end_to_end(sup):
    s = call(sup, '/api/state')[1]
    assert s['mode'] == 'IDLE' and s['pose'] == 'HOME'
    code, _ = call(sup, '/api/loop', {'x': 2, 'confirm': True})
    assert code == 200
    s = wait_for(sup, lambda s: s['mode'] == 'IDLE', 60)
    assert s['pose'] == 'HOME'
    assert s['cycle'] == 2 and s['cycles_total'] == 2


def test_mock_never_imports_rclpy(tmp_path):
    import subprocess
    code = ('import sys; from stall import stall_supervisor as m; '
            'app, mission, stop = m.build_mock(sys.argv[1]); stop(); '
            "sys.exit(1 if 'rclpy' in sys.modules else 0)")
    assert subprocess.run([sys.executable, '-c', code, str(tmp_path)], cwd=str(Path(__file__).parents[2])).returncode == 0


def test_mock_abort(sup):
    assert call(sup, '/api/loop', {'x': 3, 'confirm': True})[0] == 200
    wait_for(sup, lambda s: s['mode'] == 'LOOP' and s['step'], 10)
    assert call(sup, '/api/abort', {})[0] == 200
    wait_for(sup, lambda s: s['mode'] == 'ABORTED', 10)


# ---- shutdown order, fallback, mask ------------------------------------------------------------
from stall.fakes import FakeClock, FakeIO
from stall.state import StallState, boot_restore, load_state


class StopIO(FakeIO):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.manual_on = False
        self.on_mask = None

    def start(self):
        self.log.append(('io_start',))

    def stop(self):
        self.log.append(('io_stop',))

    def manual_active(self):
        return self.manual_on

    def manual(self, cmd):
        self.log.append(('manual', cmd['cmd']))
        return True, 'ok'


def real_with(tmp_path, io):
    def fac(on_mask):
        io.on_mask = on_mask
        return io
    cfg = stall_supervisor.ensure_config(tmp_path / 'config.yaml')
    out = stall_supervisor.build_real(cfg, io_factory=fac, state_path=tmp_path / 's.json', imu_wait_s=0.5)
    return out, cfg


@pytest.mark.parametrize('manual', [False, True])
def test_stop_estops_before_io_stop(tmp_path, monkeypatch, manual):
    monkeypatch.setattr(stall_supervisor, 'STOP_SETTLE_S', 0.01)
    io = StopIO(FakeClock())
    io.manual_on = manual
    (app, mission, stop), _ = real_with(tmp_path, io)
    stop()
    evs = [e[:2] if e[0] == 'manual' else e[:1] + (e[1:2] if e[0] == 'estop' else ()) for e in io.log]
    assert ('estop', True) in evs and ('io_stop',) in evs
    assert evs.index(('estop', True)) < evs.index(('io_stop',))
    if manual:
        assert ('manual', 'estop') in evs and evs.index(('manual', 'estop')) < evs.index(('io_stop',))


def test_startup_failure_serves_safe_error(tmp_path):
    def boom(on_mask):
        raise RuntimeError('rclpy init failed\nmore')
    cfg = stall_supervisor.ensure_config(tmp_path / 'config.yaml')
    app, mission, stop = stall_supervisor.build_real_or_fallback(cfg, io_factory=boom,
                                                                 state_path=tmp_path / 's.json')
    c = app.test_client()
    s = c.get('/api/state').get_json()
    assert s['mode'] == 'ERROR' and s['allowed'] == ['abort']
    assert s['message'] == "The AGV software could not start: rclpy init failed. Staff: restart the AGV."
    assert c.post('/api/loop', json={'x': 1, 'confirm': True}).status_code == 409
    assert c.post('/api/abort', json={}).status_code == 200
    stop()


def test_mask_reaches_mission_and_keeps_pin(tmp_path):
    io = StopIO(FakeClock())
    (app, mission, stop), cfg = real_with(tmp_path, io)
    import yaml
    d = yaml.safe_load(open(cfg)); d['pin_hash'] = 'HASH'; open(cfg, 'w').write(yaml.safe_dump(d))
    mask = [[0.0, 0.5], [10.0, 0.5]]
    io.on_mask(mask)
    assert mission._mask == mask
    d = yaml.safe_load(open(cfg))
    assert d['mask'] == mask and d['pin_hash'] == 'HASH'
    open(cfg, 'w').write('{{ not yaml')
    io.on_mask([[1.0, 1.0]])
    assert mission._mask == [[1.0, 1.0]]
    assert open(cfg).read() == '{{ not yaml'          # unreadable config is never overwritten
    stop()


def test_shutdown_while_idle_at_home_boots_home(tmp_path, monkeypatch):
    monkeypatch.setattr(stall_supervisor, 'STOP_SETTLE_S', 0.01)
    from stall.state import save_state
    save_state(StallState(mode='IDLE', pose='HOME', drum='AT_PICKUP'), tmp_path / 's.json')
    io = StopIO(FakeClock())
    (app, mission, stop), _ = real_with(tmp_path, io)
    assert mission.state()['mode'] == 'IDLE'
    assert ('estop', True) not in io.log
    stop()
    assert ('estop', True) in io.log
    s = boot_restore(load_state(tmp_path / 's.json'), 90.0)
    assert (s.mode, s.pose) == ('IDLE', 'HOME')


def test_boot_error_publishes_estop(tmp_path):
    io = StopIO(FakeClock())                       # no saved state -> ERROR
    (app, mission, stop), _ = real_with(tmp_path, io)
    assert mission.state()['mode'] == 'ERROR'
    assert ('estop', True) in io.log
    assert io.log.index(('io_start',)) < [e[:2] for e in io.log].index(('estop', True))
    stop()


@pytest.mark.parametrize('bad', [[0.5] * 359, ['a'] * 360, 'x', [[0.0, 0.5]], [float('nan')] * 360,
                                 [True] * 360])
def test_bad_config_mask_falls_back(tmp_path, bad):
    import yaml
    from stall.mission import DEFAULT_FRONT_MASK
    cfg = stall_supervisor.ensure_config(tmp_path / 'config.yaml')
    d = yaml.safe_load(open(cfg)) or {}
    d['mask'] = bad
    open(cfg, 'w').write(yaml.safe_dump(d))
    io = StopIO(FakeClock())
    (app, mission, stop), _ = real_with(tmp_path, io)
    assert mission._mask == DEFAULT_FRONT_MASK
    stop()


def test_good_config_mask_used(tmp_path):
    import yaml
    cfg = stall_supervisor.ensure_config(tmp_path / 'config.yaml')
    d = yaml.safe_load(open(cfg)) or {}
    d['mask'] = [0.4] * 359 + [float('inf')]
    open(cfg, 'w').write(yaml.safe_dump(d))
    io = StopIO(FakeClock())
    (app, mission, stop), _ = real_with(tmp_path, io)
    assert mission._mask == [0.4] * 359 + [float('inf')]
    stop()
