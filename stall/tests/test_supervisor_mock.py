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
    t0 = time.time()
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
