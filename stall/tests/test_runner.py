import os
import sys
import time

from stall.runner import StepRunner


def _wait(r, limit=5.0):
    end = time.time() + limit
    while time.time() < end:
        res = r.poll()
        if res[0]:
            return res
        time.sleep(0.02)
    raise AssertionError("runner did not finish")


def _wait_line(lines, limit):
    end = time.time() + limit
    while not lines:
        assert time.time() < end, "tool printed nothing"
        time.sleep(0.02)


def _alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    try:
        with open(f"/proc/{pid}/stat") as f:
            return f.read().rsplit(")", 1)[1].split()[0] != "Z"
    except OSError:
        return False


def test_collects_output_and_exit(tmp_path):
    (tmp_path / "ok.py").write_text("print('hello')\nprint('world')\nraise SystemExit(3)\n")
    lines = []
    r = StepRunner(str(tmp_path), lines.append)
    assert not r.running
    r.start(["ok.py"], 5)
    fin, out, code = _wait(r)
    assert fin and code == 3
    assert "hello" in out and "world" in out
    assert [l.strip() for l in lines] == ["hello", "world"]
    assert not r.running


def test_timeout_kills_group(tmp_path):
    (tmp_path / "hang.py").write_text(
        "import subprocess, time, sys\n"
        "c = subprocess.Popen(['sleep', '30'])\n"
        "print(c.pid, flush=True)\n"
        "time.sleep(30)\n"
    )
    lines = []
    r = StepRunner(str(tmp_path), lines.append)
    r.start(["hang.py"], 4.0)
    t0 = time.time()
    _wait_line(lines, 10)      # interpreter start-up on the Pi can take > 1 s
    fin, out, code = _wait(r, 15)
    assert time.time() - t0 < 12
    assert fin and code is None
    assert out.endswith("\nRUNNER: timeout")
    child = int(out.split()[0])
    time.sleep(0.2)
    assert not _alive(child)
    assert not r.running


def test_stop_sigint_lets_finally_run(tmp_path):
    (tmp_path / "fin.py").write_text(
        "import time\n"
        "try:\n"
        "    print('READY', flush=True)\n"
        "    time.sleep(30)\n"
        "finally:\n"
        "    time.sleep(0.5)\n"
        "    print('STOPPED', flush=True)\n"
    )
    lines = []
    r = StepRunner(str(tmp_path), lines.append)
    r.start(["fin.py"], 30)
    end = time.time() + 5
    while not any("READY" in l for l in lines) and time.time() < end:
        time.sleep(0.02)
    r.stop(grace=3.0)
    fin, out, code = r.poll()
    assert fin
    assert "STOPPED" in out


def test_stop_sigkill_after_grace(tmp_path):
    (tmp_path / "stub.py").write_text(
        "import signal, time\n"
        "signal.signal(signal.SIGINT, signal.SIG_IGN)\n"
        "import os\n"
        "print('READY', flush=True)\n"
        "print(os.getpid(), flush=True)\n"
        "time.sleep(30)\n"
    )
    lines = []
    r = StepRunner(str(tmp_path), lines.append)
    r.start(["stub.py"], 30)
    end = time.time() + 5
    while len(lines) < 2 and time.time() < end:
        time.sleep(0.02)
    t0 = time.time()
    r.stop(grace=0.5)
    assert time.time() - t0 < 3
    assert 0.4 < time.time() - t0
    fin, out, code = r.poll()
    assert fin and not r.running
    assert code == -9
    assert not _alive(int(out.split()[-1]))


def test_stop_idempotent(tmp_path):
    r = StepRunner(str(tmp_path), lambda l: None)
    r.stop()  # never started
    (tmp_path / "s.py").write_text("import time\ntime.sleep(30)\n")
    r.start(["s.py"], 30)
    time.sleep(0.3)
    r.stop(grace=1.0)
    r.stop(grace=1.0)
    assert not r.running
    assert r.poll()[0]


def test_concurrent_stop_during_poll(tmp_path):
    import threading
    (tmp_path / "s.py").write_text("import time\ntime.sleep(30)\n")
    r = StepRunner(str(tmp_path), lambda l: None)
    r.start(["s.py"], 30)
    time.sleep(0.3)
    threading.Thread(target=r.stop, kwargs={"grace": 1.0}).start()
    fin, out, code = _wait(r)
    assert fin


_ORPHAN = ("import subprocess\n"
           "c = subprocess.Popen(['sleep', '30'])\n"
           "print(c.pid, flush=True)\n")


def test_orphan_child_killed_by_poll(tmp_path):
    (tmp_path / "o.py").write_text(_ORPHAN)
    r = StepRunner(str(tmp_path), lambda l: None)
    r.start(["o.py"], 30)
    fin, out, code = _wait(r)
    assert fin and code == 0
    time.sleep(0.1)
    assert not _alive(int(out.split()[0]))


def test_orphan_child_killed_by_stop(tmp_path):
    (tmp_path / "o.py").write_text(_ORPHAN)
    lines = []
    r = StepRunner(str(tmp_path), lines.append)
    r.start(["o.py"], 30)
    _wait_line(lines, 10)
    time.sleep(1.0)  # leader has exited, child alive
    r.stop(grace=1.0)
    fin, out, code = r.poll()
    assert fin
    assert not _alive(int(out.split()[0]))


def test_sigint_default_even_if_supervisor_ignores(tmp_path):
    import signal
    (tmp_path / "fin.py").write_text(
        "import time\n"
        "try:\n"
        "    print('READY', flush=True)\n"
        "    time.sleep(30)\n"
        "finally:\n"
        "    print('STOPPED', flush=True)\n"
    )
    lines = []
    old = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        r = StepRunner(str(tmp_path), lines.append)
        r.start(["fin.py"], 30)
    finally:
        signal.signal(signal.SIGINT, old)
    end = time.time() + 5
    while not any("READY" in l for l in lines) and time.time() < end:
        time.sleep(0.02)
    r.stop(grace=3.0)
    assert "STOPPED" in r.poll()[1]
