"""Run one step tool as a subprocess, with timeout and safe stop.

Tools are started as `python3 <argv>` in their own process group. stop()
sends SIGINT first so the tool's own `finally` block can stop the AGV, and
only sends SIGKILL after a grace period. Thread-safe for one mission thread
(start/poll) plus any thread calling stop().
"""
import os
import signal
import subprocess
import sys
import threading
import time
from typing import Callable, Optional, Tuple


class StepRunner:
    def __init__(self, cwd: str, on_line: Callable[[str], None]):
        self._cwd = cwd
        self._on_line = on_line
        self._lock = threading.Lock()
        self._stop_lock = threading.Lock()
        self._proc: Optional[subprocess.Popen] = None
        self._reader: Optional[threading.Thread] = None
        self._lines: list = []
        self._deadline = 0.0
        self._timed_out = False

    @property
    def running(self) -> bool:
        with self._lock:
            p = self._proc
        if p is None or p.returncode is not None:
            return False
        return (not self._exited(p)) or bool(self._members(p.pid))

    @staticmethod
    def _exited(proc) -> bool:
        """True once the leader has exited, WITHOUT reaping it (so its pid,
        which is also the pgid, cannot be reused while we still signal it)."""
        if proc.returncode is not None:
            return True
        try:
            r = os.waitid(os.P_PID, proc.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
        except ChildProcessError:
            return True
        return r is not None

    @staticmethod
    def _members(pgid: int) -> list:
        """Live (non-zombie) processes in process group pgid."""
        out = []
        for name in os.listdir("/proc"):
            if not name.isdigit():
                continue
            try:
                with open(f"/proc/{name}/stat") as f:
                    rest = f.read().rsplit(")", 1)[1].split()
            except (OSError, IndexError):
                continue
            if rest[0] != "Z" and int(rest[2]) == pgid:
                out.append(int(name))
        return out

    def start(self, argv, timeout: float) -> None:
        if self.running:
            raise RuntimeError("a step is already running")
        env = dict(os.environ, PYTHONUNBUFFERED="1")
        proc = subprocess.Popen(
            [sys.executable, *argv], cwd=self._cwd,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            start_new_session=True, env=env,
            preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        lines: list = []
        reader = threading.Thread(target=self._read, args=(proc, lines), daemon=True)
        with self._lock:
            self._proc = proc
            self._reader = reader
            self._lines = lines
            self._deadline = time.monotonic() + timeout
            self._timed_out = False
        reader.start()

    def _read(self, proc, lines) -> None:
        try:
            for line in proc.stdout:
                lines.append(line)
                try:
                    self._on_line(line.rstrip("\n"))
                except Exception:
                    pass
        except (ValueError, OSError):
            pass

    def poll(self) -> Tuple[bool, str, Optional[int]]:
        with self._lock:
            proc, reader, lines = self._proc, self._reader, self._lines
            deadline = self._deadline
        if proc is None:
            return True, "", None
        exited = self._exited(proc)
        if not exited and time.monotonic() > deadline:
            with self._lock:
                self._timed_out = True
            self.stop()
            exited = True
        if not exited:
            return False, "".join(lines), None
        if proc.returncode is None and self._members(proc.pid):
            self.stop()  # leader gone but children survive: clean the group
        proc.wait()
        if reader is not None:
            reader.join(timeout=2.0)
        out = "".join(lines)
        with self._lock:
            timed_out = self._timed_out
        if timed_out:
            return True, out + "\nRUNNER: timeout", None
        return True, out, proc.returncode

    def stop(self, grace: float = 3.0) -> None:
        with self._lock:
            proc = self._proc
        if proc is None:
            return
        with self._stop_lock:
            if proc.returncode is not None:
                return  # already reaped; pgid may be reused, never signal
            pgid = proc.pid  # start_new_session makes pid the group id
            # The leader stays unreaped (zombie) until the group is clean,
            # so pgid cannot belong to anyone else here.
            self._signal(pgid, signal.SIGINT)
            self._wait_group_gone(proc, grace)
            if self._members(pgid):
                self._signal(pgid, signal.SIGKILL)
                self._wait_group_gone(proc, 5.0)
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                pass

    def _wait_group_gone(self, proc, limit: float) -> None:
        end = time.monotonic() + limit
        while time.monotonic() < end:
            if not self._members(proc.pid):
                return
            time.sleep(0.02)

    @staticmethod
    def _signal(pgid: int, sig) -> None:
        try:
            os.killpg(pgid, sig)
        except (ProcessLookupError, PermissionError):
            pass
