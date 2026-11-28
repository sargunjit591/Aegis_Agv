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
        return p is not None and p.poll() is None

    def start(self, argv, timeout: float) -> None:
        if self.running:
            raise RuntimeError("a step is already running")
        env = dict(os.environ, PYTHONUNBUFFERED="1")
        proc = subprocess.Popen(
            [sys.executable, *argv], cwd=self._cwd,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            start_new_session=True, env=env)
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
        if proc.poll() is None and time.monotonic() > deadline:
            with self._lock:
                self._timed_out = True
            self.stop()
        if proc.poll() is None:
            return False, "".join(lines), None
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
            if proc.poll() is not None:
                return  # already exited; never signal a possibly reused pgid
            pgid = proc.pid  # start_new_session makes pid the group id
            self._signal(pgid, signal.SIGINT)
            try:
                proc.wait(timeout=grace)
            except subprocess.TimeoutExpired:
                pass
            # SIGKILL whatever is left in the group (leader or stray children).
            self._signal(pgid, signal.SIGKILL)
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                pass

    @staticmethod
    def _signal(pgid: int, sig) -> None:
        try:
            os.killpg(pgid, sig)
        except (ProcessLookupError, PermissionError):
            pass
