"""Web app for the stall demo (spec sections 11-12): Flask API + one local page.

The server is the authority: the page only shows what /api/state says and sends
requests; every request is checked here (and again by Mission / RosIO).

create_app(mission, io, config_path, clock) -> Flask
  mission: stall.mission.Mission (state, request_loop, request_park, request_abort,
           ack_error, enter_manual, exit_manual)
  io:      stall.ros_io.RosIO (manual_active, set_manual, manual, status)
Errors are JSON {"error": "<plain sentence>"}: 400 bad request, 403 wrong PIN /
missing or expired token, 423 locked out, 409 not allowed now, 503 internal.
Never 500.
"""
import hmac
import logging
import os
import re
import secrets
import threading
import time
from pathlib import Path
from typing import Callable, Optional

import bcrypt
import yaml
from flask import Flask, jsonify, request, send_file
from werkzeug.exceptions import HTTPException

log = logging.getLogger('stall.web')

WEB_DIR = Path(__file__).parent / 'web'
CONFIG_PATH = Path(__file__).parent / 'config.yaml'
DEFAULT_CONFIG = {'pin_hash': '', 'port': 8080, 'mask': None}
CONFIG_HEADER = ("# Stall supervisor settings.\n"
                 "# pin_hash: bcrypt hash of the staff PIN. Set it with: python3 -m stall.set_pin\n"
                 "#           (empty = no PIN: Manual and clearing errors are refused).\n"
                 "# port: web page port.  mask: recorded front-lidar outline (null = 0.6 m blanket).\n")

TOKEN_IDLE_S = 180.0
MAX_WRONG = 5
LOCKOUT_S = 60.0
DRUMS = ('GRIPPED', 'AT_PICKUP', 'IN_LANE')

MSG = {
    'bad_request': "The request was not understood.",
    'confirm': "Please confirm first.",
    'bad_loop': "Choose a loop count from 1 to 5.",
    'no_pin': "No staff PIN is set. Run set_pin.py.",
    'wrong_pin': "That PIN is not right.",
    'locked_out': "Too many wrong PINs. Try again in {s} seconds.",
    'no_token': "Manual is locked. Staff: enter the PIN to unlock it.",
    'manual_busy': "Manual is only available when the AGV is not running a mission.",
    'no_error': "There is no error to clear.",
    'error_cleared': "Error cleared. Press Park to send the AGV home.",
    'stopped': "Stopped.",
    'unlocked': "Manual unlocked.",
    'locked': "Manual locked.",
    'exited': "Left Manual.",
    'bad_exit': "Choose whether the AGV is at Home, and where the drum is.",
    'bad_hold': "That hold command was not understood.",
    'internal': "The supervisor hit an unexpected problem. Try again; if it keeps happening, "
                "staff: restart the supervisor.",
    'not_found': "That page does not exist.",
    'method': "That request type is not allowed here.",
}


# ------------------------------------------------------------------ config
def load_config(path) -> dict:
    """Config with defaults filled in. Missing or unreadable file -> defaults (no PIN)."""
    cfg = dict(DEFAULT_CONFIG)
    try:
        with open(path) as f:
            d = yaml.safe_load(f)
        if isinstance(d, dict):
            cfg.update(d)
    except Exception:
        pass
    if not isinstance(cfg.get('pin_hash'), str):
        cfg['pin_hash'] = ''
    return cfg


def save_config(path, cfg: dict) -> None:
    """Atomic write (tmp + os.replace), keeping the header comment."""
    path = Path(path)
    tmp = path.with_name(path.name + '.tmp')
    with open(tmp, 'w') as f:
        f.write(CONFIG_HEADER)
        yaml.safe_dump(cfg, f, default_flow_style=None, sort_keys=False)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


# ------------------------------------------------------------------ security
class _Security:
    """PIN check with lockout, and the single Manual session token."""

    def __init__(self, config_path, clock: Callable[[], float]):
        self._cfg_path = config_path
        self._clock = clock
        self._pin_lock = threading.Lock()
        self._tok_lock = threading.Lock()
        self._wrong = 0
        self._locked_until = 0.0
        self._token: Optional[str] = None
        self._last = 0.0
        self._cfg_key = None
        self._cfg_hash = ''

    def pin_hash(self) -> str:
        """Re-read when the file changes, so set_pin works without a restart."""
        try:
            st = os.stat(self._cfg_path)
            key = (st.st_mtime_ns, st.st_size)
        except OSError:
            return ''
        if key != self._cfg_key:
            self._cfg_hash = load_config(self._cfg_path)['pin_hash']
            self._cfg_key = key
        return self._cfg_hash

    def lockout_left(self) -> float:
        return max(0.0, self._locked_until - self._clock())

    def check_pin(self, pin):
        """-> None if the PIN is right, else (status, message)."""
        h = self.pin_hash()
        if not h:
            return 403, MSG['no_pin']
        with self._pin_lock:
            left = self.lockout_left()
            if left > 0:
                return 423, MSG['locked_out'].format(s=int(left + 0.999))
            ok = False
            if isinstance(pin, str) and re.fullmatch(r'\d{4,6}', pin):
                try:
                    ok = bcrypt.checkpw(pin.encode(), h.encode())
                except Exception:
                    ok = False
            if ok:
                self._wrong = 0
                return None
            self._wrong += 1
            if self._wrong >= MAX_WRONG:
                self._wrong = 0
                self._locked_until = self._clock() + LOCKOUT_S
                return 423, MSG['locked_out'].format(s=int(LOCKOUT_S))
            return 403, MSG['wrong_pin']

    def new_token(self) -> str:
        with self._tok_lock:
            self._token = secrets.token_hex(16)
            self._last = self._clock()
            return self._token

    def drop_token(self) -> None:
        with self._tok_lock:
            self._token = None

    def expire(self) -> bool:
        """Drop an idle token. True if it expired just now (caller locks the controls)."""
        with self._tok_lock:
            if self._token is not None and self._clock() - self._last > TOKEN_IDLE_S:
                self._token = None
                return True
            return False

    def touch(self, token) -> bool:
        """Valid token -> restart its idle timer, True."""
        with self._tok_lock:
            if (self._token is None or not isinstance(token, str)
                    or not hmac.compare_digest(token, self._token)):
                return False
            self._last = self._clock()
            return True

    def expires_in(self) -> float:
        with self._tok_lock:
            if self._token is None:
                return 0.0
            return max(0.0, TOKEN_IDLE_S - (self._clock() - self._last))

    @property
    def unlocked(self) -> bool:
        with self._tok_lock:
            return self._token is not None


def _manual_active(io) -> bool:
    try:
        v = getattr(io, 'manual_active', False)
        return bool(v() if callable(v) else v)
    except Exception:
        return False


# ------------------------------------------------------------------ app
def create_app(mission, io, config_path=CONFIG_PATH, clock: Callable[[], float] = time.monotonic) -> Flask:
    app = Flask(__name__, static_folder=None)
    sec = _Security(config_path, clock)

    def err(status: int, msg: str):
        return jsonify(error=msg), status

    def ok(msg: str = 'ok', **kw):
        return jsonify(ok=True, message=msg, **kw), 200

    def body():
        d = request.get_json(silent=True)
        return d if isinstance(d, dict) else None

    def lock_controls():
        try:
            io.set_manual(False)
        except Exception:
            log.exception('set_manual(False) failed')

    def expire():
        if sec.expire():
            log.info('Manual token expired after %.0f s idle; controls locked', TOKEN_IDLE_S)
            lock_controls()

    @app.errorhandler(HTTPException)
    def _http(e):
        msg = {404: MSG['not_found'], 405: MSG['method']}.get(e.code, MSG['bad_request'])
        return err(e.code or 400, msg)

    @app.errorhandler(Exception)
    def _any(e):
        log.exception('web request failed')
        return err(503, MSG['internal'])

    # ---------------------------------------------------------- page + state
    @app.get('/')
    def index():
        r = send_file(WEB_DIR / 'index.html', mimetype='text/html')
        r.headers['Cache-Control'] = 'no-store'
        return r

    @app.get('/api/state')
    def state():
        expire()
        try:
            s = dict(mission.state())
        except Exception:
            log.exception('mission.state failed')
            return err(503, MSG['internal'])
        unlocked = sec.unlocked
        s.update(manual_unlocked=unlocked, manual_expires_in=round(sec.expires_in(), 1),
                 server_time=time.time(), pin_set=bool(sec.pin_hash()),
                 pin_lockout_s=round(sec.lockout_left(), 1))
        if unlocked:
            try:
                s['bridge_status'] = dict(io.status() or {})
            except Exception:
                s['bridge_status'] = {}
        r = jsonify(s)
        r.headers['Cache-Control'] = 'no-store'
        return r

    # ---------------------------------------------------------- automatic
    @app.post('/api/loop')
    def loop():
        expire()
        d = body()
        if d is None:
            return err(400, MSG['bad_request'])
        x = d.get('x')
        if isinstance(x, bool) or not isinstance(x, int) or not 1 <= x <= 5:
            return err(400, MSG['bad_loop'])
        if d.get('confirm') is not True:
            return err(400, MSG['confirm'])
        good, msg = mission.request_loop(x)
        return ok(msg) if good else err(409, msg)

    @app.post('/api/park')
    def park():
        expire()
        d = body()
        if d is None:
            return err(400, MSG['bad_request'])
        if d.get('confirm') is not True:
            return err(400, MSG['confirm'])
        good, msg = mission.request_park()
        return ok(msg) if good else err(409, msg)

    @app.post('/api/abort')
    def abort():
        # Always 200; nothing here may block or fail the abort.
        try:
            mission.request_abort()
        except Exception:
            log.exception('request_abort failed')
        if _manual_active(io):
            try:
                io.manual({'cmd': 'estop'})
            except Exception:
                log.exception('manual estop failed')
        return ok(MSG['stopped'])

    @app.post('/api/ack_error')
    def ack_error():
        expire()
        d = body() or {}
        if not sec.pin_hash():
            return err(403, MSG['no_pin'])
        if sec.lockout_left() <= 0 and 'ack_error' not in mission.state().get('allowed', ()):
            return err(409, MSG['no_error'])
        bad = sec.check_pin(d.get('pin'))
        if bad:
            return err(*bad)
        mission.ack_error()
        return ok(MSG['error_cleared'])

    # ---------------------------------------------------------- manual
    @app.post('/api/manual/unlock')
    def manual_unlock():
        expire()
        d = body() or {}
        bad = sec.check_pin(d.get('pin'))
        if bad:
            return err(*bad)
        # Re-entry after an idle lock: mode is still MANUAL, so enter_manual is not needed.
        if mission.state().get('mode') != 'MANUAL' and not mission.enter_manual():
            return err(409, MSG['manual_busy'])
        tok = sec.new_token()
        io.set_manual(True)
        return ok(MSG['unlocked'], token=tok, expires_in=TOKEN_IDLE_S)

    @app.post('/api/manual/lock')
    def manual_lock():
        sec.drop_token()
        lock_controls()
        return ok(MSG['locked'])

    def authed():
        """-> (body, None) with a valid token, else (None, error response)."""
        expire()
        d = body()
        if d is None:
            return None, err(400, MSG['bad_request'])
        if not sec.touch(d.get('token')):
            return None, err(403, MSG['no_token'])
        return d, None

    @app.post('/api/manual/cmd')
    def manual_cmd():
        d, e = authed()
        if e:
            return e
        cmd = {k: v for k, v in d.items() if k != 'token'}
        if not isinstance(cmd.get('cmd'), str):
            return err(400, 'That Manual command was not understood.')
        good, msg = io.manual(cmd)
        return ok(msg) if good else err(400, msg)

    HOLDS = (('drive', 'drive', ('fwd', 'rev')), ('steer', 'steer_hold', ('left', 'right')),
             ('grip', 'grip_hold', ('open', 'close')))

    @app.post('/api/manual/heartbeat')
    def manual_heartbeat():
        d, e = authed()
        if e:
            return e
        cmds = []
        for key, name, dirs in HOLDS:
            if key not in d:
                continue
            v = d[key]
            if v is None:
                cmds.append({'cmd': name, 'dir': dirs[0], 'hold': False})
            elif v in dirs:
                cmds.append({'cmd': name, 'dir': v, 'hold': True})
            else:
                return err(400, MSG['bad_hold'])
        msgs = []
        for c in cmds:
            good, msg = io.manual(c)
            if not good:
                msgs.append(msg)
        return err(400, msgs[0]) if msgs else ok()

    @app.post('/api/manual/exit')
    def manual_exit():
        d, e = authed()
        if e:
            return e
        at_home = d.get('at_home')
        if not isinstance(at_home, bool):
            return err(400, MSG['bad_exit'])
        drum = d.get('drum')
        if at_home and drum not in DRUMS:
            return err(400, MSG['bad_exit'])
        sec.drop_token()
        lock_controls()
        mission.exit_manual(at_home, drum if at_home else 'UNKNOWN')
        return ok(MSG['exited'])

    return app
