"""Stall demo supervisor: wires Mission + RosIO + web app.

    python3 -m stall.stall_supervisor [--mock] [--port 8080] [--host 0.0.0.0] [--config PATH]

--mock uses FakeIO + FakeRunner (each step about 0.5 s, healthy sensors) and never imports
rclpy, so the UI can be demoed on a laptop. Real mode needs the ROS 2 stack on ROS_DOMAIN_ID 42.
"""
import argparse
import logging
import math
import shutil
import signal
import sys
import tempfile
import threading
import time
from pathlib import Path

import yaml

from stall import steps
from stall.fakes import FakeIO, FakeRunner
from stall.mission import Mission
from stall.state import STATE_PATH, StallState, boot_restore, load_state
from stall.web import create_app, load_config, save_config

log = logging.getLogger('stall.supervisor')
HERE = Path(__file__).parent
CONFIG_PATH = HERE / 'config.yaml'
EXAMPLE_PATH = HERE / 'config.example.yaml'
STEP_SECONDS = 0.5
STOP_SETTLE_S = 0.3
IMU_WAIT_S = 30.0
MOCK_PIN = '1234'   # mock mode only


class MockRunner(FakeRunner):
    """FakeRunner whose every step takes STEP_SECONDS of real time."""

    def _next(self, step):
        text, _ = super()._next(step)
        return text, STEP_SECONDS


def ensure_config(path: Path) -> Path:
    path = Path(path)
    if not path.exists() and EXAMPLE_PATH.exists():
        shutil.copyfile(EXAMPLE_PATH, path)
    return path


def valid_mask(mask):
    """The config mask if it is 360 numbers (inf allowed, NaN not), else None (= default 0.6 m ignore)."""
    if mask is None:
        return None
    ok = isinstance(mask, list) and len(mask) == 360 and all(
        isinstance(v, (int, float)) and not isinstance(v, bool) and not math.isnan(v) for v in mask)
    if not ok:
        log.warning('config mask is not 360 numbers; using the default 0.6 m front ignore. '
                    'Staff: recalibrate the mask in Manual.')
        return None
    return [float(v) for v in mask]


def _start_mission(mission):
    t = threading.Thread(target=mission.run_forever, daemon=True, name='mission')
    t.start()
    return t


def _make_stop(mission, io, thread, io_stop):
    """Shutdown: estop first (also in Manual), let it leave, end the mission thread, then stop ROS."""
    def stop():
        try:
            mission.request_abort()
        except Exception:
            log.exception('abort at shutdown failed')
        try:
            if io.manual_active():
                io.manual({'cmd': 'estop'})
        except Exception:
            log.exception('manual estop at shutdown failed')
        time.sleep(STOP_SETTLE_S)
        mission.shutdown()
        thread.join(3.0)
        try:
            io_stop()
        except Exception:
            log.exception('io stop failed')
    return stop


class _MockIO(FakeIO):
    def manual_active(self):
        return False


def build_mock(workdir=None):
    """(app, mission, stop) with fakes. workdir holds the mock's own state and config files."""
    import bcrypt
    workdir = Path(workdir) if workdir else Path(tempfile.mkdtemp(prefix='stall_mock_'))
    cfg_path = ensure_config(workdir / 'config.yaml')
    cfg = load_config(cfg_path)
    cfg['pin_hash'] = bcrypt.hashpw(MOCK_PIN.encode(), bcrypt.gensalt(rounds=6)).decode()  # mock only
    save_config(cfg_path, cfg)
    io = _MockIO(time.monotonic, lane=0.0, at_home=True)
    st = StallState(mode='IDLE', pose='HOME', drum='AT_PICKUP', lane_axis_imu=0.0, home_imu=90.0,
                    pose_confirmed=True)
    mission = Mission(io, lambda on_line: MockRunner(io, on_line), workdir / 'stall_state.json',
                      initial=st, front_mask=valid_mask(cfg.get('mask')))
    thread = _start_mission(mission)
    return create_app(mission, io, cfg_path), mission, _make_stop(mission, io, thread, lambda: None)


def make_mask_saver(cfg_path: Path, mission_ref: list):
    """on_mask callback: write only the mask key (never rewrite a config we could not read) and
    hand the new mask to the running mission."""
    def save_mask(mask):
        try:
            with open(cfg_path) as f:
                cfg = yaml.safe_load(f)
            if not isinstance(cfg, dict):
                raise ValueError('config is not a mapping')
        except Exception:
            log.exception('config unreadable; mask not saved to disk')
            cfg = None
        if cfg is not None:
            cfg['mask'] = mask
            try:
                save_config(cfg_path, cfg)
            except Exception:
                log.exception('could not save mask')
        if mission_ref:
            mission_ref[0].set_front_mask(mask)
    return save_mask


def build_real(cfg_path: Path, io_factory=None, state_path=STATE_PATH, imu_wait_s=IMU_WAIT_S):
    """(app, mission, stop) on the real robot. Imports rclpy lazily (via RosIO.start)."""
    from stall.runner import StepRunner
    mission_ref: list = []
    saver = make_mask_saver(cfg_path, mission_ref)
    if io_factory is None:
        from stall.ros_io import RosIO
        io_factory = lambda on_mask: RosIO(on_mask=on_mask)   # noqa: E731
    io = io_factory(saver)
    io.start()
    t0 = time.monotonic()
    while io.imu_yaw() is None and time.monotonic() - t0 < imu_wait_s:
        time.sleep(0.1)
    try:
        state = boot_restore(load_state(state_path), io.imu_yaw())
        mission = Mission(io, lambda on_line: StepRunner(cwd=steps.TOOLS_DIR, on_line=on_line), state_path,
                          initial=state, front_mask=valid_mask(load_config(cfg_path).get('mask')))
        mission_ref.append(mission)
        if state.mode == 'ERROR':
            # booted into ERROR (position unknown / no IMU): hold the estop until staff act
            try:
                io.estop(True)
            except Exception:
                log.exception('boot estop failed')
        thread = _start_mission(mission)
        app = create_app(mission, io, cfg_path)
    except Exception:
        try:
            io.stop()
        except Exception:
            log.exception('io stop failed')
        raise
    return app, mission, _make_stop(mission, io, thread, io.stop)


class _SafeMission:
    """Stands in for Mission when startup failed: ERROR, only Abort offered, nothing moves."""

    def __init__(self, reason: str):
        self.msg = ("The AGV software could not start: %s. Staff: restart the AGV." % reason)

    def state(self):
        return dict(mode='ERROR', pose='UNKNOWN', drum='UNKNOWN', cycle=0, cycles_total=0, step='',
                    busy=False, last_error=self.msg, allowed=['abort'], message=self.msg,
                    step_text='', health={}, wait_try=0, pose_confirmed=False)

    def request_loop(self, x):
        return False, self.msg

    request_park = lambda self: (False, self.msg)   # noqa: E731

    def request_abort(self):
        pass

    def ack_error(self):
        pass

    def enter_manual(self):
        return False

    def mark_manual_moved(self):
        pass

    def exit_manual(self, at_home, drum):
        pass


class _SafeIO:
    def manual_active(self):
        return False

    def set_manual(self, active):
        pass

    def manual(self, cmd):
        return False, 'The AGV software did not start.'

    def status(self):
        return {}


def build_fallback(cfg_path: Path, reason: str):
    app = create_app(_SafeMission(reason), _SafeIO(), cfg_path)
    return app, None, lambda: None


def build_real_or_fallback(cfg_path: Path, **kw):
    try:
        return build_real(cfg_path, **kw)
    except Exception as e:
        log.exception('startup failed')
        reason = (str(e).splitlines() or [type(e).__name__])[0][:120] or type(e).__name__
        try:
            return build_fallback(cfg_path, reason)
        except Exception:
            log.exception('could not even build the web app; exiting')
            time.sleep(30)
            raise SystemExit(1)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='Stall demo supervisor')
    ap.add_argument('--mock', action='store_true', help='fake robot, no ROS (UI demos)')
    ap.add_argument('--port', type=int, default=None, help='web port (default: config, 8080)')
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--config', default=str(CONFIG_PATH))
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(name)s %(message)s')

    if args.mock:
        app, mission, stop = build_mock()
        cfg_path = None
    else:
        cfg_path = ensure_config(Path(args.config))
        app, mission, stop = build_real_or_fallback(cfg_path)
    port = args.port or int(load_config(cfg_path or CONFIG_PATH).get('port', 8080))

    from werkzeug.serving import make_server
    srv = make_server(args.host, port, app, threaded=True)

    def on_signal(signum, frame):
        # shutdown() blocks until serve_forever exits, so call it from another thread
        threading.Thread(target=srv.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    log.info('stall supervisor (%s) on http://%s:%d', 'MOCK' if args.mock else 'REAL', args.host, port)
    try:
        srv.serve_forever()
    finally:
        stop()
    return 0


if __name__ == '__main__':
    sys.exit(main())
