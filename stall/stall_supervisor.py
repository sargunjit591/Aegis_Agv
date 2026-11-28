"""Stall demo supervisor: wires Mission + RosIO + web app.

    python3 -m stall.stall_supervisor [--mock] [--port 8080] [--host 0.0.0.0] [--config PATH]

--mock uses FakeIO + FakeRunner (each step about 0.5 s, healthy sensors) and never imports
rclpy, so the UI can be demoed on a laptop. Real mode needs the ROS 2 stack on ROS_DOMAIN_ID 42.
"""
import argparse
import logging
import shutil
import signal
import sys
import tempfile
import threading
import time
from pathlib import Path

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


def build_mock(workdir=None):
    """(app, mission, stop) with fakes. workdir holds the mock's own state and config files."""
    workdir = Path(workdir) if workdir else Path(tempfile.mkdtemp(prefix='stall_mock_'))
    cfg_path = ensure_config(workdir / 'config.yaml')
    io = FakeIO(time.monotonic, lane=0.0, at_home=True)
    st = StallState(mode='IDLE', pose='HOME', drum='AT_PICKUP', lane_axis_imu=0.0, home_imu=90.0,
                    pose_confirmed=True)
    mission = Mission(io, lambda on_line: MockRunner(io, on_line), workdir / 'stall_state.json',
                      initial=st, front_mask=load_config(cfg_path).get('mask'))
    threading.Thread(target=mission.run_forever, daemon=True, name='mission').start()
    app = create_app(mission, io, cfg_path)

    def stop():
        mission.request_abort()
        mission.shutdown()
    return app, mission, stop


def build_real(cfg_path: Path):
    """(app, mission, stop) on the real robot. Imports rclpy lazily (via RosIO.start)."""
    from stall.ros_io import RosIO
    from stall.runner import StepRunner

    def save_mask(mask):
        cfg = load_config(cfg_path)
        cfg['mask'] = mask
        save_config(cfg_path, cfg)

    io = RosIO(on_mask=save_mask)
    io.start()
    t0 = time.monotonic()
    while io.imu_yaw() is None and time.monotonic() - t0 < 10.0:
        time.sleep(0.1)
    state = boot_restore(load_state(STATE_PATH), io.imu_yaw())
    mission = Mission(io, lambda on_line: StepRunner(cwd=steps.TOOLS_DIR, on_line=on_line), STATE_PATH,
                      initial=state, front_mask=load_config(cfg_path).get('mask'))
    threading.Thread(target=mission.run_forever, daemon=True, name='mission').start()
    app = create_app(mission, io, cfg_path)

    def stop():
        try:
            if mission.state().get('busy'):
                mission.request_abort()
            mission.shutdown()
        finally:
            io.stop()
    return app, mission, stop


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
    else:
        cfg_path = ensure_config(Path(args.config))
        app, mission, stop = build_real(cfg_path)
    port = args.port or int(load_config(args.config if not args.mock else CONFIG_PATH).get('port', 8080))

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
