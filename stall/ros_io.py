"""ROS adapter (RosIO) and Manual-mode building blocks for the stall supervisor.

Pure classes (Deadman, SteerSeek, TimedAction, validate_manual, speed_to_volts)
need no rclpy. rclpy is imported lazily inside RosIO.start(), so this module
imports anywhere. NEVER start() on ROS_DOMAIN_ID 42 from a test (real robot).

RosIO implements the same `io` interface as stall.fakes.FakeIO.
Manual commands are dicts: {'cmd': <name>, ...}; see validate_manual.
cmd_vel is published (20 Hz) only while manual is active; otherwise the step
tools own cmd_vel and RosIO publishes nothing on it.
"""
import json
import logging
import math
import subprocess
import sys
import threading
import time
from typing import Callable, Optional

import numpy as np

from stall import intrusion, steps
from stall.health import STEP_MAX_AGE, Health

KICK_CAP = 1.45            # bridge cap: never publish reverse volts above this
FWD_BASE_V, FWD_TOP_V = 1.50, 2.20
DRIVE_LIN = 0.5            # Manual drive linear.x magnitude
STEER_ANG = 0.5            # Manual steer_hold / steer_timed angular.z magnitude
MAX_GRIP_S, MAX_STEER_S = 15.0, 4.0
SEEK_LIMIT_DEG = 45.0
SEEK_TIMEOUT_S = 12.0
SEEK_ABORT_DEG = 55.0
SCAN_MAX_AGE = 1.0
REAR_MAX_RANGE_M = 2.0     # rear_intrusion watches x <= 1.0 m, |y| <= 0.55 m (r up to 1.14 m)
log = logging.getLogger('stall.ros_io')


def speed_to_volts(pct: float) -> float:
    return FWD_BASE_V + pct * (FWD_TOP_V - FWD_BASE_V) / 100.0


class Deadman:
    """Holds a command only while heartbeats keep arriving."""

    def __init__(self, timeout: float = 0.5, clock: Callable[[], float] = time.monotonic):
        self._timeout, self._clock = timeout, clock
        self._cmd = (0.0, 0.0)
        self._t = None

    def beat(self, cmd) -> None:
        self._cmd = (float(cmd[0]), float(cmd[1]))
        self._t = self._clock()

    def current(self) -> tuple:
        if self._t is None or self._clock() - self._t > self._timeout:
            return (0.0, 0.0)
        return self._cmd


def _local_steer_cmd(target, deg, rate_dps, holding, tol, rearm):
    """Copy of agv_roam.steer_cmd (fallback when agv_roam is not importable)."""
    if holding and abs(target - deg) <= rearm:
        return 0.0, True
    err = target - (deg + rate_dps * 0.12)
    if abs(err) <= tol:
        return 0.0, True
    return (1.0 if err > 0 else -1.0), False


def _agv_steer_cmd():
    try:
        sys.path.insert(0, '/home/sargunjit/aegis_agv/ubuntu_ros2')
        from agv_roam import steer_cmd
        log.info('SteerSeek uses agv_roam.steer_cmd')
        return steer_cmd
    except Exception:
        log.warning('agv_roam not importable; SteerSeek uses the local steer_cmd copy')
        return _local_steer_cmd
    finally:
        if sys.path and sys.path[0] == '/home/sargunjit/aegis_agv/ubuntu_ros2':
            sys.path.pop(0)


class SteerSeek:
    """Drive the steering wheel to a target angle (same control as `stall_turn.py steer`)."""

    def __init__(self, steer_fn=None, tol: float = 1.5, rearm: float = 3.0,
                 clock: Callable[[], float] = time.monotonic):
        self._fn = steer_fn or _agv_steer_cmd()
        self._tol, self._rearm, self._clock = tol, rearm, clock
        self._target: Optional[float] = None
        self._holding = False
        self._t0 = 0.0

    @property
    def active(self) -> bool:
        return self._target is not None

    def target(self, deg: float) -> float:
        self._target = max(-SEEK_LIMIT_DEG, min(SEEK_LIMIT_DEG, float(deg)))
        self._holding = False
        self._t0 = self._clock()
        return self._target

    def cancel(self) -> None:
        self._target = None
        self._holding = False

    def tick(self, status: dict) -> Optional[float]:
        """angular.z to send, or None when no seek is active."""
        if self._target is None:
            return None
        status = status or {}
        try:
            ang = status.get('steer_angle_deg')
            ang = None if ang is None else float(ang)
            rate = float(status.get('steer_rate_dps') or 0.0)
        except (TypeError, ValueError):
            ang, rate = None, 0.0
        if (ang is None or not math.isfinite(ang) or status.get('estopped') or abs(ang) > SEEK_ABORT_DEG
                or self._clock() - self._t0 > SEEK_TIMEOUT_S):
            self.cancel()
            return 0.0
        z, self._holding = self._fn(self._target, ang, rate, self._holding, self._tol, self._rearm)
        if self._holding:
            self.cancel()      # reached: send the stop once
            return 0.0
        return float(z)


class TimedAction:
    """One timed gripper or steer run that stops itself at the cap."""
    CAPS = {'gripper': MAX_GRIP_S, 'steer': MAX_STEER_S}

    def __init__(self, clock: Callable[[], float] = time.monotonic):
        self._clock = clock
        self._cur = None   # (kind, direction, end)

    @property
    def active(self) -> bool:
        return self._cur is not None

    @property
    def kind(self) -> Optional[str]:
        return self._cur[0] if self._cur else None

    @property
    def direction(self) -> Optional[str]:
        return self._cur[1] if self._cur else None

    def start(self, kind: str, direction: str, secs: float) -> float:
        secs = max(0.0, min(float(secs), self.CAPS[kind]))
        self._cur = (kind, direction, self._clock() + secs)
        return secs

    def cancel(self) -> None:
        self._cur = None

    def tick(self):
        """(kind, direction) once, when the run has ended; else None."""
        if self._cur and self._clock() >= self._cur[2]:
            k, d, _ = self._cur
            self._cur = None
            return (k, d)
        return None


# --------------------------------------------------------------- validation
def _num(v, lo, hi):
    return (isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
            and lo <= v <= hi)


def validate_manual(cmd) -> tuple:
    """-> (ok, plain-English message, normalised command dict)."""
    if not isinstance(cmd, dict) or not isinstance(cmd.get('cmd'), str):
        return False, 'That Manual command was not understood.', {}
    c = cmd['cmd']
    sides, grips = ('left', 'right'), ('open', 'close')
    hold = cmd.get('hold', True)
    if c == 'drive':
        if cmd.get('dir') not in ('fwd', 'rev') or not isinstance(hold, bool):
            return False, 'Drive needs a direction of forward or reverse.', {}
    elif c == 'speed':
        if not _num(cmd.get('pct'), 0, 100):
            return False, 'Speed must be a number from 0 to 100 percent.', {}
    elif c == 'volts':
        if not _num(cmd.get('v'), 0.8, 2.2):
            return False, 'Volts must be a number from 0.8 to 2.2.', {}
    elif c == 'brake':
        if cmd.get('mode') not in ('apply', 'release', 'auto'):
            return False, 'Brake must be apply, release or auto.', {}
    elif c == 'steer_goto':
        if not _num(cmd.get('deg'), -1000, 1000):
            return False, 'The steering angle must be a number of degrees.', {}
    elif c in ('steer_center', 'steer_cancel', 'estop', 'estop_reset', 'calibrate_mask'):
        pass
    elif c == 'steer_hold':
        if cmd.get('dir') not in sides or not isinstance(hold, bool):
            return False, 'Steering needs a direction of left or right.', {}
    elif c == 'steer_timed':
        if cmd.get('dir') not in sides or not _num(cmd.get('secs'), 0.05, 1000):
            return False, 'Timed steering needs left or right and a time in seconds.', {}
    elif c == 'steer_zero':
        if cmd.get('confirm') is not True:
            return False, 'Setting the steering zero needs a confirmation.', {}
    elif c == 'grip_hold':
        if cmd.get('dir') not in grips or not isinstance(hold, bool):
            return False, 'The gripper needs open or close.', {}
    elif c == 'grip_timed':
        if cmd.get('dir') not in grips or not _num(cmd.get('secs'), 0.05, 1000):
            return False, 'Timed gripper needs open or close and a time in seconds.', {}
    else:
        return False, f'Unknown Manual command "{c}".', {}
    return True, 'ok', dict(cmd)


def _json(m) -> Optional[dict]:
    try:
        d = json.loads(m.data)
        return d if isinstance(d, dict) else None
    except Exception:
        return None


class RosIO:
    def __init__(self, on_mask: Optional[Callable[[list], None]] = None,
                 clock: Callable[[], float] = time.monotonic, health: Optional[Health] = None):
        self._clock = clock
        self.health = health or Health(clock)
        self._on_mask = on_mask
        self._status: dict = {}
        self._imu: dict = {}
        self._front = None           # (angles, ranges, t)
        self._front_n = 0
        self._collect: Optional[list] = None
        self._cal_busy = threading.Lock()
        self._cancel_pending = False
        self._tick_err_t = -1e9
        self._rear = None
        self._oak = None             # (raw bgr ndarray, t)
        self._manual = False
        self._drive = Deadman(0.5, clock)
        self._steer = Deadman(0.5, clock)
        self._grip = Deadman(0.5, clock)
        self._grip_last = 0.0
        self._seek = SteerSeek(clock=clock)
        self._timed_steer = TimedAction(clock)
        self._timed_grip = TimedAction(clock)
        self._node = None
        self._mu = threading.RLock()

    # ---------------------------------------------------------- publish hooks
    def _pub_twist(self, lin, ang):
        from geometry_msgs.msg import Twist
        m = Twist()
        m.linear.x, m.angular.z = float(lin), float(ang)
        self._pubs['cmd_vel'].publish(m)

    def _pub_str(self, topic, s):
        from std_msgs.msg import String
        self._pubs[topic].publish(String(data=str(s)))

    def _pub_bool(self, topic, b):
        from std_msgs.msg import Bool
        self._pubs[topic].publish(Bool(data=bool(b)))

    def _pub_f32(self, topic, v):
        from std_msgs.msg import Float32
        self._pubs[topic].publish(Float32(data=float(v)))

    # ------------------------------------------------------------------- rclpy
    def start(self) -> None:
        """Create the node and spin thread. Lazy rclpy import."""
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image, LaserScan
        from std_msgs.msg import Bool, Float32, String
        if not rclpy.ok():
            rclpy.init()
        n = self._node = rclpy.create_node('stall_supervisor')
        self._pubs = {
            'cmd_vel': n.create_publisher(Twist, 'cmd_vel', 10),
            'agv/estop': n.create_publisher(Bool, 'agv/estop', 10),
            'agv/gripper_cmd': n.create_publisher(String, 'agv/gripper_cmd', 10),
            'agv/brake': n.create_publisher(String, 'agv/brake', 10),
            'agv/steer_home': n.create_publisher(String, 'agv/steer_home', 10),
            'agv/drive_volts_reverse': n.create_publisher(Float32, 'agv/drive_volts_reverse', 10),
            'agv/drive_volts_forward': n.create_publisher(Float32, 'agv/drive_volts_forward', 10),
        }
        n.create_subscription(String, 'agv/status', self._on_status, 10)
        n.create_subscription(String, 'agv/imu', self._on_imu, 10)
        n.create_subscription(LaserScan, '/scan', lambda m: self._on_scan(m, True), qos_profile_sensor_data)
        n.create_subscription(LaserScan, '/scan_rear', lambda m: self._on_scan(m, False),
                              qos_profile_sensor_data)
        n.create_subscription(Image, '/oak/rgb/image_raw', self._on_oak, qos_profile_sensor_data)
        n.create_timer(0.05, self._tick)
        self._ex = SingleThreadedExecutor()
        self._ex.add_node(n)
        threading.Thread(target=self._ex.spin, daemon=True, name='ros_io_spin').start()

    def stop(self) -> None:
        import rclpy
        try:
            self._ex.shutdown()
            self._node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()

    # --------------------------------------------------------------- callbacks
    def _guard(fn):
        def w(self, *a):
            try:
                return fn(self, *a)
            except Exception:
                log.exception('%s failed', fn.__name__)
        w.__name__ = fn.__name__
        return w

    @_guard
    def _on_status(self, m):
        d = _json(m)
        if d is not None:
            self._status = d
            self.health.note('status')

    @_guard
    def _on_imu(self, m):
        d = _json(m)
        if d is not None:
            self._imu = d
            self.health.note('imu')

    @_guard
    def _on_scan(self, m, front: bool):
        deg, r = intrusion.scan_to_agv(m.ranges, m.angle_min, m.angle_increment, -180.0 if front else 180.0)
        now = self._clock()
        if front:
            self._front = (deg, r, now)
            self._front_n += 1
            buf = self._collect
            if buf is not None:
                buf.append((deg, r))
            self.health.note('scan')
        else:
            ok = np.isfinite(r) & (r >= 0.05) & (r <= REAR_MAX_RANGE_M)
            a = np.radians(deg[ok])
            self._rear = (r[ok] * np.cos(a), r[ok] * np.sin(a), now)
            self.health.note('scan_rear')

    @_guard
    def _on_oak(self, m):
        if m.encoding not in ('bgr8', 'rgb8'):
            return
        h, w = int(m.height), int(m.width)
        img = np.frombuffer(m.data, np.uint8)[:h * int(m.step)].reshape(h, int(m.step))[:, :w * 3]
        img = img.reshape(h, w, 3)
        if m.encoding == 'rgb8':
            img = img[..., ::-1]
        self._oak = (img, self._clock())
        self.health.note('oak')

    # ------------------------------------------------------------ io: commands
    def estop(self, on: bool) -> None:
        self._pub_bool('agv/estop', bool(on))

    def gripper(self, cmd: str) -> None:
        self._pub_str('agv/gripper_cmd', cmd)

    def brake(self, cmd: str) -> None:
        self._pub_str('agv/brake', cmd)

    def set_reverse_volts(self, v: float) -> None:
        self._pub_f32('agv/drive_volts_reverse', min(float(v), KICK_CAP))

    def set_forward_volts(self, v: float) -> None:
        self._pub_f32('agv/drive_volts_forward', float(v))

    # ------------------------------------------------------------ io: readings
    def status(self) -> dict:
        return dict(self._status)

    def imu_state(self) -> dict:
        d = self._imu
        fresh = not self.health.stale('imu', 0.5)
        return {'ok': bool(d.get('ok')) and fresh, 'yaw_deg': d.get('yaw_deg'),
                'yaw_rate_dps': d.get('yaw_rate_dps', 0.0)}

    def imu_yaw(self) -> Optional[float]:
        s = self.imu_state()
        return float(s['yaw_deg']) if s['ok'] and s['yaw_deg'] is not None else None

    def health_snapshot(self) -> dict:
        """Freshness for preflight (0.5 s; OAK 1.5 s)."""
        return self.health.snapshot()

    def step_health_snapshot(self) -> dict:
        """Freshness while a step runs (spec 10: stale > 1.5 s stops the step)."""
        return self.health.snapshot(STEP_MAX_AGE)

    def front_scan(self):
        f = self._front
        if f is None or self._clock() - f[2] > SCAN_MAX_AGE:
            return None
        return f[0], f[1]

    def rear_scan(self):
        r = self._rear
        if r is None or self._clock() - r[2] > SCAN_MAX_AGE:
            return None
        return r[0], r[1]

    def oak_frame(self):
        """Upright BGR frame (rotated 90 deg clockwise), or None if none yet."""
        o = self._oak
        if o is None:
            return None
        import cv2
        return cv2.rotate(np.ascontiguousarray(o[0]), cv2.ROTATE_90_CLOCKWISE)

    def _run_tool(self, argv: list, timeout: float) -> Optional[str]:
        try:
            p = subprocess.run(['python3'] + list(argv), cwd=steps.TOOLS_DIR, capture_output=True,
                               text=True, timeout=timeout)
            return (p.stdout or '') + (p.stderr or '')
        except Exception:
            return None

    def camera_lines(self) -> list:
        try:
            out = self._run_tool(['tape_line.py'], 20)
            return steps.parse_tape_lines(out) if out else []
        except Exception:
            return []

    def drum_dry_run(self):
        try:
            argv = steps.TOOL_STEPS['grab_dry'](steps.StepCtx(lane=0.0, imu=0.0))
            out = self._run_tool(argv, 20)
            return steps.parse_drum_dry_run(out) if out else None
        except Exception:
            return None

    # ------------------------------------------------------------------ manual
    @property
    def manual_active(self) -> bool:
        return self._manual

    def _cancel_motion(self) -> None:
        self._drive.beat((0, 0))
        self._steer.beat((0, 0))
        self._seek.cancel()
        self._timed_steer.cancel()
        moving = self._grip_last != 0.0 or self._timed_grip.active
        self._timed_grip.cancel()
        self._grip.beat((0, 0))
        self._grip_last = 0.0
        if moving:
            self.gripper('stop')

    def set_manual(self, active: bool) -> None:
        with self._mu:
            was, self._manual = self._manual, bool(active)
            self._cancel_motion()
            if was and not self._manual:
                self._pub_twist(0.0, 0.0)

    def manual(self, cmd) -> tuple:
        """Run one Manual command. Never raises. -> (ok, message)."""
        try:
            ok, msg, c = validate_manual(cmd)
            if not ok:
                return False, msg
            name = c['cmd']
            if name in ('estop', 'estop_reset'):
                self.estop(name == 'estop')       # publish first, never waits for a lock
                if name == 'estop':
                    if self._mu.acquire(timeout=0.5):
                        try:
                            self._cancel_motion()
                        finally:
                            self._mu.release()
                    else:
                        log.warning('estop: lock busy; motion cancel deferred to the next tick')
                        self._cancel_pending = True
                return True, 'Emergency stop on.' if name == 'estop' else 'Emergency stop released.'
            if name == 'calibrate_mask':          # slow: must not hold the lock
                if not self._manual:
                    return False, 'Manual controls are locked. Staff: unlock Manual first.'
                return self._calibrate_mask()
            with self._mu:
                if not self._manual:
                    return False, 'Manual controls are locked. Staff: unlock Manual first.'
                return self._run_manual(name, c)
        except Exception as e:
            return False, f'The Manual command failed: {e}.'

    def _run_manual(self, name: str, c: dict) -> tuple:
        if name == 'drive':
            lin = DRIVE_LIN if c['dir'] == 'fwd' else -DRIVE_LIN
            self._drive.beat((lin, 0.0) if c.get('hold', True) else (0.0, 0.0))
        elif name == 'speed':
            self.set_forward_volts(speed_to_volts(c['pct']))
        elif name == 'volts':
            self.set_forward_volts(c['v'])     # forward only; Manual never changes reverse volts
        elif name == 'brake':
            self.brake(c['mode'])
        elif name == 'steer_goto':
            self._timed_steer.cancel()
            self._seek.target(c['deg'])
        elif name == 'steer_center':
            self._timed_steer.cancel()
            self._seek.target(0.0)
        elif name == 'steer_cancel':
            self._seek.cancel()
            self._timed_steer.cancel()
            self._steer.beat((0, 0))
        elif name == 'steer_hold':
            self._seek.cancel()
            sgn = 1.0 if c['dir'] == 'left' else -1.0
            self._steer.beat((0.0, sgn * STEER_ANG) if c.get('hold', True) else (0.0, 0.0))
        elif name == 'steer_timed':
            self._seek.cancel()
            self._timed_steer.start('steer', c['dir'], c['secs'])
        elif name == 'steer_zero':
            self._pub_str('agv/steer_home', 'here')
        elif name == 'grip_hold':
            if self._timed_grip.active:
                self._timed_grip.cancel()
                self.gripper('stop')
            v = (1.0 if c['dir'] == 'close' else -1.0) if c.get('hold', True) else 0.0
            self._grip.beat((v, 0.0))
        elif name == 'grip_timed':
            self._grip.beat((0, 0))
            self._timed_grip.start('gripper', c['dir'], c['secs'])
            self.gripper(c['dir'])
        return True, 'ok'

    def _calibrate_mask(self) -> tuple:
        if not self._cal_busy.acquire(blocking=False):
            return False, 'Calibration already in progress.'
        try:
            return self._calibrate_locked()
        finally:
            self._cal_busy.release()

    def _calibrate_locked(self) -> tuple:
        buf: list = []
        self._collect = buf            # _on_scan appends every front scan while set
        t0 = self._clock()
        try:
            while len(buf) < 20 and self._clock() - t0 < 4.0:
                time.sleep(0.01)
            scans = list(buf[:20])
        finally:
            self._collect = None
        if not self._manual:
            return False, 'Manual was locked during calibration.'
        if len(scans) < 20:
            return False, 'The front lidar did not give enough scans in 4 seconds. Check the lidar.'
        mask = intrusion.record_mask(scans)
        if self._on_mask:
            self._on_mask(mask)
        return True, 'The AGV outline was recorded from 20 front lidar scans.'

    # ------------------------------------------------------------------- timer
    def _tick(self) -> None:
        try:
            self._tick_inner()
        except Exception:
            now = self._clock()
            if now - self._tick_err_t >= 5.0:
                self._tick_err_t = now
                log.exception('manual tick failed')
            if self._manual:
                try:
                    self._pub_twist(0.0, 0.0)
                except Exception:
                    pass

    def _tick_inner(self) -> None:
        """20 Hz: publish Manual commands. Publishes nothing unless manual is active."""
        with self._mu:
            if self._cancel_pending:
                self._cancel_pending = False
                self._cancel_motion()
            if not self._manual:
                return
            self._timed_steer.tick()
            gend = self._timed_grip.tick()
            if gend:
                self.gripper('stop')
            g = self._grip.current()[0]
            if g != self._grip_last and not self._timed_grip.active and not gend:
                self._grip_last = g
                self.gripper('close' if g > 0 else 'open' if g < 0 else 'stop')
            lin = self._drive.current()[0]
            ang = self._steer.current()[1]
            z = self._seek.tick(self._status)
            if z is not None:
                ang = z
            elif self._timed_steer.active:
                ang = (1.0 if self._timed_steer.direction == 'left' else -1.0) * STEER_ANG
            self._pub_twist(lin, ang)
