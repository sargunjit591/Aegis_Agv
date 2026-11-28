#!/usr/bin/env python3
"""
============================================================
PROJECT AEGIS — MAP NAV (goal-driven, replans live on the SLAM map)
============================================================
Reaches a list of map goals: by default once round column B
(anticlockwise) and back to the start. It watches its map pose
and the lidar all the time and re-plans from wherever it is when:
  * something new blocks the path ahead (lidar, checked out to
    --check-ahead along the path, with the AGV's footprint)
  * it has been held by an obstacle for --replan-after-s
  * it is more than --replan-xte off the path
A goal that cannot be reached (blocked) is skipped after it has
failed --goal-retries plans in a row; the final (home) goal is
never skipped — it holds and keeps re-planning until --hold-timeout.

REVERSE  when no forward route exists (boxed in, facing a wall) it
  reverses out: a reverse arc (wheel full left / right / straight,
  0.6-1.5 m) checked against the map + lidar, chosen so a forward route
  exists afterwards; the direction relay is primed first (as agv_roam.py);
  stops for anything within --rev-stop-distance behind (rear lidar);
  up to --max-escapes.

PLANNER  forward-only Hybrid-A* on the rear axle (bicycle model,
  L 0.9 m, steering lock --steer-lock-deg), collision-checked with
  the body footprint against /map (unknown = wall) plus the live
  lidar points. Followed with pure pursuit on TF map -> base_link.

SAFETY (kept from agv_map_lap.py — CLAUDE.md rule 0.2)
  * reverses only as an escape (above); halts if it moves FORWARD while
    reversing (direction relay not switching)
  * anything inside --stop-distance (default 0.3 m) ahead (or on the turning side):
    stop; go on when clear, or re-plan round it
  * halts on: stale scan / bridge status / map pose, map pose
    jumping (localisation fault), map turning opposite to the wheel,
    bridge E-stop, steering fault or dead steering, proportional
    mode, --max-run, --max-replans, --hold-timeout
  * stall (pose still while driving): stop, pause, drive off,
    halt after --max-restarts
  * stands still while it plans
  * Ctrl-C stops the AGV. E-stop from another terminal:
      ros2 topic pub --once /agv/estop std_msgs/msg/Bool "{data: true}"

USAGE
  python3 agv_map_nav.py --dry-run --home-x 0.05 --home-y -0.66 --plot plan.png
  python3 agv_map_nav.py --home-x 0.05 --home-y -0.66
============================================================
"""

import heapq
import math
import signal
import time

import numpy as np
import rclpy
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt

from agv_map_lap import (MapLap, Tracker, build_parser as lap_parser, cumlen, headings,
                         footprint_clearance, wrap_pi, FOOT_X, FOOT_HALF_W, WHEELBASE_M,
                         BRAKE_PULSE_S, WRONG_WAY_M, WRONG_WAY_DEG, STALL_MOVE_M, JUMP_M)
from agv_roam import corridor_min, overdriven, START_ALIGN_DEG, STEER_DEAD_S, STEER_DEAD_DEG, TURN_MAX_S

PLAN_SETTLE_S = BRAKE_PULSE_S   # stand this long before planning (AGV stopped, brake pulse done)
HOLD_RETRY_S = 3.0              # re-try a failed plan this often while holding
CHECK_EVERY_S = 0.3             # path-ahead lidar check period
LIDAR_MAX_M = 6.0               # lidar points used as planner obstacles out to this range
PRIME_S = 0.5                   # reverse pulse that switches the direction relay ...
PRIME_PAUSE_S = 2.5             # ... then idle (outlasts the brake pulse) — as agv_roam.py
REV_WRONG_M = 0.15              # moved forward this far while reversing: relay fault, halt
REV_STALL_S = 4.0               # reversing with no movement this long: stop, plan again
REV_MAX_S = 25.0                # backstop for one reverse move


# ---------------- pure logic (tested in tests/test_map_nav.py) ----------------
def body_circles(axle_x):
    """Cover the body box with 3 circles. Returns (centres along the rear-axle x, radius)."""
    x0, x1 = FOOT_X[0] - axle_x, FOOT_X[1] - axle_x
    seg = (x1 - x0) / 3.0
    cs = np.array([x0 + seg * (i + 0.5) for i in range(3)])
    return cs, math.hypot(seg / 2.0, FOOT_HALF_W)


class Costmap:
    """Distance (m) to the nearest obstacle on the map grid."""

    def __init__(self, blocked, origin, res):
        self.res = res
        self.ox, self.oy = origin
        self.h, self.w = blocked.shape
        self.blocked = blocked
        self.edt = distance_transform_edt(~blocked) * res

    @classmethod
    def from_grid(cls, data, w, h, res, origin, extra_xy=None):
        a = np.asarray(data, dtype=np.int16).reshape(h, w)
        blocked = (a >= 65) | (a < 0)
        if extra_xy is not None and len(extra_xy):
            c = ((extra_xy[:, 0] - origin[0]) / res).astype(int)
            r = ((extra_xy[:, 1] - origin[1]) / res).astype(int)
            ok = (c >= 0) & (c < w) & (r >= 0) & (r < h)
            blocked[r[ok], c[ok]] = True
        return cls(blocked, origin, res)

    def clearance(self, x, y):
        c = np.floor((np.asarray(x) - self.ox) / self.res).astype(int)
        r = np.floor((np.asarray(y) - self.oy) / self.res).astype(int)
        ok = (c >= 0) & (c < self.w) & (r >= 0) & (r < self.h)
        out = np.zeros(np.shape(c))
        out[ok] = self.edt[r[ok], c[ok]]
        return out

    def body_clearance(self, xs, ys, ths, circles):
        """Clearance (m) of the body (rear-axle poses) — min over circles, per pose."""
        cs, rad = circles
        xs, ys, ths = (np.atleast_1d(v) for v in (xs, ys, ths))
        px = xs[:, None] + cs[None, :] * np.cos(ths)[:, None]
        py = ys[:, None] + cs[None, :] * np.sin(ths)[:, None]
        return self.clearance(px, py).min(axis=1) - rad


def heuristic_grid(cm, seeds, min_clear, cell=0.1):
    """Dijkstra distance (m) to the nearest seed point (Kx2) on a coarse grid of cells
    with clearance >= min_clear. Returns lookup f(x, y) -> metres (Euclid if unreachable)."""
    seeds = np.atleast_2d(np.asarray(seeds, dtype=float))
    k = max(1, int(round(cell / cm.res)))
    H, W = cm.h // k, cm.w // k
    free = cm.edt[:H * k, :W * k].reshape(H, k, W, k).min(axis=(1, 3)) >= min_clear
    cres = cm.res * k
    dist = np.full((H, W), np.inf)
    pq = []
    for gx, gy in seeds:
        gc, gr = int((gx - cm.ox) / cres), int((gy - cm.oy) / cres)
        if 0 <= gr < H and 0 <= gc < W:
            free[gr, gc] = True
            dist[gr, gc] = 0.0
            pq.append((0.0, gr, gc))
    if pq:
        nb = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
              (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
        while pq:
            d, r, c = heapq.heappop(pq)
            if d > dist[r, c]:
                continue
            for dr, dc, w in nb:
                rr, cc = r + dr, c + dc
                if 0 <= rr < H and 0 <= cc < W and free[rr, cc]:
                    nd = d + w * cres
                    if nd < dist[rr, cc]:
                        dist[rr, cc] = nd
                        heapq.heappush(pq, (nd, rr, cc))

    def f(x, y):
        c, r = int((x - cm.ox) / cres), int((y - cm.oy) / cres)
        e = float(np.hypot(seeds[:, 0] - x, seeds[:, 1] - y).min())
        if 0 <= r < H and 0 <= c < W and np.isfinite(dist[r, c]):
            return max(dist[r, c] - cres, e)
        return e * 1.5
    return f


def _m2pi(a):
    return a % (2.0 * math.pi)


def dubins_words(a, b, d):
    """Classic Dubins (unit radius) for start heading a, goal heading b (both relative
    to the start->goal line) and distance d. Yields (word, t, p, q)."""
    sa, sb, ca, cb, cab = math.sin(a), math.sin(b), math.cos(a), math.cos(b), math.cos(a - b)
    tmp = 2 + d * d - 2 * cab + 2 * d * (sa - sb)                      # LSL
    if tmp >= 0:
        ang = math.atan2(cb - ca, d + sa - sb)
        yield 'LSL', _m2pi(-a + ang), math.sqrt(tmp), _m2pi(b - ang)
    tmp = 2 + d * d - 2 * cab + 2 * d * (sb - sa)                      # RSR
    if tmp >= 0:
        ang = math.atan2(ca - cb, d - sa + sb)
        yield 'RSR', _m2pi(a - ang), math.sqrt(tmp), _m2pi(-b + ang)
    tmp = -2 + d * d + 2 * cab + 2 * d * (sa + sb)                     # LSR
    if tmp >= 0:
        p = math.sqrt(tmp)
        ang = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
        yield 'LSR', _m2pi(-a + ang), p, _m2pi(-_m2pi(b) + ang)
    tmp = d * d - 2 + 2 * cab - 2 * d * (sa + sb)                      # RSL
    if tmp >= 0:
        p = math.sqrt(tmp)
        ang = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
        yield 'RSL', _m2pi(a - ang), p, _m2pi(b - ang)
    tmp = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8                # RLR
    if abs(tmp) <= 1:
        p = _m2pi(2 * math.pi - math.acos(tmp))
        t = _m2pi(a - math.atan2(ca - cb, d - sa + sb) + p / 2)
        yield 'RLR', t, p, _m2pi(a - b - t + p)
    tmp = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8                # LRL
    if abs(tmp) <= 1:
        p = _m2pi(2 * math.pi - math.acos(tmp))
        t = _m2pi(-a - math.atan2(ca - cb, d + sa - sb) + p / 2)
        yield 'LRL', t, p, _m2pi(b - a - t + p)


def dubins_sample(s0, word, lens, R, ds):
    """Integrate a Dubins word from pose s0. Returns Nx3 poses (s0 excluded)."""
    x, y, th = s0
    out = []
    for c, L in zip(word, lens):
        n = max(1, int(math.ceil(L / ds)))
        k = {'L': 1.0 / R, 'R': -1.0 / R, 'S': 0.0}[c]
        s = np.arange(1, n + 1) * (L / n)
        if k == 0.0:
            xs, ys, ths = x + s * math.cos(th), y + s * math.sin(th), np.full(n, th)
        else:
            ths = th + k * s
            xs = x + (np.sin(ths) - math.sin(th)) / k
            ys = y - (np.cos(ths) - math.cos(th)) / k
        out.append(np.stack([xs, ys, ths], 1))
        x, y, th = xs[-1], ys[-1], ths[-1]
    return np.vstack(out)


def dubins(s0, s1, R, ds=None):
    """Shortest Dubins path s0 -> s1 (radius R). Returns (length, poses or None). Each
    word is checked by integrating it, so only paths that really end at s1 count."""
    dx, dy = s1[0] - s0[0], s1[1] - s0[1]
    D = math.hypot(dx, dy)
    th = math.atan2(dy, dx)
    a, b = _m2pi(s0[2] - th), _m2pi(s1[2] - th)
    words = sorted(((t + p + q) * R, w, (t * R, p * R, q * R))
                   for w, t, p, q in dubins_words(a, b, D / R))
    for L, w, lens in words:
        if ds is None:
            return L, None
        pts = dubins_sample(s0, w, lens, R, ds)
        e = pts[-1]
        if math.hypot(e[0] - s1[0], e[1] - s1[1]) < 0.02 and abs(wrap_pi(e[2] - s1[2])) < 0.02:
            return L, pts
    return math.inf, None


class Goal:
    """Reach (x, y) with the point `off` metres ahead of the rear axle (0 = rear
    axle, -axle_x = front lidar), optional heading th (rad)."""

    def __init__(self, x, y, th=None, off=0.0, tol=0.35, tol_th=math.radians(30),
                 name='', optional=True):
        self.x, self.y, self.th, self.off = x, y, th, off
        self.tol, self.tol_th, self.name, self.optional = tol, tol_th, name, optional

    def reached(self, x, y, th):
        px, py = x + self.off * math.cos(th), y + self.off * math.sin(th)
        if math.hypot(px - self.x, py - self.y) > self.tol:
            return False
        return self.th is None or abs(wrap_pi(th - self.th)) <= self.tol_th

    def seeds(self):
        return np.array([[self.x, self.y]])

    def exact(self):
        """A full rear-axle pose: the Dubins heuristic and shot apply."""
        return self.th is not None and self.off == 0.0


class RingGoal(Goal):
    """Rear axle anywhere in a sector round centre c: radius rlo..rhi, bearing (from c)
    within half of phi, heading anticlockwise-tangent within tol_th."""

    def __init__(self, c, phi, rlo, rhi, half=math.radians(25), tol_th=math.radians(35),
                 name='', optional=True):
        r = 0.5 * (rlo + rhi)
        super().__init__(c[0] + r * math.cos(phi), c[1] + r * math.sin(phi),
                         wrap_pi(phi + math.pi / 2), 0.0, 0.0, tol_th, name, optional)
        self.c, self.phi, self.rlo, self.rhi, self.half = c, phi, rlo, rhi, half

    def reached(self, x, y, th):
        dx, dy = x - self.c[0], y - self.c[1]
        if not self.rlo <= math.hypot(dx, dy) <= self.rhi:
            return False
        if abs(wrap_pi(math.atan2(dy, dx) - self.phi)) > self.half:
            return False
        return abs(wrap_pi(th - self.th)) <= self.tol_th

    def seeds(self):
        r, a = np.meshgrid(np.arange(self.rlo, self.rhi + 1e-6, 0.1),
                           self.phi + np.linspace(-self.half, self.half, 9))
        return np.stack([self.c[0] + r.ravel() * np.cos(a.ravel()),
                         self.c[1] + r.ravel() * np.sin(a.ravel())], 1)

    def exact(self):
        return False


def hybrid_astar(cm, start, goals, circles, need, lock_deg=35.0, step=0.35, xy_res=0.15,
                 th_bins=72, n_steer=7, max_exp=80000, time_limit=8.0):
    """Forward-only Hybrid-A* for the rear axle through `goals` in order, in ONE search
    (the goal index is part of the state, so a goal is never reached in a way that
    makes the next one impossible). start = (x, y, th).
    Returns (Nx3 rear-axle poses ~step/4 apart, [end index per goal]) or (None, None)."""
    t0 = time.monotonic()
    ng_ = len(goals)
    kappa = np.tan(np.radians(np.linspace(-lock_deg, lock_deg, n_steer))) / WHEELBASE_M
    mid = n_steer // 2
    sub = 4
    ds = step / sub
    R = WHEELBASE_M / math.tan(math.radians(lock_deg))
    hfs = [heuristic_grid(cm, gl.seeds(), circles[1] * 0.6) for gl in goals]
    # distance still to go after goal k (between goal centres)
    rest = [0.0] * ng_
    for k in range(ng_ - 2, -1, -1):
        rest[k] = rest[k + 1] + math.hypot(goals[k + 1].x - goals[k].x,
                                           goals[k + 1].y - goals[k].y)
    # the start may sit nearer a wall than `need` (lidar point, map offset): the first
    # 0.7 m only has to not get any closer than it already is
    c0 = float(cm.body_clearance(start[0], start[1], start[2], circles)[0])
    near_need = min(need, c0 - 0.02)
    soft = need + 0.35

    def advance(k, x, y, th):
        while k < ng_ and goals[k].reached(x, y, th):
            k += 1
        return k

    def h(k, x, y, th):
        if k >= ng_:
            return 0.0
        gl = goals[k]
        e = hfs[k](x + gl.off * math.cos(th), y + gl.off * math.sin(th))
        if gl.exact():
            e = max(e, dubins((x, y, th), (gl.x, gl.y, gl.th), R)[0])
        return e + rest[k]

    def key(k, x, y, th):
        return (k, int(math.floor(x / xy_res)), int(math.floor(y / xy_res)),
                int(math.floor(wrap_pi(th) / (2 * math.pi) * th_bins)) % th_bins)

    def trace(i, tail=None):
        segs, ks = ([], []) if tail is None else ([tail], [np.full(len(tail), ng_)])
        while i > 0:
            segs.append(nodes[i][4])
            ks.append(np.full(len(nodes[i][4]), nodes[i][7]))
            i = nodes[i][3]
        pts = np.vstack([np.array([start])] + segs[::-1])
        kk = np.concatenate([[nodes[0][7]]] + ks[::-1])
        ends = [int(np.argmax(kk > k)) for k in range(ng_)]     # first pose past goal k
        return pts, ends

    k0 = advance(0, *start)
    if k0 >= ng_:
        return np.array([start]), [0] * ng_
    # node: x, y, th, parent, poses, g, steer index, goal index
    nodes = [(start[0], start[1], start[2], -1, None, 0.0, mid, k0)]
    best = {key(k0, *start): 0.0}
    pq = [(h(k0, *start), 0, 0.0)]
    n = 0
    while pq and n < max_exp:
        if time.monotonic() - t0 > time_limit:
            return None, None
        _, i, g = heapq.heappop(pq)
        x, y, th, _, _, gi, si, k = nodes[i]
        if g > gi + 1e-9:
            continue
        if k >= ng_:
            return trace(i)
        lim0 = near_need if g < 0.7 else need
        gl = goals[k]
        if k == ng_ - 1 and gl.exact() and n % 3 == 0:     # analytic shot to the last pose
            _, shot = dubins((x, y, th), (gl.x, gl.y, gl.th), R * 1.15, ds)
            if shot is not None:
                if cm.body_clearance(shot[:, 0], shot[:, 1], shot[:, 2], circles).min() >= lim0:
                    return trace(i, shot)
        n += 1
        s_ = np.arange(1, sub + 1) * ds
        for j in range(n_steer):
            kj = kappa[j]
            if abs(kj) < 1e-6:
                xs, ys, ths = x + s_ * math.cos(th), y + s_ * math.sin(th), np.full(sub, th)
            else:
                ths = th + kj * s_
                xs = x + (np.sin(ths) - math.sin(th)) / kj
                ys = y - (np.cos(ths) - math.cos(th)) / kj
            clr = cm.body_clearance(xs, ys, ths, circles)
            if clr.min() < lim0:
                continue
            nk = k
            for q in range(sub):                      # goal reached part-way along
                nk = advance(nk, xs[q], ys[q], ths[q])
            cost = step * (1.0 + 0.15 * abs(j - mid) / mid + 0.25 * (j != si)) \
                + 0.6 * float(np.maximum(soft - clr, 0.0).sum()) * ds
            ng = g + cost
            kk = key(nk, xs[-1], ys[-1], ths[-1])
            if ng < best.get(kk, 1e18):
                best[kk] = ng
                nodes.append((xs[-1], ys[-1], ths[-1], i, np.stack([xs, ys, ths], 1), ng, j, nk))
                heapq.heappush(pq, (ng + 1.1 * h(nk, xs[-1], ys[-1], ths[-1]),
                                    len(nodes) - 1, ng))
    return None, None


def find_blocker(cm, start, goals, circles, need, suspect=None, **kw):
    """The first goal the route cannot get past (growing prefixes; the last suspect
    first). A non-optional goal that cannot be reached puts the blame on the nearest
    optional goal before it (reaching that one led into a dead end)."""
    order = list(range(1, len(goals)))
    if suspect in goals:
        i = goals.index(suspect) + 1
        order = [i] + [k for k in order if k != i]
    bad = len(goals) - 1
    for k in order:
        if k < len(goals) and hybrid_astar(cm, start, goals[:k], circles, need, **kw)[0] is None:
            bad = k - 1
            break
    while bad > 0 and not goals[bad].optional:
        bad -= 1
    return goals[bad]


def plan_route(cm, start, goals, circles, need, fails=None, retries=2, time_limit=8.0, **kw):
    """Plan through goals in order from start, in one search. If that fails, find the
    goal that blocks it and count a failure on it (`fails`, keyed by name); an optional
    goal is dropped once it has failed `retries` times and the rest is planned again.
    Returns (Nx3 poses or None, [(goal, end index)], skipped names)."""
    fails = {} if fails is None else fails
    goals, skipped = list(goals), []
    while goals:
        path, ends = hybrid_astar(cm, start, goals, circles, need, time_limit=time_limit, **kw)
        if path is not None:
            for gl in goals:
                fails[gl.name] = 0
            fails.pop('_suspect', None)
            return path, list(zip(goals, ends)), skipped
        suspect = next((g for g in goals if g.name == fails.get('_suspect')), None)
        bad = find_blocker(cm, start, goals, circles, need, suspect,
                           time_limit=min(3.0, time_limit), **kw)
        fails['_suspect'] = bad.name
        fails[bad.name] = fails.get(bad.name, 0) + 1
        if not (bad.optional and fails[bad.name] >= retries):
            return None, [], skipped
        skipped.append(bad.name)
        goals = [gl for gl in goals if gl is not bad]
    return None, [], skipped


def reverse_arc(start, steer_deg, length, ds=0.05):
    """Rear-axle poses reversing `length` m from start with the wheel held at steer_deg."""
    x, y, th = start
    u = -np.arange(1, int(math.ceil(length / ds)) + 1) * (length / math.ceil(length / ds))
    k = math.tan(math.radians(steer_deg)) / WHEELBASE_M
    if abs(k) < 1e-6:
        return np.stack([x + u * math.cos(th), y + u * math.sin(th), np.full(u.size, th)], 1)
    ths = th + k * u
    return np.stack([x + (np.sin(ths) - math.sin(th)) / k,
                     y - (np.cos(ths) - math.cos(th)) / k, ths], 1)


def plan_escape(cm, start, goals, circles, need, lock_deg, lengths=(0.6, 1.0, 1.5),
                time_limit=2.0):
    """A reverse move out of a spot with no forward route. Tries reverse arcs (wheel at
    +lock, -lock, 0; each length) that the body can do, shortest first, and returns the
    first after which a forward route exists. If none has one, returns the longest arc
    that turns the heading toward the first goal (re-try from there).
    Returns (steer_deg, length, end pose, forward path or None) or None (no move fits)."""
    c0 = float(cm.body_clearance(start[0], start[1], start[2], circles)[0])
    lim = min(need, c0 - 0.02)
    fits = []
    for L in lengths:
        for sd in (lock_deg, -lock_deg, 0.0):
            arc = reverse_arc(start, sd, L)
            if cm.body_clearance(arc[:, 0], arc[:, 1], arc[:, 2], circles).min() >= lim:
                fits.append((sd, L, tuple(arc[-1])))
    for sd, L, end in fits:
        path, _ = hybrid_astar(cm, end, goals, circles, need, lock_deg=lock_deg,
                               time_limit=time_limit)
        if path is not None:
            return sd, L, end, path
    if not fits:
        return None
    g = goals[0]
    want = wrap_pi(math.atan2(g.y - start[1], g.x - start[0]) - start[2])
    # reversing with the wheel at +delta turns the heading by -L tan(delta)/wheelbase
    best = max(fits, key=lambda f: (-math.copysign(1.0, f[0]) * math.copysign(1.0, want)
                                    if f[0] else 0.0, f[1]))
    return best[0], best[1], best[2], None


def rear_min(x, y, half_width, noise_reject=2):
    """Nearest return behind the body (base_link x below FOOT_X[0]) inside the
    vehicle-width corridor, measured from the back of the body. None = clear."""
    d = FOOT_X[0] - x[(x < FOOT_X[0]) & (np.abs(y) < half_width)]
    if d.size == 0:
        return None
    d = np.sort(d)
    return float(d[min(noise_reject, d.size - 1)])


def lap_goals(col, radius, home_base, axle_x):
    """Anticlockwise round col: the rear axle through the S, E, N, W sectors at
    radius -0.3 .. +0.8 m, then the front lidar to home_base (any heading)."""
    gs = [RingGoal(col, math.radians(ang), radius - 0.3, radius + 0.8, name=f'col {name}')
          for name, ang in (('S', -90.0), ('E', 0.0), ('N', 90.0), ('W', 180.0))]
    gs.append(Goal(home_base[0], home_base[1], None, off=-axle_x, tol=0.25,
                   name='home', optional=False))
    return gs


# ---------------- node ----------------
class MapNav(MapLap):

    def __init__(self, a):
        super().__init__(a)
        self.get_logger().info('agv_map_nav')
        self.circles = body_circles(a.axle_x)
        self.goals = None
        self.seg_ends = []
        self.fails = {}
        self.n_replans = 0
        self.t_check = 0.0
        self.t_try = 0.0
        self.why_plan = ''
        self.hold_t0 = None
        self.t_planned = 0.0
        self.after_resume = 'FOLLOW'
        self.pause_from = 'FOLLOW'
        self.jumped = None
        self.n_escapes = 0
        self.esc = None             # (steer_deg, length) of the reverse move being done
        self.esc_p0 = None          # base_link pose where the reverse began
        self.esc_t_move = 0.0
        self.esc_last = 0.0
        self.fwd_prime = False      # relay is in reverse: prime forward before driving on
        self.map_age = None

    # ---------- planning ----------
    def lidar_map_xy(self, skip_near_body=None):
        """Lidar points in the map frame (out to LIDAR_MAX_M). skip_near_body = drop
        points already this close to the body where it stands (its own parts, or
        something it is already beside)."""
        x, y = self.xy
        r = np.hypot(x, y)
        m = r < LIDAR_MAX_M
        if skip_near_body is not None:
            dx = np.maximum(np.maximum(FOOT_X[0] - x, x - FOOT_X[1]), 0.0)
            dy = np.maximum(np.abs(y) - FOOT_HALF_W, 0.0)
            m &= np.hypot(dx, dy) >= skip_near_body
        bx, by, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        return np.stack([bx + x[m] * c - y[m] * s, by + x[m] * s + y[m] * c], axis=1)

    def costmap(self):
        g = self.grid
        o = (g.info.origin.position.x, g.info.origin.position.y)
        return Costmap.from_grid(g.data, g.info.width, g.info.height, g.info.resolution, o,
                                 self.lidar_map_xy())

    def make_plan(self):
        """Plan from the current pose through the goals not yet reached. True on success."""
        a = self.a
        rear, yaw = self.rear()
        t0 = time.monotonic()
        cm = self.costmap()
        # boxed in is not "goal unreachable": skip goals only once the reverse moves are used up
        retries = a.goal_retries if self.n_escapes >= a.max_escapes else 10 ** 6
        path, ends, skipped = plan_route(cm, (rear[0], rear[1], yaw), self.goals, self.circles,
                                         a.min_clearance, self.fails, retries,
                                         lock_deg=a.steer_lock_deg - 3.0,
                                         time_limit=a.plan_timeout)
        dt = time.monotonic() - t0
        for nm in skipped:
            self.get_logger().warn(f'goal "{nm}" unreachable {a.goal_retries}x — skipped')
            self.goals = [gl for gl in self.goals if gl.name != nm]
            self.hold_t0 = self.clock()     # skipping a goal is progress: restart the hold clock
        if path is None:
            self.get_logger().warn(f'no plan ({dt:.1f} s) to: '
                                   + ', '.join(gl.name for gl in self.goals))
            return False
        self.seg_ends = ends
        self.trk = Tracker(path[:, :2], a.lookahead, a.steer_lock_deg)
        L = cumlen(path[:, :2])[-1]
        self.get_logger().info(f'PLAN {L:.1f} m in {dt:.1f} s via '
                               + ' -> '.join(gl.name for gl, _ in ends))
        if a.plot:
            self.plot_nav(path[:, :2], cm)
        return True

    def make_escape(self):
        """No forward route: plan a reverse move. True if one was chosen."""
        a = self.a
        if self.n_escapes >= a.max_escapes:
            return False
        rear, yaw = self.rear()
        cm = self.costmap()
        e = plan_escape(cm, (rear[0], rear[1], yaw), self.goals, self.circles,
                        a.min_clearance, a.steer_lock_deg - 3.0)
        if e is None:
            self.get_logger().warn('no reverse move fits either')
            return False
        sd, L, end, path = e
        self.n_escapes += 1
        self.esc = (sd, L)
        self.get_logger().warn(
            f'ESCAPE {self.n_escapes}/{a.max_escapes}: reverse {L:.1f} m, wheel {sd:+.0f} deg'
            + (' — forward route exists from there' if path is not None else
               ' — turning toward the next goal, will look again'))
        return True

    def goals_passed(self):
        """Drop goals the tracker has gone past."""
        while self.seg_ends and self.trk.idx >= self.seg_ends[0][1] - 3:
            gl, _ = self.seg_ends.pop(0)
            self.goals = [g for g in self.goals if g is not gl]
            self.get_logger().info(f'goal "{gl.name}" reached')

    def path_blocked(self):
        """Live lidar on the path ahead (footprint, out to --check-ahead). Returns
        metres along to the block, or None."""
        trk = self.trk
        s0 = trk.s[trk.idx]
        j = int(np.searchsorted(trk.s, s0 + self.a.check_ahead)) + 1
        seg = trk.path[trk.idx:j]
        if len(seg) < 3:
            return None
        pts = self.lidar_map_xy(skip_near_body=self.a.lidar_margin + 0.10)
        clr, at = footprint_clearance(seg, pts, self.a.axle_x, step=2)
        if clr is not None and clr < self.a.lidar_margin:
            return float(trk.s[trk.idx + at] - s0)
        return None

    def plot_nav(self, path, cm):
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
        except Exception as e:
            self.get_logger().warn(f'no plot: {e}')
            return
        fig, ax = plt.subplots(figsize=(10, 7))
        r, c = np.nonzero(cm.blocked)
        ax.plot(cm.ox + (c + 0.5) * cm.res, cm.oy + (r + 0.5) * cm.res, 'k.', ms=0.5)
        ax.plot(path[:, 0], path[:, 1], 'b-', lw=1, label='rear-axle plan')
        for gl in self.goals:
            ax.plot(gl.x, gl.y, 'r^', ms=6)
            ax.text(gl.x + 0.1, gl.y + 0.1, gl.name, fontsize=7, color='r')
        ax.plot(*self.pose[:2], 'go', label='front lidar now')
        ax.set_xlim(path[:, 0].min() - 3, path[:, 0].max() + 3)
        ax.set_ylim(path[:, 1].min() - 3, path[:, 1].max() + 3)
        ax.set_aspect('equal')
        ax.grid(True, lw=0.3)
        ax.legend(fontsize=8)
        fig.savefig(self.a.plot, dpi=110, bbox_inches='tight')
        plt.close(fig)

    def replan(self, why):
        self.drive(0.0, 0.0)
        self.n_replans += 1
        self.why_plan = why
        self.get_logger().warn(f'REPLAN #{self.n_replans} ({why})')
        self.goto('PLAN')

    # ---------- start ----------
    def start(self, now):
        a = self.a
        bx, by, yaw = self.pose
        home = (bx, by) if a.home_x is None else (a.home_x, a.home_y)
        self.base0 = home
        self.goals = lap_goals((a.col_x, a.col_y), a.radius, home, a.axle_x)
        self.get_logger().info(
            f'START base_link ({bx:+.2f}, {by:+.2f}) heading {math.degrees(yaw):+.0f} deg | '
            f'wheel {self.steer_deg:+.1f} deg | map pose age {self.pose_age:.2f} s | '
            f'goals: ' + ', '.join(f'{g.name} ({g.x:+.2f},{g.y:+.2f})' for g in self.goals))
        ok = self.make_plan()
        if a.dry_run:
            if not ok:
                self.make_escape()          # logs the reverse move it would make
            self.halt('dry run — plan made, no motion' if ok else 'dry run — no forward plan from here')
            return
        self.t_start = now
        if not ok:                          # something in the way (a person?): wait and re-try
            self.get_logger().warn(f'no route yet — re-trying every {HOLD_RETRY_S:.0f} s for up '
                                   f'to {a.hold_timeout:.0f} s')
            self.t_try = self.clock()
            self.after_resume = 'ALIGN' if abs(self.steer_deg) > START_ALIGN_DEG else 'FOLLOW'
            self.goto('PLAN')
            return
        self.t_planned = self.clock()       # planning blocked the callbacks: wait for fresh data
        self.after_resume = 'ALIGN' if abs(self.steer_deg) > START_ALIGN_DEG else 'FOLLOW'
        self.goto('RESUME')

    # ---------- loop ----------
    def read_pose(self):
        """Pose = latest map->odom (slam_toolbox correction, updates every few s) composed
        with latest odom->base_link (rf2o, 10 Hz). Freshness = the rf2o part only. A
        jump (localisation correction) is flagged for a re-plan, not a halt."""
        try:
            mo = self.tfb.lookup_transform('map', 'odom', Time())
            ob = self.tfb.lookup_transform('odom', 'base_link', Time())
        except Exception:
            return True
        now = self.get_clock().now()
        self.pose_age = (now - Time.from_msg(ob.header.stamp)).nanoseconds * 1e-9
        self.map_age = (now - Time.from_msg(mo.header.stamp)).nanoseconds * 1e-9

        def xyyaw(t):
            tr, q = t.transform.translation, t.transform.rotation
            return tr.x, tr.y, math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        mx, my, myaw = xyyaw(mo)
        ox, oy, oyaw = xyyaw(ob)
        c, sn = math.cos(myaw), math.sin(myaw)
        new = (mx + c * ox - sn * oy, my + sn * ox + c * oy, wrap_pi(myaw + oyaw))
        if self.pose is not None and new[:2] != self.pose[:2]:
            step = math.hypot(new[0] - self.pose[0], new[1] - self.pose[1])
            if step > JUMP_M:
                if self.state != 'WAIT':
                    self.jumped = step
            elif self.state == 'FOLLOW':
                self.dist += step
        if self.pose is None or new != self.pose:
            self.pose_t = self.clock()
        self.pose = new
        return True

    def stale_reason(self, now):
        if now - self.scan_t > 0.5:
            return 'scan stale'
        if now - self.status_t > 0.5:
            return 'bridge status stale'
        if self.pose_age is None or self.pose_age > self.a.pose_stale_s:
            return f'odometry pose stale ({self.pose_age if self.pose_age is None else round(self.pose_age, 2)} s)'
        return None

    def check_guards(self, now):
        a = self.a
        if now - self.t_start > a.max_run:
            return f'time limit {a.max_run:.0f} s'
        if self.estopped:
            return 'bridge is E-stopped'
        if self.steer_fault:
            return f'steering fault: {self.steer_fault}'
        if overdriven(self.target_v, self.v_fwd, self.v_rev):
            return (f'bridge is targeting {self.target_v:.2f} V — proportional mode. Restart '
                    f'agv_motor_bridge.py without fixed_speed:=false')
        if self.steer_deg is None:
            return 'no wheel angle from the bridge'
        if abs(self.steer_deg) > a.steer_lock_deg + 25.0:
            return f'wheel at {self.steer_deg:+.1f} deg — outside the steering range, re-home'
        if (self.steer_ang and now - self.steer_since > STEER_DEAD_S
                and abs(self.steer_deg - self.steer_from) < STEER_DEAD_DEG):
            return (f'steering not responding — wheel still at {self.steer_deg:+.1f} deg after '
                    f'{STEER_DEAD_S:.1f} s. Check the 24 V supply / BTS7960.')
        if self.n_replans > a.max_replans:
            return f'{a.max_replans} re-plans used'
        return None

    def tick(self):
        if self.state == 'DONE':
            self.drive(0.0, 0.0)
            return
        a = self.a
        now = self.clock()
        if not self.read_pose():
            return
        if self.state == 'WAIT':
            return MapLap.tick(self)        # waits for inputs, then calls self.start()

        bad = self.check_guards(now)
        if bad:
            self.halt(bad)
            return

        # stale data: stop and wait (never drive on old data), go on when it is back
        if self.state not in ('PLAN', 'RESUME'):        # planning blocks the callbacks
            stale = self.stale_reason(now)
            if stale:
                if self.state != 'PAUSE':
                    self.pause_from = self.state
                    self.drive(0.0, 0.0)
                    self.get_logger().warn(f'PAUSE ({stale}) — stopped until it is back')
                    self.goto('PAUSE')
                self.steer_ang = 0.0
                self.drive(0.0, 0.0)
                if now - self.t_state > a.stale_halt_s:
                    self.halt(f'{stale} for {a.stale_halt_s:.0f} s')
                return
            if self.state == 'PAUSE':
                self.get_logger().info(f'data back after {now - self.t_state:.1f} s')
                self.t_planned = now
                self.after_resume = (self.pause_from
                                     if self.pause_from in ('FOLLOW', 'HOLD', 'ALIGN', 'ESC_STEER')
                                     else 'FOLLOW' if self.pause_from == 'FWD_PRIME'
                                     else 'PLAN' if self.pause_from.startswith('ESC')
                                     else 'FOLLOW')
                self.goto('RESUME')
                return

        if self.jumped is not None:
            step, self.jumped = self.jumped, None
            if self.state in ('FOLLOW', 'HOLD'):
                self.replan(f'map pose corrected by {step:.2f} m')
                return

        t_in = now - self.t_state
        x, y = self.xy
        front = corridor_min(x, y, a.half_width, a.noise_reject)
        ahead = 99.0 if front is None else front
        rear, yaw = self.rear()
        trk = self.trk
        seen = (f'pos ({self.pose[0]:+.2f}, {self.pose[1]:+.2f}) hdg {math.degrees(yaw):+4.0f} | '
                + ('no path | ' if trk is None else
                   f'{trk.s[trk.idx]:4.1f}/{trk.s[-1]:.1f} m, off {trk.xte:.2f} m | ')
                + f'next '
                f'{self.goals[0].name if self.goals else "-"} | lidar '
                f'{"  -- " if front is None else f"{front:5.2f}"} | wheel '
                f'{self.steer_deg:+5.1f} -> {self.target:+.0f}')

        if self.state == 'ALIGN':
            self.drive(0.0, self.steer(0.0))
            if self.holding or t_in > TURN_MAX_S:
                self.goto('FOLLOW')
            return

        if self.state in ('RESTART', 'PLAN', 'RESUME', 'HOLD'):
            self.steer_ang = 0.0
            self.drive(0.0, 0.0)

        if self.state == 'RESTART':
            if t_in >= a.restart_pause_s:
                self.goto('FOLLOW')
            return

        if self.state == 'PLAN':
            if self.hold_t0 is None:
                self.hold_t0 = now
            if t_in < PLAN_SETTLE_S or now - self.t_try < HOLD_RETRY_S:
                return
            if self.pose_age is None or self.pose_age > a.pose_stale_s:
                return                      # wait for a fresh pose to plan from
            self.t_try = now
            if self.make_plan():
                self.hold_t0 = None
                self.t_planned = self.clock()
                self.goto('RESUME')
            elif self.make_escape():
                self.hold_t0 = None
                self.t_planned = self.clock()   # planning blocked the callbacks
                self.after_resume = 'ESC_STEER'
                self.goto('RESUME')
            elif now - self.hold_t0 > a.hold_timeout:
                self.halt(f'no route for {a.hold_timeout:.0f} s — {seen}')
            return

        if self.state == 'RESUME':
            # drive again only on scan, status and pose that all arrived after the plan
            tp = self.t_planned
            if (self.scan_t > tp and self.status_t > tp
                    and self.pose_age is not None and self.pose_age <= a.pose_stale_s):
                nxt = self.after_resume
                self.after_resume = 'FOLLOW'
                if self.fwd_prime and nxt in ('FOLLOW', 'ALIGN'):
                    nxt = 'FWD_PRIME'
                self.goto(nxt)
            elif t_in > 2.0:                # data not back: wait in PAUSE (halts after --stale-halt-s)
                self.pause_from = self.after_resume
                self.get_logger().warn('PAUSE (no fresh scan / bridge status / pose after planning)')
                self.goto('PAUSE')
            return

        if self.state == 'FWD_PRIME':
            # after a reverse the controller ignores a forward given as the relay switches
            # back (run 8: 3 of 3 such starts stalled 8 s): pulse forward, idle, then drive
            self.steer_ang = 0.0
            if t_in < PRIME_S and ahead > a.stop_distance:
                self.drive(a.speed, 0.0)
            elif t_in < PRIME_S + PRIME_PAUSE_S:
                self.drive(0.0, 0.0)
            else:
                self.fwd_prime = False
                self.goto('FOLLOW')
            return

        if self.state in ('ESC_STEER', 'ESC_PRIME', 'ESC_REV'):
            back = rear_min(x, y, a.half_width, a.noise_reject)
            if self.state == 'ESC_STEER':           # standing still, wheel to the escape angle
                self.drive(0.0, self.steer(self.esc[0]))
                if self.holding or t_in > TURN_MAX_S:
                    self.steer_ang = 0.0
                    self.drive(0.0, 0.0)
                    self.goto('ESC_PRIME')
                return
            if back is not None and back <= a.rev_stop_distance:
                self.drive(0.0, 0.0)
                self.get_logger().warn(f'reverse stopped: {back:.2f} m behind — {seen}')
                self.fwd_prime = True
                self.goto('PLAN')
                return
            self.steer_ang = 0.0
            if self.state == 'ESC_PRIME':           # the controller ignores a reverse given as
                if t_in < PRIME_S:                  # the relay switches: pulse, idle, then go
                    self.drive(-a.speed, 0.0)
                elif t_in < PRIME_S + PRIME_PAUSE_S:
                    self.drive(0.0, 0.0)
                else:
                    self.esc_p0 = self.pose
                    self.esc_last = 0.0
                    self.esc_t_move = now
                    self.goto('ESC_REV')
                return
            # ESC_REV
            bx, by, byaw = self.esc_p0
            dx, dy = self.pose[0] - bx, self.pose[1] - by
            along = dx * math.cos(byaw) + dy * math.sin(byaw)   # + = forward
            if along > REV_WRONG_M:
                self.halt(f'moved FORWARD {along:.2f} m while reversing — the direction relay '
                          f'is not switching')
                return
            moved = math.hypot(dx, dy)
            if moved - self.esc_last > 0.03:        # still moving back
                self.esc_last = moved
                self.esc_t_move = now
            if moved >= self.esc[1] or now - self.esc_t_move > REV_STALL_S or t_in > REV_MAX_S:
                self.drive(0.0, 0.0)
                why = ('done' if moved >= self.esc[1] else 'not moving' if now - self.esc_t_move
                       > REV_STALL_S else 'time limit')
                self.get_logger().info(f'reverse {why}: {moved:.2f} m — {seen}')
                self.fwd_prime = True
                self.goto('PLAN')
                return
            self.drive(-a.speed, 0.0)
            self.get_logger().info(f'REVERSE {moved:.2f}/{self.esc[1]:.1f} m | behind '
                                   f'{"--" if back is None else f"{back:.2f}"} | {seen}',
                                   throttle_duration_sec=0.5)
            return

        if self.state == 'HOLD':
            if self.blocked(x, y, ahead, a.resume_margin) is None:
                if self.clear_since is None:
                    self.clear_since = now
                if now - self.clear_since >= a.resume_s and t_in >= BRAKE_PULSE_S:
                    self.goto('FOLLOW')
                    return
            else:
                self.clear_since = None
                if t_in >= a.replan_after_s:
                    self.replan(f'held {t_in:.0f} s by an obstacle')
                    return
            self.get_logger().info(f'HOLD {seen}', throttle_duration_sec=1.0)
            return

        # ---------- FOLLOW ----------
        target, done = trk.update(rear, yaw)
        self.max_xte = max(self.max_xte, trk.xte)
        self.goals_passed()
        if done:
            self.drive(0.0, 0.0)
            bx, by = self.base0
            back = math.hypot(self.pose[0] - bx, self.pose[1] - by)
            if back <= a.home_tol or not self.goals:
                self.halt(f'route complete — front lidar {back:.2f} m from home, '
                          f'{self.dist:.1f} m driven, {self.n_replans} re-plans')
            else:
                self.replan(f'path ended {back:.2f} m from home')
            return
        why = self.blocked(x, y, ahead)
        if why:
            self.drive(0.0, 0.0)
            self.get_logger().warn(f'STOP ({why}) — {seen}')
            self.n_stops += 1
            self.goto('HOLD')
            return
        if trk.xte > a.replan_xte:
            self.replan(f'{trk.xte:.2f} m off the path')
            return
        if now - self.t_check >= CHECK_EVERY_S:
            self.t_check = now
            at = self.path_blocked()
            if at is not None:
                self.replan(f'lidar obstacle on the path {at:.1f} m ahead')
                return

        # map heading must turn the same way as the wheel
        sgn = 0 if abs(self.steer_deg) < 12.0 else (1 if self.steer_deg > 0 else -1)
        if sgn == 0 or self.ww is None or self.ww[0] != sgn:
            self.ww = [sgn, self.dist, yaw]
        elif self.dist - self.ww[1] >= WRONG_WAY_M:
            turned = math.degrees(wrap_pi(yaw - self.ww[2]))
            if turned * sgn < -WRONG_WAY_DEG:
                self.halt(f'map heading turned {turned:+.0f} deg with the wheel '
                          f'{"left" if sgn > 0 else "right"} — map/TF sign is wrong')
                return
            self.ww = [sgn, self.dist, yaw]

        # driving but the map pose is not moving
        self.stall.append((now, self.pose[0], self.pose[1]))
        while len(self.stall) > 1 and now - self.stall[1][0] >= a.stall_s:
            self.stall.pop(0)
        t0, x0, y0 = self.stall[0]
        if now - t0 >= a.stall_s:
            moved = math.hypot(self.pose[0] - x0, self.pose[1] - y0)
            if moved < STALL_MOVE_M:
                if self.n_restarts >= a.max_restarts:
                    self.halt(f'not moving: {moved:.2f} m in {a.stall_s:.0f} s of drive, '
                              f'{self.n_restarts} restarts used — {seen}')
                    return
                self.n_restarts += 1
                self.drive(0.0, 0.0)
                self.get_logger().warn(f'STALL ({moved:.2f} m in {a.stall_s:.0f} s) — stop and '
                                       f'drive off ({self.n_restarts}/{a.max_restarts}) — {seen}')
                self.goto('RESTART')
                return

        self.drive(a.speed, self.steer(target))
        self.get_logger().info(f'FOLLOW {seen}', throttle_duration_sec=0.5)


# ================= main =================
def build_parser():
    p = lap_parser()
    p.description = 'AGV: reach map goals (round a column and home), re-planning live'
    p.set_defaults(stop_distance=0.3, side_clear=0.3)
    p.add_argument('--replan-xte', type=float, default=0.6,
                   help='re-plan when this far off the path, m')
    p.add_argument('--check-ahead', type=float, default=3.0,
                   help='check the path this far ahead against the lidar, m')
    p.add_argument('--lidar-margin', type=float, default=0.10,
                   help='footprint nearer a lidar point than this on the path ahead = blocked, m')
    p.add_argument('--replan-after-s', type=float, default=4.0,
                   help='held this long by an obstacle: plan round it')
    p.add_argument('--max-replans', type=int, default=25)
    p.add_argument('--goal-retries', type=int, default=2,
                   help='skip a column waypoint after this many failed plans')
    p.add_argument('--plan-timeout', type=float, default=8.0, help='per goal, s')
    p.add_argument('--max-escapes', type=int, default=8,
                   help='reverse moves allowed to get out of spots with no forward route')
    p.add_argument('--rev-stop-distance', type=float, default=0.3,
                   help='reverse stops for anything this near behind the body (rear lidar), m')
    p.add_argument('--stale-halt-s', type=float, default=10.0,
                   help='scan / bridge / odometry missing this long (AGV stopped meanwhile): halt')
    p.add_argument('--home-tol', type=float, default=0.4,
                   help='done when the front lidar is this near home, m')
    return p


def main():
    p = build_parser()
    a = p.parse_args()
    if a.radius < 1.3:
        p.error('radius below 1.3 m needs more than the 35 deg steering lock')
    if (a.home_x is None) != (a.home_y is None):
        p.error('give both --home-x and --home-y')
    if a.speed <= 0.0:
        p.error('--speed must be positive (it never reverses)')

    print('=' * 70)
    print('  AGV MAP NAV  (SLAM pose, live re-planning, reverses out of dead ends)')
    print(f'  round ({a.col_x:+.2f}, {a.col_y:+.2f}) r {a.radius:.1f} m anticlockwise, then home')
    print(f'  stop <= {a.stop_distance:.2f} m ahead | re-plan: blocked path / held '
          f'{a.replan_after_s:.0f} s / off path {a.replan_xte:.1f} m | limit {a.max_run:.0f} s')
    if a.dry_run:
        print('  *** DRY RUN — plans and checks, commands no motion ***')
    print('=' * 70, flush=True)

    rclpy.init()
    if not a.dry_run:
        if not a.yes and input('Room clear of people and power within reach? '
                               '(yes/no): ').strip().lower() != 'yes':
            print('Aborting.')
            rclpy.shutdown()
            return
        for i in (3, 2, 1):
            print(f'  starting in {i} …', flush=True)
            time.sleep(1.0)

    node = MapNav(a)

    def on_sig(_s, _f):
        print('\nstop signal — stopping AGV')
        node.halt('user abort')
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    try:
        while rclpy.ok() and node.state != 'DONE':
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.halt('shutdown')
        print(f'\nRESULT: {node.result or "shutdown"}  ({node.n_stops} stops, '
              f'{node.n_replans} re-plans, {node.n_restarts} stall restarts)', flush=True)
        if node.pose is not None:
            print(f'  end pose ({node.pose[0]:+.2f}, {node.pose[1]:+.2f}) heading '
                  f'{math.degrees(node.pose[2]):+.0f} deg | driven {node.dist:.1f} m | max off '
                  f'path {node.max_xte:.2f} m', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
