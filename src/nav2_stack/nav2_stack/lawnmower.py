"""Lawnmower legs for autonomous_trials' waypoint_mode "lawnmower" (lawnmower_drive path: S-curve
lanes driven in path mode; zigzag / zigzag_heading: one planned goal per lane, see zigzag_legs).

Lanes run along x, `spacing` apart in y. Each lane is the longest stretch at its height that keeps
CLEARANCE from everything occupied in the Nav2 map (walls and craters), at least MIN_LANE long; only
the largest block of consecutive lanes is used. Lane changes are S-curves of two R_TURN arcs that
shift the rover one lane sideways while it keeps its heading, so with path mode's one-gear-per-leg
rule the lanes alternate forward / reverse and there are no turnarounds.

One leg (one trial / bag) = the S-curve onto a lane + the lane. Passes alternate up and down; every
pass shifts its lanes by spacing / PASS_SHIFTS against the previous one (cycling through PASS_SHIFTS
positions), so consecutive passes drive the strips in between instead of the same lanes again. The
number of lanes per pass is whatever fits at its positions. Between passes the rover changes onto the
next pass's lane nearest to it with a shorter S-curve. Deterministic for a given map and spacing, so
leg i is the same on a resumed run.
"""
import math
from typing import List, Tuple

import numpy as np

from nav2_stack.spiral import CLEARANCE, DENSE_STEP

SPACING = 0.4      # m between lanes (12/11: was 0.8)
R_TURN = 1.5       # m, S-curve arcs (the planner's minimum turning radius)
MIN_LANE = 3.0     # m, shorter lanes are left out
PASS_SHIFTS = 3    # lane positions per spacing: each pass is shifted by spacing / PASS_SHIFTS
# zigzag lane ends (the planner's goals) must fit the whole rover lying along the lane: the end point's
# CLEARANCE alone let ends sit ~0.4 m from a crater edge, where no E-W pose is collision-free and the
# planner fails ("no valid path found", 11/23 bag_05 / bag_07 at CraterNE's x = 1.00 ends). Each end is
# pulled in along the lane in END_STEP steps until the footprint fits at every heading within
# END_YAW_TOL of E-W, END_MARGIN clear of occupied map cells.
ROVER_HALF = (0.37, 0.23)   # m, half length / width of the costmaps' footprint (nav2_param2.yaml)
END_MARGIN = 0.05           # m (the global costmap's resolution)
END_YAW_TOL = 20.0          # deg, = lawnmower_heading_tolerance
END_STEP = 0.05             # m
# zigzag: the bottom and the top lane are each also driven along their whole length ONCE per run
# (one extra leg each): the very first lane (bottom, the run's start) and the first pass's last lane
# (top). Without them the zigzag only crosses the edge lanes diagonally, and as the goal checker ends
# every leg ~0.45 m short, the north / south edges stayed uncovered (12/11 0.4 m run: 73 % of its
# remaining integrated variance in the north strip, only ~2.7 passes in 30 legs). Edge legs are
# driven as an explicit path (edge_path, follow_mode path), not planned: planned from where the
# previous diagonal leg stopped (off the lane, nose pointing inward), the planner's arc mode curved
# right through the middle (12/11 edge-lane run, trials 12 / 24 sagged 0.3-0.6 m off the lane).
EDGE_LANES = True
EDGE_MIN_RADIUS = 0.8       # m, tightest curvature of edge_path's blend onto the lane
# an edge lane not driven well (edge_coverage < EDGE_MIN_COVER) is driven straight back once, as the
# next trial (autonomous_trials, edge_returns.csv); the zigzag then continues mirrored (mirror_leg).
# Calibrated on the 12/11 runs: the one straight edge lane 0.97, the offset / curved ones 0.00-0.64.
EDGE_TOL = 0.12             # m, a lane point counts as driven within this of the lane's height
EDGE_MIN_COVER = 0.8        # share of the lane (start .. far end - EDGE_SKIP_END) driven
EDGE_SKIP_END = 0.5         # m before the far end the goal checker stops the rover anyway


def _footprint_fits(clearance, x: float, y: float, yaw_tol_deg: float = END_YAW_TOL) -> bool:
    """The rover footprint (+ END_MARGIN) centred at (x, y) touches no non-free map cell at any
    heading within yaw_tol_deg of E-W (5 deg steps; the rectangle is symmetric, so W is the same)."""
    hl, hw = ROVER_HALF[0] + END_MARGIN, ROVER_HALF[1] + END_MARGIN
    u, v = np.meshgrid(np.linspace(-hl, hl, int(2 * hl / 0.02) + 1),
                       np.linspace(-hw, hw, int(2 * hw / 0.02) + 1))
    u, v = u.ravel(), v.ravel()
    n = int(math.ceil(yaw_tol_deg / 5.0))
    for yaw in np.radians(np.linspace(-yaw_tol_deg, yaw_tol_deg, 2 * n + 1) if n else [0.0]):
        px = x + math.cos(yaw) * u - math.sin(yaw) * v
        py = y + math.sin(yaw) * u + math.cos(yaw) * v
        c = np.floor((px - clearance.ox) / clearance.res).astype(int)
        r = clearance.h - 1 - np.floor((py - clearance.oy) / clearance.res).astype(int)
        inside = (c >= 0) & (c < clearance.w) & (r >= 0) & (r < clearance.h)
        if not inside.all() or (clearance.dist[r, c] <= 0).any():
            return False
    return True


def _fit_ends(clearance, y: float, a: float, b: float, yaw_tol_deg: float):
    """(a, b) pulled in until the footprint fits at both ends (see ROVER_HALF). Applied to the
    lanes already chosen, so the lanes / passes themselves stay as without it."""
    while b - a > 1.0 and not _footprint_fits(clearance, a, y, yaw_tol_deg):
        a += END_STEP
    while b - a > 1.0 and not _footprint_fits(clearance, b, y, yaw_tol_deg):
        b -= END_STEP
    return a, b


class LaneLeg:
    def __init__(self, points, lane: int, n_lanes: int, direction: int, going_up: bool,
                 pass_no: int = 1, shift: float = 0.0):
        self.points = points                  # dense, DENSE_STEP apart
        self.lane, self.n_lanes = lane, n_lanes
        self.direction, self.going_up = direction, going_up
        self.pass_no, self.shift = pass_no, shift

    @property
    def length(self) -> float:
        p = np.asarray(self.points)
        return float(np.hypot(*np.diff(p, axis=0).T).sum()) if len(p) > 1 else 0.0

    @property
    def label(self) -> str:
        return (f"pass {self.pass_no} ({'up' if self.going_up else 'down'}, lanes shifted "
                f"+{self.shift:.2f} m) lane {self.lane + 1}/{self.n_lanes} towards "
                f"{'+x' if self.direction > 0 else '-x'}")


def s_curve(x0: float, y0: float, direction: int, dy: float, r: float = R_TURN) -> List[Tuple[float, float]]:
    """S-curve from (x0, y0) travelling along x in `direction` (+1/-1), shifting dy sideways."""
    theta = math.acos(1.0 - abs(dy) / (2.0 * r))
    n = int(math.ceil(r * theta / DENSE_STEP))
    ds = r * theta / n
    x, y, th = x0, y0, 0.0 if direction > 0 else math.pi
    first = math.copysign(1.0, dy) * direction       # +1: turn left first (towards the new lane)
    pts = []
    for turn in (first, -first):
        for _ in range(n):
            mid = th + turn * ds / (2.0 * r)
            x += ds * math.cos(mid); y += ds * math.sin(mid); th += turn * ds / r
            pts.append((x, y))
    return pts


def _lanes_at(clearance, spacing, clr, off):
    """Largest block of consecutive lanes at y = map bottom + off + k * spacing."""
    ok = lambda x, y: clearance(x, y) >= clr
    xs = np.arange(clearance.ox, clearance.ox + clearance.w * clearance.res, DENSE_STEP)
    y_lo, y_hi = clearance.oy, clearance.oy + clearance.h * clearance.res
    lanes = []
    for y in np.arange(y_lo + off, y_hi, spacing):
        good = np.array([ok(x, y) for x in xs])
        runs, start = [], None
        for i, v in enumerate(np.r_[good, False]):
            if v and start is None:
                start = i
            if not v and start is not None:
                runs.append((xs[start], xs[i - 1])); start = None
        run = max(runs, key=lambda r: r[1] - r[0]) if runs else None
        lanes.append((float(y), *run) if run and run[1] - run[0] >= MIN_LANE else None)
    blocks, cur = [], []
    for lane in lanes + [None]:
        if lane:
            cur.append(lane)
        elif cur:
            blocks.append(cur); cur = []
    return max(blocks, key=lambda b: (len(b), sum(l[2] - l[1] for l in b))) if blocks else []


def _lanes(clearance, spacing, clr):
    """(offset, lanes) with the most lanes (then the most lane length), offsets in 0.1 m steps."""
    best = (0.0, [])
    for off in np.arange(0.0, spacing, 0.1):
        b = _lanes_at(clearance, spacing, clr, off)
        if (len(b), sum(l[2] - l[1] for l in b)) > (len(best[1]), sum(l[2] - l[1] for l in best[1])):
            best = (float(off), b)
    return best


def _sequence(clearance, spacing, clr, n, fit_yaw=None):
    """The lanes of the first n legs: (y, a, b, pass_no, shift, index in pass, lanes in pass, up).
    fit_yaw (deg, zigzag): every lane end pulled in until the rover fits there within fit_yaw of
    E-W (_fit_ends); None = as found."""
    base, first = _lanes(clearance, spacing, clr)
    if len(first) < 2:
        return []
    passes = {}
    seq, p, last_y = [], 0, None
    while len(seq) < n:
        k = p % PASS_SHIFTS
        if k not in passes:
            off = (base + k * spacing / PASS_SHIFTS) % spacing
            passes[k] = first if k == 0 else _lanes_at(clearance, spacing, clr, off)
            if fit_yaw is not None:
                passes[k] = [(y, *_fit_ends(clearance, y, a, b, fit_yaw)) for y, a, b in passes[k]]
        lanes = passes[k]
        if len(lanes) < 2:                      # a shift with too few lanes: skip it
            p += 1
            continue
        up = p % 2 == 0
        order = sorted(range(len(lanes)), key=lambda j: lanes[j][0], reverse=not up)
        if last_y is not None:                  # start at the lane nearest the rover, never the same one
            cand = [j for j in order if abs(lanes[j][0] - last_y) > 1e-6]
            j0 = min(cand, key=lambda j: abs(lanes[j][0] - last_y))
            order = order[order.index(j0):]
        for j in order:
            y, a, b = lanes[j]
            shift = (k * spacing / PASS_SHIFTS)
            seq.append((y, a, b, p + 1, shift, j, len(lanes), up))
            last_y = y
        p += 1
    return seq[:n]


def lawnmower_legs(clearance, n_legs: int, spacing: float = SPACING, clr: float = CLEARANCE) -> List[LaneLeg]:
    """The first n_legs legs (see module docstring); [] if fewer than 2 lanes fit."""
    seq = _sequence(clearance, spacing, clr, n_legs + 1)
    if len(seq) < 2:
        return []
    ok = lambda pts: all(clearance(x, y) >= clr for x, y in pts)
    legs, d, x_end = [], +1, None
    for i in range(min(n_legs, len(seq) - 1)):
        yc, ac, bc, pass_no, shift, j, n_in_pass, up = seq[i]
        yn, an, bn = seq[i + 1][:3]
        if i == 0:
            head, x0 = [], ac
        else:
            head = s_curve(x_end, seq[i - 1][0], d, yc - seq[i - 1][0])
            x0 = head[-1][0]
        far = bc if d > 0 else ac                       # lane end in the travel direction ...
        far = min(far, bn) if d > 0 else max(far, an)   # ... where the next lane is still there
        while not ok(s_curve(far, yc, -d, yn - yc)) and (far - x0) * d > 0.5:
            far -= 0.1 * d                              # pull in until the next S-curve fits
        lane = [(x, yc) for x in np.arange(x0, far + 1e-9 * d, DENSE_STEP * d)]
        legs.append(LaneLeg(head + lane, j, n_in_pass, d, up, pass_no, shift))
        x_end, d = far, -d
    return legs


class ZigzagLeg:
    """One zigzag trial: a single goal, the end of the next lane on the other side
    (planned and driven like a GP goal). points = [where the leg starts, the goal]."""

    def __init__(self, start, goal, lane: int, n_lanes: int, direction: int, going_up: bool,
                 pass_no: int, shift: float, edge: bool = False, ends=None):
        self.points = [tuple(start), tuple(goal)]
        self.ends = ends        # (y, a, b): the goal lane's height and west / east ends
        self.lane, self.n_lanes = lane, n_lanes
        self.direction, self.going_up = direction, going_up    # direction: +1 = goal on the east side
        self.pass_no, self.shift = pass_no, shift
        self.edge = edge        # along an outermost lane to its other end (EDGE_LANES)

    @property
    def length(self) -> float:
        (x0, y0), (x1, y1) = self.points
        return math.hypot(x1 - x0, y1 - y0)

    @property
    def yaw(self) -> float:
        """Heading along the lanes in the direction of travel (E = 0, W = pi)."""
        return 0.0 if self.direction > 0 else math.pi

    @property
    def label(self) -> str:
        return (f"zigzag pass {self.pass_no} ({'up' if self.going_up else 'down'}, lanes shifted "
                f"+{self.shift:.2f} m) {'EDGE LANE along' if self.edge else 'to'} lane "
                f"{self.lane + 1}/{self.n_lanes}'s {'east' if self.direction > 0 else 'west'} end")


def zigzag_start(clearance, spacing: float = SPACING, clr: float = CLEARANCE,
                 end_yaw_tol: float = END_YAW_TOL):
    """Where the zigzag starts (the first lane's west end) and a point 1 m east of it."""
    seq = _sequence(clearance, spacing, clr, 1, end_yaw_tol)
    if not seq:
        return None
    y, a = seq[0][0], seq[0][1]
    return [(a, y), (a + 1.0, y)]


def zigzag_legs(clearance, n_legs: int, spacing: float = SPACING, clr: float = CLEARANCE,
                end_yaw_tol: float = END_YAW_TOL) -> List[ZigzagLeg]:
    """Zigzag across the lanes of lawnmower_legs (same passes and shifts, but every lane end
    pulled in until the rover fits there along E-W within end_yaw_tol, see ROVER_HALF): start
    at the first lane's west end, then every leg's goal is the next lane's end on the
    other side -- east, west, east, ... -- one lane further north (south on the way
    back). EDGE_LANES: the first (bottom) lane and, once, the top lane are also driven along,
    one extra leg each (leg.edge; driven as edge_path). [] if fewer than 2 lanes fit."""
    seq = _sequence(clearance, spacing, clr, n_legs + 2, end_yaw_tol)
    if len(seq) < 2:
        return []
    legs, d = [], +1
    prev = (seq[0][1], seq[0][0])

    def edge_leg(i):
        """EDGE_LANES: along seq[i]'s lane from the end the rover is at to the other end."""
        nonlocal prev, d
        y, a, b, pass_no, shift, j, n_in_pass, up = seq[i]
        goal = (b if d > 0 else a, y)
        legs.append(ZigzagLeg(prev, goal, j, n_in_pass, d, up, pass_no, shift, edge=True, ends=(y, a, b)))
        prev, d = goal, -d

    top_done = False
    if EDGE_LANES:
        edge_leg(0)                              # the first (bottom) lane, west -> east
    for i in range(1, len(seq)):
        if len(legs) >= n_legs:
            break
        y, a, b, pass_no, shift, j, n_in_pass, up = seq[i]
        goal = (b if d > 0 else a, y)
        legs.append(ZigzagLeg(prev, goal, j, n_in_pass, d, up, pass_no, shift, ends=(y, a, b)))
        prev, d = goal, -d
        last_in_pass = i + 1 < len(seq) and seq[i + 1][3] != pass_no
        if EDGE_LANES and last_in_pass and up and not top_done and len(legs) < n_legs:
            edge_leg(i)                          # the top lane (end of the first pass up), once
            top_done = True
    return legs[:n_legs]


def mirror_leg(leg: "ZigzagLeg", prev: "ZigzagLeg" = None) -> "ZigzagLeg":
    """leg with east and west swapped: after an edge-lane return trip the rover is at the other end
    of the lane, so every later leg goes to the other end of its lane (and starts at the other end
    of prev's)."""
    y, a, b = leg.ends
    goal = (a if leg.direction > 0 else b, y)
    if prev is not None and prev.ends is not None:
        py, pa, pb = prev.ends
        start = (pa if prev.direction > 0 else pb, py)
    else:
        start = leg.points[1]
    return ZigzagLeg(start, goal, leg.lane, leg.n_lanes, -leg.direction, leg.going_up, leg.pass_no,
                     leg.shift, leg.edge, leg.ends)


def edge_coverage(xy, lane_y: float, x_start: float, x_far: float, tol: float = EDGE_TOL,
                  step: float = 0.1) -> float:
    """Share of the lane from x_start to EDGE_SKIP_END before x_far over which the rover (xy: (n, 2)
    driven positions) was within tol of the lane's height (lane points step m apart; one counts as
    driven if a driven position within tol in y and step in x exists)."""
    xy = np.asarray(xy, dtype=float)
    d = 1.0 if x_far >= x_start else -1.0
    xs = np.arange(x_start, x_far - d * EDGE_SKIP_END, d * step)
    if len(xy) == 0 or len(xs) == 0:
        return 0.0
    near_y = np.abs(xy[:, 1] - lane_y) < tol
    return float(np.mean([np.any(near_y & (np.abs(xy[:, 0] - x) < step)) for x in xs]))


def edge_path(start, lane_y: float, x_end: float, step: float = DENSE_STEP):
    """An edge leg's path from where the rover is (start = (x, y)): a cosine blend onto the lane's
    height (curvature radius >= EDGE_MIN_RADIUS), then straight along the lane to x_end. Dense,
    step m apart; driven with follow_mode path (the controller follows it, no planner)."""
    x0, y0 = start
    d = 1.0 if x_end >= x0 else -1.0
    dy = lane_y - y0
    # y(s) = y0 + dy (1 - cos(pi s / L)) / 2 has its tightest radius 2 L^2 / (pi^2 |dy|)
    L = max(0.5, math.sqrt(EDGE_MIN_RADIUS * math.pi ** 2 * abs(dy) / 2.0))
    L = min(L, abs(x_end - x0))
    pts = []
    n = max(2, int(math.ceil(L / step)))
    for k in range(n + 1):
        s = L * k / n
        pts.append((x0 + d * s, y0 + dy * (1.0 - math.cos(math.pi * s / L)) / 2.0 if L > 0 else lane_y))
    xs = x0 + d * L
    m = int(abs(x_end - xs) / step)
    pts += [(xs + d * step * k, lane_y) for k in range(1, m + 1)]
    if abs(pts[-1][0] - x_end) > 1e-6:
        pts.append((x_end, lane_y))
    return pts
