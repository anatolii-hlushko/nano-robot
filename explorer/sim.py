"""Scan-level simulator for testing the mapper without the tank.

A 2-D maze of wall segments (roughly the real one: corridor A, the T1 gap, passage B, channel C).
The simulated tank follows a scripted route; at each frame it gets the ideal range scan (same
format and field of view as floor.range_scan) plus noise, and odometry with realistic errors:
distance scale off by 3%, turns off by 5%, and a slow heading creep.

  python sim.py            runs with and without scan matching, prints errors, saves both maps
"""
import math
import os
import random
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from geometry import compose  # noqa: E402
from mapper import Mapper  # noqa: E402
import tank_shape  # noqa: E402

MAZE = [  # wall segments (x0, y0, x1, y1), cm
    (-3.5, -2, -3.5, 29), (-3.5, 29, 18, 29), (18, 29, 18, -6), (18, -6, 3.5, -6),
    (3.5, -6, 3.5, 24), (3.5, 24, 11, 24), (11, 24, 11, -1), (-3.5, -2, 3.5, -2),
]
# Same maze, but corridor A's end is the entrance: open to the room (no walls beyond it).
MAZE_OPEN = [s for s in MAZE if s != (-3.5, -2, 3.5, -2)] + [(-3.5, -2, -12, -2), (3.5, -6, 3.5, -2)]
FOV, RAYS, MAX_HIT, MIN_VISIBLE = 27.0, 100, 40.0, 7.85


def cast(pose, segs=MAZE, max_hit=MAX_HIT, min_visible=MIN_VISIBLE):
    x, y, h = pose
    scan = []
    for i in range(RAYS):
        b = -FOV + 2 * FOV * (i + 0.5) / RAYS
        a = math.radians(h + b)
        dx, dy = math.sin(a), math.cos(a)
        best = None
        for x0, y0, x1, y1 in segs:
            ex, ey = x1 - x0, y1 - y0
            den = dx * ey - dy * ex
            if abs(den) < 1e-9:
                continue
            t = ((x0 - x) * ey - (y0 - y) * ex) / den
            u = ((x0 - x) * dy - (y0 - y) * dx) / den
            if t > 0 and 0 <= u <= 1 and (best is None or t < best):
                best = t
        if best is None or best > max_hit:
            scan.append((b, 60.0, False))
        elif best * math.cos(math.radians(b)) < min_visible:
            scan.append((b, 0.0, True))
        else:
            scan.append((b, best + random.gauss(0, 0.25), True))
    return scan


def route():
    """Scripted moves: ('f', cm) forward, ('t', deg) turn clockwise."""
    return [("f", 18), ("t", 90), ("f", 9.5), ("t", 90), ("f", 22), ("t", 90), ("f", 6),
            ("t", 180), ("f", 6), ("t", -90), ("f", 22), ("t", -90), ("f", 9.5), ("t", -90), ("f", 14)]


def run(match, seed=1, manhattan=True):
    random.seed(seed)
    m = Mapper(match=match, manhattan=manhattan, out_dir=os.path.join(os.path.dirname(os.path.abspath(__file__)), "out",
                                                  "sim_match" if match else "sim_nomatch"))
    true = (0.0, 0.0, 0.0)
    for kind, amount in route():
        steps = max(1, int(abs(amount) / (0.5 if kind == "f" else 3.0)))
        for _ in range(steps):
            if kind == "f":
                d = amount / steps
                truth_motion = (0.0, d, 0.0)
                meas = (random.gauss(0, 0.03), d * 0.97 + random.gauss(0, 0.03), 0.05 + random.gauss(0, 0.1))
            else:
                a = amount / steps
                truth_motion = (0.0, 0.0, a)
                meas = (random.gauss(0, 0.02), random.gauss(0, 0.02), a * 1.05 + 0.05 + random.gauss(0, 0.2))
            true = compose(true, *truth_motion)
            m.process_scan(cast(true), meas)
    err_xy = math.hypot(m.pose[0] - true[0], m.pose[1] - true[1])
    err_h = abs((m.pose[2] - true[2] + 180) % 360 - 180)
    # map quality: share of wall cells within 1 cm of a true wall
    occ = np.argwhere(m.grid.occupied_mask())
    good = 0
    for r, c in occ:
        wx, wy = m.grid.world(c, r)
        dmin = min(_seg_dist(wx, wy, s) for s in MAZE)
        good += dmin <= 1.0
    precision = good / max(1, len(occ))
    out = m.save()
    return err_xy, err_h, precision, m.corrections, out


class SimRobot:
    """Simulated tank with the same interface as drive.Driver: .mapper, .pose, .turn, .straight.

    It moves in small steps, stops at walls (the tank's half-width is 2.2 cm), feeds the mapper
    noisy odometry and ideal-plus-noise scans, and 'sees' a target within 25 cm in its field of
    view with a clear line of sight. A simulated clock counts driving time.
    """

    def __init__(self, mapper, start=(0.0, 0.0, 0.0), target=None, maze=MAZE, seed=1, speed_cm_s=4.0, turn_deg_s=90.0, max_hit=MAX_HIT, footprint=True,
                 min_visible=MIN_VISIBLE, live_like=True):
        random.seed(seed)
        self.mapper, self.true, self.maze, self.target = mapper, start, maze, target
        self.speed, self.turn_rate = speed_cm_s, turn_deg_s
        self.max_hit = max_hit                  # how far the camera finds a wall's foot, cm
        self.min_visible = min_visible          # closest floor the camera sees (geometry.near_limit_cm(tilt))
        # behave like the recorded live tank (21 Dec): scan-based wall-ahead stops, false close-wall
        # readings (per 0.5 cm step), and blind, noisy odometry when facing a wall up close
        self.live_like = live_like
        self.false_wall_p = 0.0           # (false close-wall readings come from false_near_p now)
        self.false_near_p = 0.15         # share of frames whose scan falsely reads a wall right ahead
        self.climb_p = 0.5               # chance a turn with a wall within ~1 cm of its swing climbs it
        self.footprint = footprint              # collide with the real 5.5 x 3.4 cm footprint (else a 1.8 cm dot)
        self.blocked_turns = 0
        if footprint and self._collides(self.true):
            # placed overlapping a wall (start poses were chosen for a point-sized tank): put it at
            # the nearest spot where the whole tank fits, as a person placing it would
            x, y, h = self.true
            free = [(math.hypot(dx, dy), (x + dx, y + dy, h)) for dx in np.arange(-4, 4.1, 0.5)
                    for dy in np.arange(-4, 4.1, 0.5) if not self._collides((x + dx, y + dy, h))
                    and not any(_segments_cross((x, y), (x + dx, y + dy), s[:2], s[2:]) for s in self.maze)]
            if free:
                self.true = min(free)[1]
                self.start_shift = min(free)[0]
        self.sim_time = 0.0
        self.detection = None
        self.mapper.process_scan(cast(self.true, self.maze, self.max_hit, self.min_visible), None)

    @property
    def pose(self):
        return self.mapper.pose

    def _frame(self, truth_motion, meas):
        self.true = compose(self.true, *truth_motion)
        scan = cast(self.true, self.maze, self.max_hit, self.min_visible)
        if self.live_like and random.random() < self.false_near_p:
            # the live floor model often misread the floor just ahead (shadows, colour drift): the
            # middle of the view reads 'wall closer than the camera sees' (live: 82% of frames had a
            # wall under 2 cm ahead vs 30% simulated before this)
            scan = [(b, 0.0, True) if abs(b) <= 10 else (b, r, hit) for b, r, hit in scan]
        self.mapper.process_scan(scan, meas)
        self._look_for_target()

    def _look_for_target(self):
        if self.target is None or self.detection:
            return
        x, y, h = self.true
        tx, ty = self.target
        d = math.hypot(tx - x, ty - y)
        bearing = (math.degrees(math.atan2(tx - x, ty - y)) - h + 180) % 360 - 180
        if d < 25 and abs(bearing) < FOV and not self._blocked((x, y), (tx, ty)):
            self.detection = {"bearing_deg": round(bearing, 1), "dist_cm": round(d, 1)}
            self.mapper.add_detection("target", 0.9, bearing_deg=bearing, dist_cm=d)

    def _blocked(self, a, b):
        for x0, y0, x1, y1 in self.maze:
            if _segments_cross(a, b, (x0, y0), (x1, y1)):
                return True
        return False

    def _collides(self, pose):
        """Does the tank's real footprint (tank_shape, from the 3D model) touch a wall?"""
        px, py = tank_shape.pivot(pose)
        # light contact is allowed: tracks slide along a wall they brush (tank_shape.SIDE/END_SLACK)
        return any(_seg_dist(px, py, s) < tank_shape.SWING_R + 0.3 and
                   tank_shape.hits_segment(pose, s, -tank_shape.END_SLACK, -tank_shape.SIDE_SLACK)
                   for s in self.maze)

    def _wall_side(self, pose, near=0.4):
        """+1 if a wall touches the tank's right side (within near cm), -1 if the left, else 0."""
        px, py = tank_shape.pivot(pose)
        a = math.radians(pose[2])
        rx, ry = math.cos(a), -math.sin(a)
        for side in (1, -1):
            for f in (-tank_shape.HALF_L * 0.8, 0.0, tank_shape.HALF_L * 0.8):
                sx = px + rx * side * (tank_shape.HALF_W + near) + math.sin(a) * f
                sy = py + ry * side * (tank_shape.HALF_W + near) + math.cos(a) * f
                if min(_seg_dist(sx, sy, s) for s in self.maze) < near:
                    return side
        return 0

    def _clearance(self, x, y):
        return min(_seg_dist(x, y, s) for s in self.maze)

    def turn(self, angle_deg, **_):
        # Measured live 21 Dec (measure_run.py): 45 deg turns ended ~5 deg past the target (coasting),
        # range -0.5..+7; the turn sensor follows the real turn (scale noise ~3%).
        overshoot = math.copysign(random.uniform(1.0, 10.0), angle_deg) if abs(angle_deg) >= 20 else 0.0   # live median +5.5
        steps = max(1, int(abs(angle_deg + overshoot) / 3.0))
        a = (angle_deg + overshoot) / steps
        scale = random.uniform(0.97, 1.03)
        done = 0.0
        measured = 0.0
        self.mapper.spinning = True                  # as the live driver does: the mapper swings the camera round the pivot
        try:
            for _ in range(steps):
                x, y, h = self.true
                nxt = tank_shape.spin_motion(a)
                r = math.radians(h)
                cand = (x + nxt[0] * math.cos(r) + nxt[1] * math.sin(r), y - nxt[0] * math.sin(r) + nxt[1] * math.cos(r), h + a)
                if self.live_like and done == 0.0 and abs(angle_deg) >= 20 and random.random() < self.climb_p:
                    px_, py_ = tank_shape.pivot(self.true)
                    if min(_seg_dist(px_, py_, s) for s in self.maze) < tank_shape.SWING_R + 1.0:
                        self.blocked_turns += 1
                        for _ in range(5):
                            self._frame((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
                        return done, "climbing"        # live: the tilt check stops a turn whose nose rides up
                if self.footprint and self._collides(cand):
                    self.blocked_turns += 1               # a corner of the tank hits a wall: live it climbs
                    for _ in range(10):                   # the camera keeps streaming while it pushes (~0.3 s)
                        self._frame((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
                    self.sim_time += 0.3
                    return done, "blocked"
                done += a
                m = a * scale + random.gauss(0, 0.3)
                measured += m
                self._frame(nxt, (random.gauss(0, 0.02), random.gauss(0, 0.02), m))
                self.sim_time += abs(a) / self.turn_rate
        finally:
            self.mapper.spinning = False
        return measured, "angle reached"      # like the live driver: what the turn sensor measured


    def wait(self, seconds=1.0):
        """Stand still and keep looking (the live camera keeps streaming): still frames."""
        for _ in range(max(1, int(seconds * 10))):
            self._frame((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        self.sim_time += seconds

    def straight(self, dist_cm, min_gap=4.0, trust_map=False, **_):
        steps = max(1, int(abs(dist_cm) / 0.5))
        d = dist_cm / steps
        driven = 0.0
        out_frames = 0
        for _ in range(steps):
            if d > 0:                                   # same guard as the live driver
                from drive import looking_out
                out_frames = out_frames + 1 if looking_out(self.mapper.last_scan, self.mapper.maze_size_cm) else 0
                if out_frames >= 2:
                    return driven, "maze edge"
            x, y, h = self.true
            nx, ny = x + d * math.sin(math.radians(h)), y + d * math.cos(math.radians(h))
            if (self._collides((nx, ny, h)) if self.footprint else self._clearance(nx, ny) < 1.8):
                return driven, "wall ahead"
            front = 99.0
            if d > 0 and self.live_like:
                # like the live driver: stop when the floor scan shows a wall closer than min_gap ahead.
                # A range of 0 (wall closer than the camera sees) counts; so do false close-wall
                # readings (shadows, floor-colour drift), which ended live drives early (21 Dec replay).
                from drive import Driver
                front = Driver.front_range(self.mapper.last_scan or [], ignore_blind=trust_map)
                if front < min_gap or random.random() < self.false_wall_p:
                    return driven, "wall ahead"
            yaw = 0.05 + random.gauss(0, 0.1)
            meas_d, meas_yaw = d * 0.97 + random.gauss(0, 0.03), yaw + random.gauss(0, 0.3)
            if self.live_like and front < 10.0:
                # facing a wall up close the camera sees little floor and the pose comes from the
                # motor model (live: ~1/3 of frames): distance and heading far less certain
                meas_d = d * random.uniform(0.7, 1.3)
                meas_yaw = yaw + random.gauss(0, 1.0)
            self._frame((0.0, d, yaw), (random.gauss(0, 0.03), meas_d, meas_yaw))
            self.sim_time += abs(d) / self.speed
            driven += abs(d)
            if self.detection:
                return driven, "target seen"
        return driven, "distance reached"


def make_maze(cols=6, rows=5, cell=8.0, seed=0, loops=0.12):
    """A random block maze: cols x rows corridor cells, each `cell` cm wide (the Mega Bloks maze
    is ~7-8 cm). A depth-first 'perfect' maze, plus a share of extra openings (loops) so there is
    more than one way round. The tank starts in the bottom-left cell facing +y; Luigi stands in
    the cell farthest from it by path length, against that cell's back wall.

    Returns (segments, start pose, target, box) with box = (x0, y0, x1, y1) of the outer wall."""
    rnd = random.Random(seed)
    x0, y0 = -cell / 2, -cell / 2                       # start cell centre at (0, 0)
    # walls between cells: h[r][c] = wall on the top of cell (c, r); v[r][c] = wall right of it
    h = [[True] * cols for _ in range(rows)]
    v = [[True] * cols for _ in range(rows)]
    seen = {(0, 0)}
    stack = [(0, 0)]
    while stack:
        c, r = stack[-1]
        nb = [(c + dc, r + dr) for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1))
              if 0 <= c + dc < cols and 0 <= r + dr < rows and (c + dc, r + dr) not in seen]
        if not nb:
            stack.pop()
            continue
        nc, nr = rnd.choice(nb)
        if nr == r:
            v[r][min(c, nc)] = False
        else:
            h[min(r, nr)][c] = False
        seen.add((nc, nr))
        stack.append((nc, nr))
    inner = [("h", r, c) for r in range(rows - 1) for c in range(cols) if h[r][c]] + \
            [("v", r, c) for r in range(rows) for c in range(cols - 1) if v[r][c]]
    for kind, r, c in rnd.sample(inner, int(loops * len(inner))):
        (h if kind == "h" else v)[r][c] = False

    def open_to(c, r):
        out = []
        if c + 1 < cols and not v[r][c]: out.append((c + 1, r))
        if c > 0 and not v[r][c - 1]: out.append((c - 1, r))
        if r + 1 < rows and not h[r][c]: out.append((c, r + 1))
        if r > 0 and not h[r - 1][c]: out.append((c, r - 1))
        return out
    dist, queue = {(0, 0): 0}, [(0, 0)]
    for cur in queue:
        for n in open_to(*cur):
            if n not in dist:
                dist[n] = dist[cur] + 1
                queue.append(n)
    far = max(dist, key=dist.get)

    segs = []
    for r in range(rows):                                # horizontal walls, merged along each row line
        for line_r, wall in ((r, [h[r][c] if r < rows - 1 else True for c in range(cols)]),):
            pass
    def runs(flags):
        out, start = [], None
        for i, f in enumerate(flags + [False]):
            if f and start is None:
                start = i
            if not f and start is not None:
                out.append((start, i))
                start = None
        return out
    for r in range(-1, rows):                            # line above row r (r = -1: bottom edge)
        flags = [True] * cols if r in (-1, rows - 1) else [h[r][c] for c in range(cols)]
        y = y0 + (r + 1) * cell
        segs += [(x0 + a * cell, y, x0 + b * cell, y) for a, b in runs(flags)]
    for c in range(-1, cols):                            # line right of column c (c = -1: left edge)
        flags = [True] * rows if c in (-1, cols - 1) else [v[r][c] for r in range(rows)]
        x = x0 + (c + 1) * cell
        segs += [(x, y0 + a * cell, x, y0 + b * cell) for a, b in runs(flags)]

    fc, fr = far
    cx, cy = x0 + (fc + 0.5) * cell, y0 + (fr + 0.5) * cell
    # put Luigi against a closed side of that cell (it is a dead end or a corner, usually)
    for dx, dy, closed in ((0, 1, fr == rows - 1 or h[fr][fc]), (1, 0, fc == cols - 1 or v[fr][fc]),
                           (0, -1, fr == 0 or h[fr - 1][fc]), (-1, 0, fc == 0 or v[fr][fc - 1])):
        if closed:
            target = (cx + dx * cell * 0.3, cy + dy * cell * 0.3)
            break
    else:
        target = (cx, cy)
    # start facing the start cell's open side, as a person placing the tank would (facing a wall in a
    # dead-end cell barely wider than the tank, it can't turn round)
    start_h = 0.0 if not h[0][0] else (90.0 if not v[0][0] else 0.0)
    return segs, (0.0, 0.0, start_h), target, (x0, y0, x0 + cols * cell, y0 + rows * cell)


def _segments_cross(p1, p2, q1, q2):
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2 = orient(q1, q2, p1), orient(q1, q2, p2)
    d3, d4 = orient(p1, p2, q1), orient(p1, p2, q2)
    return (d1 * d2 < 0) and (d3 * d4 < 0)


def _seg_dist(px, py, s):
    x0, y0, x1, y1 = s
    ex, ey = x1 - x0, y1 - y0
    t = max(0.0, min(1.0, ((px - x0) * ex + (py - y0) * ey) / (ex * ex + ey * ey)))
    return math.hypot(px - (x0 + t * ex), py - (y0 + t * ey))


if __name__ == "__main__":
    for match in (False, True):
        e, eh, prec, n, out = run(match)
        print(f"scan matching {'ON ' if match else 'OFF'}: final position error {e:5.1f} cm, heading error {eh:5.1f} deg, "
              f"walls within 1 cm of truth {prec * 100:4.0f}%, corrections {n}  -> {out}")
