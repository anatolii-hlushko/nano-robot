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

MAZE = [  # wall segments (x0, y0, x1, y1), cm
    (-3.5, -2, -3.5, 29), (-3.5, 29, 18, 29), (18, 29, 18, -6), (18, -6, 3.5, -6),
    (3.5, -6, 3.5, 24), (3.5, 24, 11, 24), (11, 24, 11, -1), (-3.5, -2, 3.5, -2),
]
FOV, RAYS, MAX_HIT, MIN_VISIBLE = 27.0, 100, 40.0, 7.85


def cast(pose, segs=MAZE):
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
        if best is None or best > MAX_HIT:
            scan.append((b, 60.0, False))
        elif best * math.cos(math.radians(b)) < MIN_VISIBLE:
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

    def __init__(self, mapper, start=(0.0, 0.0, 0.0), target=None, maze=MAZE, seed=1, speed_cm_s=4.0, turn_deg_s=90.0):
        random.seed(seed)
        self.mapper, self.true, self.maze, self.target = mapper, start, maze, target
        self.speed, self.turn_rate = speed_cm_s, turn_deg_s
        self.sim_time = 0.0
        self.detection = None
        self.mapper.process_scan(cast(self.true, self.maze), None)

    @property
    def pose(self):
        return self.mapper.pose

    def _frame(self, truth_motion, meas):
        self.true = compose(self.true, *truth_motion)
        self.mapper.process_scan(cast(self.true, self.maze), meas)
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

    def _clearance(self, x, y):
        return min(_seg_dist(x, y, s) for s in self.maze)

    def turn(self, angle_deg, **_):
        steps = max(1, int(abs(angle_deg) / 3.0))
        a = angle_deg / steps
        for _ in range(steps):
            self._frame((0.0, 0.0, a), (random.gauss(0, 0.02), random.gauss(0, 0.02), a * 1.05 + 0.05 + random.gauss(0, 0.2)))
            self.sim_time += abs(a) / self.turn_rate
        return angle_deg, "angle reached"

    def straight(self, dist_cm, min_gap=4.0, **_):
        steps = max(1, int(abs(dist_cm) / 0.5))
        d = dist_cm / steps
        driven = 0.0
        for _ in range(steps):
            x, y, h = self.true
            nx, ny = x + d * math.sin(math.radians(h)), y + d * math.cos(math.radians(h))
            if self._clearance(nx, ny) < 1.8:   # tank half-width (~3.6 cm wide; real width not measured)
                return driven, "wall ahead"
            self._frame((0.0, d, 0.0), (random.gauss(0, 0.03), d * 0.97 + random.gauss(0, 0.03), 0.05 + random.gauss(0, 0.1)))
            self.sim_time += abs(d) / self.speed
            driven += abs(d)
            if self.detection:
                return driven, "target seen"
        return driven, "distance reached"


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
