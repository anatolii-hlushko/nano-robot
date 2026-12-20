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
