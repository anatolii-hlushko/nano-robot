"""Tests for the heading-aware planner (lattice.py) on hand-drawn maps.

  python test_lattice.py
"""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tank_shape  # noqa: E402
from grid import OccupancyGrid  # noqa: E402
from lattice import LatticePlanner  # noqa: E402


def draw_map(walls, free_boxes):
    """walls: segments (x0, y0, x1, y1); free_boxes: (x0, y0, x1, y1) floor seen free. cm."""
    g = OccupancyGrid(150.0, 0.5)
    for x0, y0, x1, y1 in free_boxes:
        c0, r0 = g.cell(x0, y1)
        c1, r1 = g.cell(x1, y0)
        g.logodds[int(r0):int(r1) + 1, int(c0):int(c1) + 1] = -2.0
        g.seen_from[int(r0):int(r1) + 1, int(c0):int(c1) + 1] = 3
    for x0, y0, x1, y1 in walls:
        a, b = g.cell(x0, y0), g.cell(x1, y1)
        occ = np.zeros_like(g.logodds, np.uint8)
        cv2.line(occ, (int(round(a[0])), int(round(a[1]))), (int(round(b[0])), int(round(b[1]))), 1, 1)
        g.logodds[occ > 0] = 2.0
        g.seen_from[occ > 0] = 3
    return g


def simulate(pose, acts):
    """Apply actions to a camera pose, turning about the pivot as the real tank does."""
    x, y, h = pose
    for kind, v in acts:
        if kind == "turn":
            px, py = tank_shape.pivot((x, y, h))
            h = (h + v) % 360
            a = math.radians(h)
            x, y = px + tank_shape.PIVOT_BEHIND * math.sin(a), py + tank_shape.PIVOT_BEHIND * math.cos(a)
        else:
            a = math.radians(h)
            x, y = x + v * math.sin(a), y + v * math.cos(a)
    return x, y, h


def check(name, cond, info=""):
    print(f"{'PASS' if cond else 'FAIL'}  {name}  {info}")
    return cond


def main():
    ok = True
    # 1. straight 7 cm corridor along +y, goal ahead: only forward moves
    corridor = [(-3.5, -6, -3.5, 40), (3.5, -6, 3.5, 40)]
    g = draw_map(corridor, [(-3.4, -6, 3.4, 40)])
    lp = LatticePlanner(g)
    start = (0.0, 2.0, 0.0)
    acts = lp.plan(start, (0.0, 25.0))
    ok &= check("corridor, goal ahead: drives forward, no turns", acts is not None and all(k == "move" and v > 0 for k, v in acts), acts)
    ok &= check("corridor: a turn mid-corridor counts as tight", bool(lp.tight[lp.cell(*tank_shape.pivot((0.0, 15.0, 0.0)))]))

    # 2. goal behind in the same corridor: reverse over seen floor, never a U-turn
    acts = lp.plan((0.0, 25.0, 0.0), (0.0, 5.0))
    ok &= check("corridor, goal behind: reverses, no U-turn", acts is not None and all(k == "move" and v < 0 for k, v in acts), acts)

    # 3. L corner: up a corridor along +y, then right into a corridor along +x
    walls = [(-3.5, -6, -3.5, 31.5), (-3.5, 31.5, 40, 31.5), (3.5, -6, 3.5, 24.5), (3.5, 24.5, 40, 24.5)]
    g = draw_map(walls, [(-3.4, -6, 3.4, 31.4), (-3.4, 24.6, 40, 31.4)])
    lp = LatticePlanner(g)
    start = (0.0, 2.0, 0.0)
    acts = lp.plan(start, (25.0, 28.0))
    end = simulate(start, acts) if acts else None
    turns = [v for k, v in acts or [] if k == "turn"]
    ok &= check("L corner: plan found", acts is not None, acts)
    if acts:
        ok &= check("L corner: one right turn of 90 deg in total", abs(sum(turns) - 90) < 1e-6, turns)
        px, py = tank_shape.pivot(end)
        ok &= check("L corner: ends at the goal", math.hypot(px - 25.0, py - 28.0) <= 3.1, f"pivot ({px:.1f}, {py:.1f})")
        # replay the plan and check the footprint never touches a wall, turns included
        x, y, h = start
        touched = False
        for kind, v in acts:
            n = max(1, int(abs(v) / (3.0 if kind == "turn" else 0.25)))
            for _ in range(n):
                x, y, h = simulate((x, y, h), [(kind, v / n)])
                if any(tank_shape.hits_segment((x, y, h), s) for s in walls):
                    touched = True
        ok &= check("L corner: footprint never touches a wall", not touched)

    # 4. dead end with no room to turn: the only way back is reversing
    g = draw_map([(-3.5, -6, -3.5, 20), (3.5, -6, 3.5, 20), (-3.5, 20, 3.5, 20)], [(-3.4, -6, 3.4, 19.9)])
    lp = LatticePlanner(g)
    acts = lp.plan((0.0, 14.0, 0.0), (0.0, -2.0))
    ok &= check("dead end: backs out", acts is not None and all(k == "move" and v < 0 for k, v in acts), acts)
    # 5. reversing only back along its own forward track (21 Dec: a reverse onto never-seen floor
    #    behind the tank bumped a wall)
    g = draw_map([(-3.5, -6, -3.5, 20), (3.5, -6, 3.5, 20), (-3.5, 20, 3.5, 20)], [(-3.4, -6, 3.4, 19.9)])
    lp = LatticePlanner(g)
    acts = lp.plan((0.0, 14.0, 0.0), (0.0, -2.0), back_track=[])
    ok &= check("no forward track: never reverses", acts is None or all(not (k == "move" and v < 0) for k, v in acts), acts)
    track = [(0.0, y, 0.0) for y in [i * 0.5 for i in range(-8, 26)]]
    acts = lp.plan((0.0, 14.0, 0.0), (0.0, -2.0), back_track=track)
    ok &= check("with its forward track: backs out along it", acts is not None and all(k == "move" and v < 0 for k, v in acts), acts)
    print("ALL PASS" if ok else "SOME FAILED")


if __name__ == "__main__":
    main()
