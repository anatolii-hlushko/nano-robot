"""End-to-end exploration in the simulated maze.

  python test_explore.py           target hidden at the end of channel C, then a run without one

Reports whether the target was found, how much of the maze's floor ended up mapped, the
simulated driving time, and saves the map of each run under explorer/out/.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from explore import Explorer  # noqa: E402
from mapper import Mapper  # noqa: E402
from sim import MAZE, MAZE_OPEN, SimRobot, _seg_dist, make_maze  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")


def true_free_area(res=0.5):
    """Floor area inside the maze (cells at least 0.5 cm from any wall), cm^2."""
    xs = np.arange(-3.5, 18, res)
    ys = np.arange(-6, 29, res)
    n = 0
    for x in xs:
        for y in ys:
            inside = -3.5 < x < 3.5 and -2 < y < 29 or 3.5 < x < 18 and 24 < y < 29 or \
                11 < x < 18 and -6 < y < 29 or 3.5 < x < 18 and -6 < y < -1
            if inside and min(_seg_dist(x, y, s) for s in MAZE) > 0.5:
                n += 1
    return n * res * res


BLOCKED = []      # turns stopped by a wall, per run (live this is when the tank climbs)


def run(target, name, seed=1, maze=None, start=(0.0, 0.0, 0.0), maze_size=35.0, max_hit=40.0):
    mapper = Mapper(out_dir=os.path.join(OUT, name), maze_size_cm=maze_size)
    robot = SimRobot(mapper, start=start, target=target, seed=seed, maze=maze or MAZE, max_hit=max_hit)
    ex = Explorer(robot, time_budget_s=600, log=lambda s: None, clock=lambda: robot.sim_time)
    out = [False]
    orig = robot._frame
    def tracked(*a):                                   # did the tank enter the room (outside the maze)?
        orig(*a)
        x, y, _ = robot.true
        if (y < -2.5 and x < 3.3) or x < -4.0:
            out[0] = True
    robot._frame = tracked
    status = ex.run()
    robot.went_out = out[0]
    # revisits: share of DRIVEN distance (turns in place don't count) spent within 2.5 cm of track
    # driven more than 15 cm of driving earlier
    track, driven, back = [], 0.0, 0.0
    prev = None
    for x, y, _ in mapper.route:
        if prev is not None:
            step = math.hypot(x - prev[0], y - prev[1])
            if step > 0.3:
                old = [p for p, d in track if d < driven - 15.0]
                if any(math.hypot(x - a, y - b) < 2.5 for a, b in old):
                    back += step
                driven += step
                track.append(((x, y), driven))
        prev = (x, y)
    robot.revisit_share = back / max(1e-6, driven)
    mapper.save()
    free = mapper.grid.free_mask().sum() * mapper.grid.res ** 2
    err = math.hypot(mapper.pose[0] - robot.true[0], mapper.pose[1] - robot.true[1])
    BLOCKED.append(getattr(robot, "blocked_turns", 0))
    return status, robot.detection, free, robot.sim_time, ex.legs, err, robot.went_out, robot.revisit_share


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 20
    mazes = [("closed maze", MAZE, (0.0, 0.0, 0.0)), ("open entrance", MAZE_OPEN, (0.0, 2.0, 0.0)),
             ("open, deep start", MAZE_OPEN, None)]
    if "--open-only" in sys.argv:
        mazes = mazes[1:]
    if "--generated" in sys.argv:                      # random 6x5 mazes (sim.make_maze), a new one per run
        mazes = [("generated 6x5", "gen", (0.0, 0.0, 0.0))]
    deep_starts = [(14.5, 12.0, 180.0), (14.5, 26.0, 270.0), (0.0, 20.0, 90.0), (14.5, 0.0, 0.0)]  # B, top of B, A facing a wall, low B
    for label, maze, start0 in mazes:
        hits, times, left, rev = 0, [], 0, []
        BLOCKED.clear()
        for seed in range(1, n + 1):
            start = start0 or deep_starts[seed % len(deep_starts)]
            if maze == "gen":
                segs, start, target, box = make_maze(6, 5, seed=seed)
                size = math.hypot(box[2] - box[0], box[3] - box[1])      # tell the mapper how big the maze is
                status, det, free, t, legs, err, low, rv = run(target, f"explore_gen_{seed}", seed, segs, start,
                                                               maze_size=size, max_hit=size + 5)
            else:
                status, det, free, t, legs, err, low, rv = run((7.0, -3.5), f"explore_{label[:4]}_{seed}", seed, maze, start)
            rev.append(rv)
            hits += bool(det)
            left += bool(low)
            if det:
                times.append(t)
        print(f"{label:14s}: found Luigi in {hits}/{n} runs"
              + (f", mean driving time {sum(times) / len(times):.0f} s" if times else "")
              + (f"; drove out of the maze in {left}/{n}" if maze is MAZE_OPEN else "")
              + f"; revisits {100 * sum(rev) / len(rev):.0f}% of route"
              + f"; blocked turns {sum(BLOCKED) / max(1, len(BLOCKED)):.1f}/run")
