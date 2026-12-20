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
from sim import MAZE, SimRobot, _seg_dist  # noqa: E402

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


def run(target, name, seed=1):
    mapper = Mapper(out_dir=os.path.join(OUT, name))
    robot = SimRobot(mapper, target=target, seed=seed)
    ex = Explorer(robot, time_budget_s=600, log=lambda s: None, clock=lambda: robot.sim_time)
    status = ex.run()
    mapper.save()
    free = mapper.grid.free_mask().sum() * mapper.grid.res ** 2
    err = math.hypot(mapper.pose[0] - robot.true[0], mapper.pose[1] - robot.true[1])
    return status, robot.detection, free, robot.sim_time, ex.legs, err


if __name__ == "__main__":
    total = true_free_area()
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 20
    hits, times = 0, []
    for seed in range(1, n + 1):
        status, det, free, t, legs, err = run((7.0, -3.5), f"explore_target_{seed}", seed)
        hits += bool(det)
        if det:
            times.append(t)
    print(f"target hidden in channel C: found in {hits}/{n} runs"
          + (f", mean driving time {sum(times) / len(times):.0f} s" if times else ""))
    status, det, free, t, legs, err = run(None, "explore_empty", 1)
    print(f"no target: '{status}' after {t:.0f} s, {legs} legs, pose error {err:.1f} cm (maps in explorer/out/)")
