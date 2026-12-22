"""Search test in the hardest simulated mazes: big, no loops (every dead end is real), Luigi in the
cell farthest from the start, and the tank behaving like the recorded live one (sim.SimRobot
live_like: wall-ahead stops, false close-wall readings, blind odometry near walls, climbs, turn
overshoot).

  python sim_hard.py                          10x8 cells, 15 cm corridors, 8 runs
  python sim_hard.py --cols 12 --rows 10 --cell 12 --runs 12 --budget 720
  python sim_hard.py --loops 0.1              add a few loops (easier: more than one way round)
  python sim_hard.py --viz 3                  3D replay of run 3 (default: of the first run) -> out/sim_hard_<seed>.html
  python sim_hard.py --no-viz                 no 3D replay (faster)
  python sim_hard.py --ideal                  the old, kind simulator (for comparison)

Prints one line per run (found or why it stopped, time, share of the maze visited, closest it got
to Luigi) and a summary. Runs go in parallel (--workers, default: CPU count - 1).
"""
import argparse
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def one_run(args):
    seed, cols, rows, cell, loops, budget, ideal, strategy = args
    import sim
    from explore import Explorer
    from mapper import Mapper
    segs, start, target, box = sim.make_maze(cols, rows, cell=cell, seed=seed, loops=loops)
    size = math.hypot(box[2] - box[0], box[3] - box[1])
    mapper = Mapper(out_dir=os.path.join(HERE, "out", "sim_hard", f"run_{seed}"), maze_size_cm=size)
    robot = sim.SimRobot(mapper, start=start, target=target, seed=seed, maze=segs, max_hit=size + 5,
                         live_like=not ideal)
    track = []
    orig = robot._frame

    def tracked(*a):
        orig(*a)
        track.append(robot.true)

    robot._frame = tracked
    if strategy == "wall":
        from wallfollow import WallFollower
        ex = WallFollower(robot, time_budget_s=budget, log=lambda s: None, clock=lambda: robot.sim_time)
    else:
        ex = Explorer(robot, time_budget_s=budget, log=lambda s: None, clock=lambda: robot.sim_time)
    status = ex.run()
    visited = {(int((x - box[0]) // cell), int((y - box[1]) // cell)) for x, y, _ in track[::5]}
    closest = min((math.hypot(x - target[0], y - target[1]) for x, y, _ in track), default=float("nan"))
    return {"seed": seed, "found": bool(ex.found), "status": status, "t": robot.sim_time,
            "cells": len(visited), "total": cols * rows, "closest": closest,
            "blocked": getattr(robot, "blocked_turns", 0), "legs": ex.legs}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--cols", type=int, default=10)
    p.add_argument("--rows", type=int, default=8)
    p.add_argument("--cell", type=float, default=15.0, help="corridor width, cm (default 15, the wide maze)")
    p.add_argument("--loops", type=float, default=0.0, help="share of extra openings (0 = a perfect maze, hardest)")
    p.add_argument("--runs", type=int, default=8)
    p.add_argument("--first-seed", type=int, default=1)
    p.add_argument("--budget", type=float, default=720.0, help="simulated seconds of battery (default 720 = 12 min)")
    p.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    p.add_argument("--ideal", action="store_true", help="the old, kind simulator instead of the live-like one")
    p.add_argument("--strategy", choices=("map", "wall"), default="map",
                   help="map = frontier explorer with the heading-aware planner; wall = right-hand wall following")
    p.add_argument("--viz", type=int, default=None,
                   help="seed to write a 3D replay of (default: the first run's seed; --no-viz to skip)")
    p.add_argument("--no-viz", action="store_true")
    a = p.parse_args()

    jobs = [(s, a.cols, a.rows, a.cell, a.loops, a.budget, a.ideal, a.strategy)
            for s in range(a.first_seed, a.first_seed + a.runs)]
    print(f"{a.runs} runs: {a.cols}x{a.rows} cells, {a.cell:g} cm corridors, loops {a.loops:g}, "
          f"{a.budget:.0f} s budget, {'ideal' if a.ideal else 'live-like'} tank, {a.strategy} strategy", flush=True)
    results = []
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        for r in pool.map(one_run, jobs):
            results.append(r)
            print(f"  seed {r['seed']:3d}: {'FOUND' if r['found'] else 'miss '}  {r['status'][:36]:36s} "
                  f"t {r['t']:5.0f} s  visited {r['cells']:3d}/{r['total']} cells  closest {r['closest']:5.1f} cm  "
                  f"blocked turns {r['blocked']}", flush=True)
    found = [r for r in results if r["found"]]
    if results:
        print(f"found Luigi in {len(found)}/{len(results)} runs"
          + (f", mean {sum(r['t'] for r in found) / len(found):.0f} s" if found else "")
              + f"; mean maze visited {100 * sum(r['cells'] / r['total'] for r in results) / len(results):.0f}%")
    gave_up = [r for r in results if not r["found"] and r["t"] < 0.9 * a.budget]
    if gave_up:
        print(f"{len(gave_up)} miss(es) stopped with battery left: "
              + ", ".join(f"seed {r['seed']} ({r['status'][:28]}, {r['t']:.0f} s)" for r in gave_up))

    if a.viz is None and not a.no_viz:
        a.viz = a.first_seed
    if a.viz is not None and not a.no_viz:
        print(f"recording the 3D replay of seed {a.viz} ...", flush=True)
        import sim
        import sim_viz
        segs, start, target, box = sim.make_maze(a.cols, a.rows, cell=a.cell, seed=a.viz, loops=a.loops)
        data = sim_viz.record(a.viz, False, start, maze=segs, target=target, box=box, strategy=a.strategy,
                              label=f"hard {a.cols}x{a.rows} maze #{a.viz}, {a.cell:g} cm")
        out = os.path.join(HERE, "out", f"sim_hard_{a.viz}.html")
        os.makedirs(os.path.dirname(out), exist_ok=True)
        with open(out, "w", encoding="utf-8") as f:
            f.write(sim_viz.PAGE.replace("__DATA__", sim_viz.json.dumps(data, separators=(",", ":"))))
        print(f"3D replay: {out}")


if __name__ == "__main__":
    main()
