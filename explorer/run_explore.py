"""Run a full search mission on the tank from the command line.

  ..\\finder\\.venv\\Scripts\\python run_explore.py "Luigi figurine" [--ref PHOTO ...] [--colors green,blue]
                                                    [--budget 780] [--verify] [--min 0.35]
  ..\\finder\\.venv\\Scripts\\python run_explore.py --map-only [--budget 300]     explore without a target

Uses the finder's Python (it needs PyTorch). The map, route, sightings and final photo are saved
under maze-map/passes/<time>/.
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mission import Mission  # noqa: E402


def main():
    p = argparse.ArgumentParser()
    p.add_argument("target", nargs="?")
    p.add_argument("--ref", action="append", default=[])
    p.add_argument("--colors", default="")
    p.add_argument("--budget", type=float, default=780.0, help="seconds of battery to use (default 13 min)")
    p.add_argument("--min", type=float, default=0.35)
    p.add_argument("--verify", action="store_true", help="confirm the final photo with the vision LLM")
    p.add_argument("--map-only", action="store_true")
    p.add_argument("--fence-behind", type=float, default=None,
                   help="never go more than this many cm behind the start line (keeps the tank inside the maze)")
    p.add_argument("--max-dist", type=float, default=60.0, help="ignore sightings farther than this, cm (default 60)")
    p.add_argument("--max-height", type=float, default=15.0, help="ignore sightings taller than this, cm (default 15, toy-sized)")
    p.add_argument("--maze-size", type=float, default=60.0,
                   help="maze size, cm: walls farther than this count as the room outside (default 60, the wide maze)")
    p.add_argument("--record-every", type=int, default=2,
                   help="save every Nth camera frame with the tank's state for replay.py (0 = off; default 2)")
    p.add_argument("--turn-scale", type=float, default=None,
                   help="known turn-sensor correction (e.g. 0.64 measured 21 Dec); skips the calibration spin")
    a = p.parse_args()
    if not a.target and not a.map_only:
        p.error("give a target, or --map-only")
    m = Mission(None if a.map_only else a.target, a.ref, [c for c in a.colors.split(",") if c] or None,
                a.budget, a.min, a.verify, log=print, y_min=None if a.fence_behind is None else -a.fence_behind,
                max_dist_cm=a.max_dist, max_height_cm=a.max_height, maze_size_cm=a.maze_size, turn_scale=a.turn_scale,
                record_every=a.record_every).start()
    try:
        while m.state in ("idle", "running", "approaching target"):
            time.sleep(1)
    except KeyboardInterrupt:
        m.stop()
        m.wait(10)
    print(json.dumps(m.status().get("result", {}), indent=1, default=str))


if __name__ == "__main__":
    main()
