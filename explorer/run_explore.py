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
    a = p.parse_args()
    if not a.target and not a.map_only:
        p.error("give a target, or --map-only")
    m = Mission(None if a.map_only else a.target, a.ref, [c for c in a.colors.split(",") if c] or None,
                a.budget, a.min, a.verify, log=print).start()
    try:
        while m.state in ("idle", "running", "approaching target"):
            time.sleep(1)
    except KeyboardInterrupt:
        m.stop()
        m.wait(10)
    print(json.dumps(m.status().get("result", {}), indent=1, default=str))


if __name__ == "__main__":
    main()
