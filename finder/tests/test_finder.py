"""Checks the finder on the NanoTank maze photos: Luigi photos must be found, maze photos without
him must not. Run from the finder folder:

  .venv/Scripts/python tests/test_finder.py [--backends yolo,reference] [--verify]
"""
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from finder.core import Finder  # noqa: E402
from finder import sources  # noqa: E402

PHOTOS = os.path.join(os.path.dirname(os.path.dirname(HERE)), "maze-map", "photos")
SAMPLES = os.path.join(HERE, "samples")
POSITIVE = [os.path.join(SAMPLES, f) for f in ("luigi_far.jpg", "luigi_near.jpg")] + [os.path.join(PHOTOS, "Luigi_run2.jpg")]
NEGATIVE = [os.path.join(PHOTOS, f) for f in ("A_start.jpg", "A_far_left_corner.jpg", "T1_side_view.jpg",
                                              "F_end_lime.jpg", "G_pocket.jpg", "P_window_pocket.jpg", "C_channel.jpg")]
REFERENCE = os.path.join(SAMPLES, "luigi_reference.jpg")


def main(args):
    backends = next((a.split("=", 1)[1].split(",") for a in args if a.startswith("--backends=")), None)
    verify = "--verify" in args
    finder = Finder(backends)
    refs = [sources.load(REFERENCE)] if os.path.exists(REFERENCE) else []
    ok = 0
    total = 0
    for path, expect in [(p, True) for p in POSITIVE if os.path.exists(p)] + [(p, False) for p in NEGATIVE]:
        t0 = time.time()
        res = finder.find(path, "Luigi figurine", refs, ["green", "blue"], verify)
        good = res.found == expect
        ok += good
        total += 1
        best = f"{res.best.source} {res.best.confidence:.2f} {res.best.box}" if res.best else "-"
        print(f"{'PASS' if good else 'FAIL'}  {os.path.basename(path):24s} expect {'found' if expect else 'absent':6s} "
              f"got {'found' if res.found else 'absent':6s} best {best}  {time.time() - t0:.1f}s"
              + (f"  errors: {res.errors}" if res.errors else ""))
    print(f"{ok}/{total} correct")
    return 0 if ok == total else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
