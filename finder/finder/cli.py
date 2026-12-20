"""Command line:

  python -m finder.cli IMAGE "TARGET" [--ref PHOTO ...] [--colors green,blue]
                       [--backends yolo,reference,llm] [--verify] [--out annotated.jpg] [--min 0.25]
  python -m finder.cli --status

IMAGE can be a file, an http(s) image URL, or mjpeg:http://192.168.4.1:81/raw for a live camera.
Prints the result as JSON.
"""
import argparse
import json
import sys
import time

import cv2

from . import sources
from .backends import status
from .core import Finder, annotate


def main(argv=None):
    p = argparse.ArgumentParser(prog="finder")
    p.add_argument("image", nargs="?")
    p.add_argument("target", nargs="?")
    p.add_argument("--ref", action="append", default=[], help="reference photo of the object (repeatable)")
    p.add_argument("--colors", default="", help="comma-separated colour hints, e.g. green,blue")
    p.add_argument("--backends", default="", help="comma-separated: yolo,reference,llm (default: auto)")
    p.add_argument("--verify", action="store_true", help="confirm the best candidate with the vision LLM")
    p.add_argument("--min", type=float, default=0.25, help="minimum confidence to report found")
    p.add_argument("--out", help="write an annotated image here")
    p.add_argument("--status", action="store_true", help="show which backends are available")
    a = p.parse_args(argv)
    if a.status:
        print(json.dumps(status(), indent=2))
        return 0
    if not a.image or not a.target:
        p.error("IMAGE and TARGET are required")
    img = sources.load(a.image)
    finder = Finder([b for b in a.backends.split(",") if b] or None, a.min)
    t0 = time.time()
    res = finder.find(img, a.target, [sources.load(r) for r in a.ref],
                      [c for c in a.colors.split(",") if c] or None, a.verify)
    out = res.to_dict()
    out["seconds"] = round(time.time() - t0, 2)
    if a.out:
        cv2.imwrite(a.out, annotate(img, res))
        out["annotated"] = a.out
    print(json.dumps(out, indent=2))
    return 0 if res.found else 1


if __name__ == "__main__":
    sys.exit(main())
