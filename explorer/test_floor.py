"""Offline test: floor mask + range scan on saved photos. Writes overlays to explorer/out/.

  python explorer/test_floor.py PHOTO [PHOTO ...]
"""
import os
import sys

import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from floor import FloorModel, draw_scan, range_scan  # noqa: E402
from geometry import CameraModel  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")


def main(paths):
    os.makedirs(OUT, exist_ok=True)
    cam = CameraModel()
    model = None
    for p in paths:
        img = cv2.imread(p)
        if img is None:
            print("unreadable", p)
            continue
        if model is None or "--refit" in sys.argv:   # fit on the first photo, or on each one
            model = FloorModel().fit(img)
        m = model.mask(img, cam.horizon)
        scan = range_scan(m, cam)
        hits = [(b, r) for b, r, h in scan if h]
        near = min((r for _, r in hits), default=None)
        free = sum(1 for _, _, h in scan if not h)
        name = os.path.splitext(os.path.basename(p))[0]
        cv2.imwrite(os.path.join(OUT, name + "_scan.jpg"), draw_scan(img, m, scan, cam))
        print(f"{name}: floor {m[int(cam.horizon):].mean() * 100:4.0f}%  nearest wall "
              f"{'-' if near is None else f'{near:4.1f} cm'}  free columns {free}/{len(scan)}")


if __name__ == "__main__":
    main([a for a in sys.argv[1:] if not a.startswith("--")])
