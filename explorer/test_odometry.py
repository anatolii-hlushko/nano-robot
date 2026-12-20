"""Offline check of floor odometry: warps a real photo as if the camera moved, then measures it.

The floor is a plane, so a camera motion maps floor pixels by an exact homography. Walls warp
wrongly, but the odometry only uses floor pixels.
"""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from floor import FloorModel  # noqa: E402
from geometry import CameraModel  # noqa: E402
from odometry import FloorOdometry  # noqa: E402


def moved_view(img, cam, dX, dZ, dh):
    """Image the camera would see after moving by (dX, dZ) cm and turning dh deg clockwise."""
    r = math.radians(dh)
    src, dst = [], []
    for u, v in [(100, 360), (700, 360), (700, 590), (100, 590)]:
        X, Z = cam.ground_from_pixel(u, v)
        # point in the new camera frame: translate, then rotate by -dh (camera turned clockwise)
        x, z = X - dX, Z - dZ
        xn = x * math.cos(r) - z * math.sin(r)
        zn = x * math.sin(r) + z * math.cos(r)
        src.append((u, v))
        dst.append(cam.pixel_from_ground(xn, zn))
    H = cv2.getPerspectiveTransform(np.float32(src), np.float32(dst))
    return cv2.warpPerspective(img, H, (img.shape[1], img.shape[0]))


def main(path):
    cam = CameraModel()
    img = cv2.imread(path)
    floor = FloorModel().fit(img)
    for true in [(0.0, 1.0, 0.0), (0.0, 0.5, 4.0), (0.3, 0.0, -6.0), (0.0, -0.8, 2.0)]:
        odo = FloorOdometry(cam)
        odo.update(img, floor.mask(img, cam.horizon))
        nxt = moved_view(img, cam, *true)
        est = odo.update(nxt, floor.mask(nxt, cam.horizon))
        est_s = "FAILED" if est is None else "dX %+.2f dZ %+.2f dh %+.2f" % est
        print(f"true dX {true[0]:+.2f} dZ {true[1]:+.2f} dh {true[2]:+.2f}  ->  {est_s}  (inliers {odo.quality})")


if __name__ == "__main__":
    main(sys.argv[1])
