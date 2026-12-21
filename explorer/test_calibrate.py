"""Offline test of Driver.calibrate_turn: a fake tank spins inside a 360-degree panorama made of
real maze photos; its turn sensor over-reads by a chosen factor. The calibration must recover it.

  python test_calibrate.py
"""
import glob
import math
import os
import random
import sys
import types

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from drive import Driver  # noqa: E402
from geometry import CameraModel  # noqa: E402

PHOTOS = sorted(glob.glob(os.path.join(os.path.dirname(__file__), "..", "maze-map", "photos", "*.jpg")))


def panorama(cam, seed):
    rnd = random.Random(seed)
    full = int(round(2 * math.pi * cam.f))                     # pixels for 360 deg
    tiles = [cv2.resize(cv2.imread(p), (800, 600)) for p in rnd.sample(PHOTOS, len(PHOTOS))]
    pano = np.hstack(tiles * 2)[:, :full]
    return np.hstack([pano, pano[:, :800]])                    # wrap-around


class FakeTank:
    def __init__(self, over_read, seed):
        self.cam = CameraModel()
        self.pano = panorama(self.cam, seed)
        self.full = int(round(2 * math.pi * self.cam.f))
        self.true_h = 0.0
        self.over = over_read
        self.mapper = types.SimpleNamespace(cam=self.cam, rot=types.SimpleNamespace(scale=1.0), reset=None)
        self.mapper.reset_map = lambda pose=None: setattr(self.mapper, "reset", pose)
        self.pose = (0.0, 0.0, 0.0)
        self.abort = False
        self.log = lambda s: None

    def step(self):
        x = int(round(self.true_h % 360 / 360 * self.full))
        return self.pano[:, x:x + 800].copy(), [], None

    def turn(self, deg):
        true = deg / self.over * random.uniform(0.9, 1.1)      # the sensor stops it when IT reads deg
        self.true_h += true
        sensed = true * self.over * self.mapper.rot.scale
        self.pose = (0.0, 0.0, (self.pose[2] + sensed) % 360)
        return sensed, "angle reached"


def main():
    worst = 0.0
    for over in (0.75, 1.0, 1.35, 1.5):
        for seed in range(4):
            random.seed(seed)
            t = FakeTank(over, seed)
            scale = Driver.calibrate_turn(t)
            want = 1.0 / over
            err = abs(scale - want) / want if scale else 1.0
            worst = max(worst, err)
            h_err = abs((t.mapper.reset[2] - t.true_h + 180) % 360 - 180) if t.mapper.reset else 999
            print(f"sensor over-reads x{over:.2f}, seed {seed}: scale {scale if scale is None else round(scale, 3)} "
                  f"(want {want:.3f}), heading after {h_err:.1f} deg off")
    print(f"worst scale error {100 * worst:.1f}%")


if __name__ == "__main__":
    main()
