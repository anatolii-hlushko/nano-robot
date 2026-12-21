"""Background target watcher: runs the finder (../finder) on the newest camera frame a few times a
second, so the target is caught even in passing, not just in deliberate photos.

The finder needs PyTorch, which lives in finder/.venv, so run the explorer with that Python:
  ..\\finder\\.venv\\Scripts\\python run_explore.py ...
"""
import math
import os
import sys
import threading
import time

import cv2

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "finder"))


def plausible(box, cam, max_dist_cm=60.0, max_height_cm=15.0):
    """A toy on the maze floor: near (inside the maze) and small. Rejects people, furniture and
    toys out in the room, which the open-vocabulary detector also calls 'person'. On today's live
    frames the false sightings were 112-187 cm away and 25-35 cm tall; Luigi was 8-11 cm, 3-7 cm."""
    x0, y0, x1, y1 = box
    bearing, dist = box_to_relative(box, cam)
    height = (y1 - y0) / cam.f * dist
    return dist <= max_dist_cm and height <= max_height_cm, dist, height


def box_to_relative(box, cam):
    """Bearing (deg, clockwise) and floor distance (cm) of a detected object from its box bottom."""
    x0, y0, x1, y1 = box
    cx = (x0 + x1) / 2
    bearing = math.degrees(math.atan2(cx - cam.cx, cam.f))
    if y1 >= cam.height - 2:
        return bearing, 8.0                  # box touches the bottom edge: closer than ~8 cm
    g = cam.ground_from_pixel(cx, y1)
    # bottom at or above the horizon: it doesn't stand on our floor nearby (e.g. a toy on a shelf
    # across the room). This used to fall back to 8 cm, which passed the distance filter.
    dist = math.hypot(*g) if g else float("inf")
    return bearing, dist


class TargetWatcher:
    def __init__(self, camera, cam_model, target, references=(), colors=None, min_conf=0.35,
                 interval=0.3, save_dir=None, log=print, on_found=None, max_dist_cm=60.0, max_height_cm=15.0):
        self.max_dist_cm, self.max_height_cm = max_dist_cm, max_height_cm   # size/distance of a plausible target
        from finder.core import Finder           # imported here so the explorer runs without torch
        from finder import sources
        self.finder = Finder(min_confidence=min_conf)
        self.refs = [sources.load(r) for r in references]
        self.camera, self.cam, self.target, self.colors = camera, cam_model, target, colors
        self.interval, self.save_dir, self.log, self.on_found = interval, save_dir, log, on_found
        self.found = None
        self.checks = 0
        self.rejected = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()

    def check(self, frame, verify=False):
        res = self.finder.find(frame, self.target, self.refs, self.colors, verify=verify)
        self.checks += 1
        return res

    def _run(self):
        idx = 0
        while not self._stop.is_set() and self.found is None:
            try:
                idx, _, frame = self.camera.latest(idx, wait=2.0)
            except TimeoutError:
                continue
            try:
                res = self.check(frame)
            except Exception as e:                # keep watching even if one frame fails
                self.log(f"finder error: {e}")
                time.sleep(self.interval)
                continue
            if res.found:
                ok, d_est, h_est = plausible(res.best.box, self.cam, self.max_dist_cm, self.max_height_cm)
                if not ok:
                    self.rejected += 1
                    if self.rejected <= 5:
                        self.log(f"ignored a '{res.best.label}' {d_est:.0f} cm away, ~{h_est:.0f} cm tall: outside the size/distance limits")
                    time.sleep(self.interval)
                    continue
                bearing, dist = box_to_relative(res.best.box, self.cam)
                photo = ""
                if self.save_dir:
                    os.makedirs(self.save_dir, exist_ok=True)
                    from finder.core import annotate
                    photo = os.path.join(self.save_dir, f"sighting_{int(time.time())}.jpg")
                    cv2.imwrite(photo, annotate(frame, res))
                self.found = {"label": self.target, "confidence": round(res.best.confidence, 2),
                              "bearing_deg": round(bearing, 1), "dist_cm": round(dist, 1), "photo": photo}
                self.log(f"target sighted: {self.found}")
                if self.on_found:
                    self.on_found(self.found)
            time.sleep(self.interval)
