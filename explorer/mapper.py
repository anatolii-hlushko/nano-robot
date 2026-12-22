"""Mapper: turns camera frames into a map, starting fresh on every pass.

Per frame: floor mask -> range scan -> odometry step -> scan matching against the map so far ->
insert the scan at the corrected pose. Each pass writes to its own folder under
maze-map/passes/<timestamp>/: map.png, map.npz, route.csv, summary.json. Older passes are kept
only as hints; nothing from them is loaded into the new map.
"""
import json
import math
import os
import time

import cv2
import numpy as np

from floor import FloorModel, range_scan
from geometry import CameraModel, compose
from grid import OccupancyGrid
import tank_shape
from odometry import FloorOdometry, RotationEstimator

PASSES_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "maze-map", "passes")


class Mapper:
    def __init__(self, cam: CameraModel = None, size_cm=300.0, res_cm=0.5, match=False, out_dir=None, manhattan=True,
                 maze_size_cm=35.0, min_visible_cm=7.5, extent_outside=None):
        self.cam = cam or CameraModel()
        self.grid = OccupancyGrid(size_cm, res_cm)
        # walls farther than this are the room, not the maze (sets where 'outside' starts). The real
        # block maze is ~30 cm across; raise it for bigger mazes or a room.
        self.maze_size_cm = maze_size_cm
        self.min_visible_cm = min_visible_cm   # closest floor the camera sees: smaller with a down-tilted camera
        # The old 'outside' rule: a ray seeing floor to the horizon (or only far walls) marks the floor
        # beyond as outside. Live (21 Dec) the better floor detector saw far down the wide corridors
        # and this marked the maze itself outside; room_view (live) decides instead. None = on only
        # without a camera (the simulator), off on the real tank.
        self.extent_outside = (cam is None) if extent_outside is None else extent_outside
        self.odom = FloorOdometry(self.cam)
        self.rot = RotationEstimator(self.cam)
        self.last_motion = None       # the motion actually applied last frame, and its source
        self.last_source = None
        self.floor = None
        self.match = match
        self.manhattan = manhattan
        self.pose = (0.0, 0.0, 0.0)
        self.route = [self.pose]
        self.detections = []          # (x, y, label, confidence, photo)
        self.frames = 0
        self.corrections = 0
        self.started = time.time()
        stamp = time.strftime("%Y%m%d-%H%M%S")
        self.out_dir = out_dir or os.path.join(PASSES_DIR, stamp)
        self._last_refit = 0.0
        self._last_insert = None
        self.last_scan = []
        self.last_bottom = 1.0
        self.spinning = False         # set by the driver while turning in place: keep only the heading change
        self.scale = 1.0              # odometry distance scale, learned from walls ahead
        self._prev_ahead = None

    def reset_map(self, pose=None):
        """Fresh, empty map (same size and settings), keeping the floor model and odometry."""
        self.grid = OccupancyGrid(self.grid.n * self.grid.res, self.grid.res)
        if pose is not None:
            self.pose = pose
        self.route = [self.pose]
        self._last_insert = None

    # --- per-frame processing ----------------------------------------------------------------
    def process(self, frame, motion_hint=None):
        """Feeds one camera frame. motion_hint = (dX, dZ, dh) from the motor model, used when the
        floor odometry fails. Returns the scan used."""
        if self.floor is None:
            self.floor = FloorModel().fit(frame)       # first frame: the patch ahead is floor
        mask = self.floor.mask(frame, self.cam.horizon)
        h, w = mask.shape
        self.last_bottom = float(mask[int(h * 0.87):, int(w * 0.25):int(w * 0.75)].mean())  # floor just ahead
        scan = range_scan(mask, self.cam)
        floor_motion = self.odom.update(frame, mask)
        yaw = self.rot.update(frame)
        if self.spinning:
            # turning in place: whole-image rotation is the reliable measure; floor odometry
            # barely sees floor in narrow corridors and its turns were wrong by up to 180 deg live
            if yaw is not None:
                motion, src = (0.0, 0.0, yaw), "rotation"
            elif floor_motion is not None:
                motion, src = (0.0, 0.0, floor_motion[2]), "floor"
            else:
                motion, src = motion_hint, "motor model"
        elif floor_motion is not None:
            motion, src = floor_motion, "floor"
        else:
            motion, src = motion_hint, "motor model"
        self.last_motion, self.last_source = motion, src
        self._apply_motion(scan, motion)
        self._integrate(scan)
        self._maybe_refit(frame, scan)
        self.frames += 1
        return scan

    def process_scan(self, scan, motion):
        """Same as process() but from a ready scan and odometry motion (used by the simulator)."""
        self._apply_motion(scan, motion)
        self._integrate(scan)
        self.frames += 1

    @staticmethod
    def _ahead(scan, half_deg=4.0):
        rs = sorted(r for b, r, hit in scan if hit and r > 0 and abs(b) <= half_deg)
        return rs[len(rs) // 2] if len(rs) >= 3 else None

    def _apply_motion(self, scan, motion, rate=0.0):
        """Applies odometry. Optionally (rate > 0) scales it by a factor learned from walls straight
        ahead. Off by default: in simulation it lowered the find rate from 5/10 to 1/10."""
        ahead = self._ahead(scan)
        if motion is not None:
            dX, dZ, dh = motion
            if self.spinning:
                dX, dZ, dh = tank_shape.spin_motion(dh)    # the camera swings round the track pivot
            if self._prev_ahead is not None and ahead is not None and abs(dh) < 0.5 and dZ > 0.2:
                ratio = (self._prev_ahead - ahead) / dZ
                if 0.7 < ratio < 1.3:
                    self.scale += rate * (ratio - self.scale)
            self.pose = compose(self.pose, dX * self.scale, dZ * self.scale, dh)
        self._prev_ahead = ahead

    def _manhattan(self, scan, gain=0.5, max_offset=12.0, min_support=8):
        """Block mazes have walls in two perpendicular directions, aligned with the start corridor.
        Wall pieces seen in the scan give the heading error modulo 90 degrees; nudge it out."""
        x, y, h = self.pose
        pts = [(x + r * math.sin(math.radians(h + b)), y + r * math.cos(math.radians(h + b)))
               for b, r, hit in scan if hit and r > 0]
        # split the hits into continuous wall runs, then fit a straight line to each run
        runs, cur = [], pts[:1]
        for a, b in zip(pts, pts[1:]):
            if math.hypot(b[0] - a[0], b[1] - a[1]) > 1.5:
                runs.append(cur)
                cur = []
            cur.append(b)
        runs.append(cur)
        offs, weights = [], []
        for run in runs:
            if len(run) < min_support:
                continue
            arr = np.array(run)
            length = float(np.linalg.norm(arr[-1] - arr[0]))
            if length < 3.0:
                continue
            c = arr - arr.mean(axis=0)
            _, sv, vt = np.linalg.svd(c, full_matrices=False)
            if sv[1] > 0.25 * sv[0]:
                continue                                  # not a straight run (a corner or clutter)
            ang = math.degrees(math.atan2(vt[0, 1], vt[0, 0]))
            offs.append((ang + 45) % 90 - 45)             # deviation from the nearest axis
            weights.append(length)
        if not offs:
            return
        med = float(np.average(offs, weights=weights))
        if abs(med) > max_offset:
            return
        # a wall drawn rotated by +med (counter-clockwise) means the heading estimate is off by +med clockwise
        self.pose = (x, y, (h + gain * med) % 360)

    def _integrate(self, scan):
        self.last_scan = scan
        if self.manhattan:
            self._manhattan(scan)
        if self.match and self.frames > 3:
            corrected, gain = self.grid.match(self.pose, scan)
            if gain > 0:
                self.pose = corrected
                self.corrections += 1
        # insert only after real motion (or every ~10 frames when still) so one view isn't over-counted
        last = self._last_insert
        moved = last is None or math.hypot(self.pose[0] - last[0], self.pose[1] - last[1]) > 0.7 or \
            abs((self.pose[2] - last[2] + 180) % 360 - 180) > 4 or self.frames % 10 == 0
        if moved:
            self.grid.insert_scan(self.pose, scan, open_beyond=self.maze_size_cm, min_visible=self.min_visible_cm,
                                  mark_outside=self.extent_outside)
            self._last_insert = self.pose
        if math.hypot(self.pose[0] - self.route[-1][0], self.pose[1] - self.route[-1][1]) > 0.5 or \
                abs((self.pose[2] - self.route[-1][2] + 180) % 360 - 180) > 5:
            self.route.append(self.pose)

    def _maybe_refit(self, frame, scan, every_s=3.0, clear_cm=14.0):
        """Follows changing light: refit the floor colours from the patch ahead when it's clearly floor."""
        now = time.time()
        if now - self._last_refit < every_s:
            return
        ahead = [r for b, r, hit in scan if abs(b) < 10 and hit]
        if not ahead or min(ahead) > clear_cm:
            self.floor.refit(frame)
            self._last_refit = now

    def add_detection(self, label, confidence, photo="", bearing_deg=0.0, dist_cm=10.0):
        x, y, h = self.pose
        a = math.radians(h + bearing_deg)
        self.detections.append((x + dist_cm * math.sin(a), y + dist_cm * math.cos(a), label, confidence, photo))

    # --- output ------------------------------------------------------------------------------
    def stats(self):
        free = int(self.grid.free_mask().sum())
        occ = int(self.grid.occupied_mask().sum())
        cell = self.grid.res ** 2
        return {"frames": self.frames, "scan_corrections": self.corrections,
                "free_area_cm2": round(free * cell, 1), "wall_cells": occ,
                "frontiers": len(self.grid.frontiers()), "pose": [round(v, 1) for v in self.pose],
                "seconds": round(time.time() - self.started, 1), "detections": len(self.detections)}

    def save(self):
        os.makedirs(self.out_dir, exist_ok=True)
        fr = self.grid.frontiers()
        img = self.grid.render(self.route, self.pose, fr, detections=self.detections)
        cv2.imwrite(os.path.join(self.out_dir, "map.png"), img)
        np.savez_compressed(os.path.join(self.out_dir, "map.npz"), logodds=self.grid.logodds,
                            res=self.grid.res, x0=self.grid.x0, y1=self.grid.y1)
        with open(os.path.join(self.out_dir, "route.csv"), "w") as f:
            f.write("x_cm,y_cm,heading_deg\n")
            for x, y, h in self.route:
                f.write(f"{x:.1f},{y:.1f},{h:.1f}\n")
        summary = self.stats()
        summary["frontier_points"] = [[round(x, 1), round(y, 1), n] for x, y, n in fr]
        summary["detection_list"] = [{"x": round(x, 1), "y": round(y, 1), "label": lab, "confidence": c, "photo": p}
                                     for x, y, lab, c, p in self.detections]
        with open(os.path.join(self.out_dir, "summary.json"), "w") as f:
            json.dump(summary, f, indent=1)
        return self.out_dir
