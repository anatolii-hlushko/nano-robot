"""A search mission on the real tank: explore the maze with a fresh map, watch for the target in
every frame, and on a sighting drive up and take a confirmed photo.

Used by run_explore.py (command line) and mcp_server.py (any MCP client). Runs in a background
thread so callers can watch status() and stop() it.
"""
import os
import threading
import time
import traceback

import cv2

from camera import Camera
from drive import Driver
from explore import Explorer
from geometry import CameraModel
from mapper import Mapper


class Mission:
    def __init__(self, target, references=(), colors=None, time_budget_s=780.0, min_conf=0.35, verify=False,
                 host="192.168.4.1", log=None, y_min=None, max_dist_cm=60.0, max_height_cm=15.0,
                 maze_size_cm=60.0, turn_scale=None, record_every=2):
        self.y_min = y_min
        self.max_dist_cm, self.max_height_cm = max_dist_cm, max_height_cm
        self.maze_size_cm = maze_size_cm
        self.turn_scale = turn_scale      # known turn-sensor correction: skips the calibration spin
        self.record_every = record_every  # save every Nth camera frame for replay (0 = don't record)
        self.recorder = None
        self.target, self.references, self.colors = target, list(references), colors
        self.budget, self.min_conf, self.verify, self.host = time_budget_s, min_conf, verify, host
        self.lines = []
        self._log_fn = log
        self.state = "idle"
        self.result = None
        self.mapper = self.driver = self.explorer = self.watcher = self.camera = None
        self._thread = None
        self.t0 = None

    def log(self, msg):
        line = f"[{time.strftime('%H:%M:%S')}] {msg}"
        self.lines = (self.lines + [line])[-200:]
        if self._log_fn:
            self._log_fn(line)
        if self.recorder is not None:
            self.recorder.event(msg)

    # --- control -----------------------------------------------------------------------------
    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self.log("stop requested")
        if self.driver:
            self.driver.abort = True
        if self.explorer:
            self.explorer.budget = 0

    def wait(self, timeout=None):
        if self._thread:
            self._thread.join(timeout)

    # --- the mission -------------------------------------------------------------------------
    def _run(self):
        self.t0 = time.time()
        self.state = "running"
        try:
            cam = CameraModel()
            self.camera = Camera(self.host).start()
            self.camera.latest(wait=6)                     # make sure frames arrive
            self.mapper = Mapper(cam, maze_size_cm=self.maze_size_cm)
            self.driver = Driver(self.camera, self.mapper, log=self.log)
            if self.record_every:
                from recorder import Recorder
                self.recorder = Recorder(self.mapper.out_dir, every=self.record_every)
                self.driver.recorder = self.recorder
                self.log(f"recording every {self.record_every}. frame to {self.recorder.dir}")
            if self.turn_scale:
                self.mapper.rot.scale = self.turn_scale
                self.driver.calibrated = True
            if self.target:
                from detect import TargetWatcher           # needs the finder (torch) environment
                self.watcher = TargetWatcher(self.camera, cam, self.target, self.references, self.colors,
                                             self.min_conf, save_dir=self.mapper.out_dir, log=self.log,
                                             on_found=self._on_found, max_dist_cm=self.max_dist_cm,
                                             max_height_cm=self.max_height_cm).start()
            threading.Thread(target=self._live_map, daemon=True).start()
            self.explorer = Explorer(self.driver, self.budget, log=self.log, clock=time.time, y_min=self.y_min)
            status = self.explorer.run()
            photo = None
            if self.explorer.found:
                self.state = "approaching target"
                photo = self.explorer.approach(photo_fn=self._final_photo)
            self.result = {"status": status, "found": bool(self.explorer.found), "sighting": self.explorer.found,
                           "photo": photo, "map_dir": self.mapper.save(), "stats": self.mapper.stats()}
            self.state = "done"
            self.log(f"mission finished: {status}; map saved to {self.result['map_dir']}")
        except Exception as e:
            self.state = "error"
            self.result = {"error": str(e), "trace": traceback.format_exc()}
            self.log(f"mission error: {e}")
            if self.mapper:
                try:
                    self.result["map_dir"] = self.mapper.save()
                except Exception as e2:
                    self.log(f"could not save the map: {e2}")
        finally:
            if self.recorder is not None:
                self.recorder.close()
            if self.watcher:
                self.watcher.stop()
            if self.driver:
                self.driver.close()
            if self.camera:
                self.camera.stop()

    def _live_map(self, every_s=15.0):
        """Writes live_map.png (and live_view.jpg, the current camera frame) while running."""
        while self.state in ("running", "approaching target"):
            time.sleep(every_s)
            try:
                os.makedirs(self.mapper.out_dir, exist_ok=True)
                cv2.imwrite(os.path.join(self.mapper.out_dir, "live_map.png"), self.map_image())
                _, _, frame = self.camera.latest(0, wait=0.5)
                cv2.imwrite(os.path.join(self.mapper.out_dir, "live_view.jpg"), frame)
            except Exception:
                pass

    def _on_found(self, det):
        self.driver.detection = det
        self.mapper.add_detection(det["label"], det["confidence"], det.get("photo", ""), det["bearing_deg"], det["dist_cm"])

    def _final_photo(self):
        """Still, sharp photo of the target, confirmed by the finder (with the LLM if verify)."""
        self.driver.stop(settle=0.4)
        _, _, frame = self.camera.latest(0)
        res = self.watcher.check(frame, verify=self.verify) if self.watcher else None
        path = os.path.join(self.mapper.out_dir, "target_photo.jpg")
        os.makedirs(self.mapper.out_dir, exist_ok=True)
        if res is not None:
            from finder.core import annotate
            cv2.imwrite(path, annotate(frame, res))
            self.log(f"final photo: found={res.found} conf={res.best.confidence if res.best else 0:.2f} {res.llm_verdict}")
        else:
            cv2.imwrite(path, frame)
        return path

    # --- status ------------------------------------------------------------------------------
    def status(self):
        st = {"state": self.state, "elapsed_s": round(time.time() - self.t0, 1) if self.t0 else 0,
              "budget_s": self.budget, "log": self.lines[-12:]}
        if self.explorer:
            st["explorer"] = self.explorer.status
            st["legs"] = self.explorer.legs
        if self.mapper:
            st["map"] = self.mapper.stats()
        if self.watcher:
            st["finder_checks"] = self.watcher.checks
            st["sighting"] = self.watcher.found
        if self.result:
            st["result"] = self.result
        return st

    def map_image(self):
        if not self.mapper:
            return None
        g = self.mapper.grid
        return g.render(self.mapper.route, self.mapper.pose, g.frontiers(), detections=self.mapper.detections)
