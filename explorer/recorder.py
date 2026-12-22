"""Flight recorder for live runs: what the tank saw and did, for offline replay (replay.py).

Writes into <mission dir>/rec/:
  frames.jsonl  one line per camera frame the driver processed: time, frame index, motor command,
                pose estimate and its source, measured motion, turning flag, room-in-view flag,
                distance to the wall ahead, and the saved image's name (every Nth frame)
  frames/       the saved camera frames (JPEG)
  events.jsonl  every mission log line (legs, plans, moves, stops), timestamped

The simulator is too kind (exact wall distances, no blur, no stalls, no snags); replaying real
frames through the real perception code is how to fix what the camera actually gets wrong.
"""
import json
import os
import threading
import time

import cv2


class Recorder:
    def __init__(self, out_dir, every=2, quality=85):
        self.dir = os.path.join(out_dir, "rec")
        self.frames_dir = os.path.join(self.dir, "frames")
        os.makedirs(self.frames_dir, exist_ok=True)
        self.every, self.quality = max(1, int(every)), int(quality)
        self._frames = open(os.path.join(self.dir, "frames.jsonl"), "a", encoding="utf-8")
        self._events = open(os.path.join(self.dir, "events.jsonl"), "a", encoding="utf-8")
        self._lock = threading.Lock()
        self.n = 0
        self.saved = 0
        self.t0 = time.time()

    def frame(self, frame_idx, frame, info):
        """Called by the driver for each processed frame. info: plain JSON-able values."""
        with self._lock:
            img = None
            if self.n % self.every == 0 and frame is not None:
                img = f"{frame_idx:06d}.jpg"
                cv2.imwrite(os.path.join(self.frames_dir, img), frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                self.saved += 1
            rec = {"t": round(time.time() - self.t0, 3), "idx": int(frame_idx), "img": img}
            rec.update(info)
            self._frames.write(json.dumps(rec, separators=(",", ":")) + "\n")
            self.n += 1
            if self.n % 20 == 0:
                self._frames.flush()

    def event(self, text):
        with self._lock:
            self._events.write(json.dumps({"t": round(time.time() - self.t0, 3), "msg": text}) + "\n")
            self._events.flush()

    def close(self):
        with self._lock:
            for f in (self._frames, self._events):
                try:
                    f.flush()
                    f.close()
                except Exception:
                    pass
