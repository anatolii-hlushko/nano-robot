"""Short scripted, recorded run to measure how the real tank moves and what its camera gets right,
for replay.py and for tuning the simulator. No search.

  python measure_run.py [--turn-scale 0.64] [--maze-size 60] [--forward 8]

Sequence (stops at once if the room comes into view, a drive meets a wall, or a turn climbs):
  1. 3 s still                      (still frames: noise of the pose and the floor scan)
  2. forward --forward cm, back the same   (straight drift, distance scale, reversing)
  3. turns +45, -45, +90, -90       (overshoot per size, both directions)
  4. a full look-around, 8 x 45     (if the planner says there is room), else +-30 sweep
  5. 2 s still
Everything goes to maze-map/passes/<time>/rec/ (frames, state, log) plus the map.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera import Camera  # noqa: E402
from drive import Driver  # noqa: E402
from geometry import CameraModel  # noqa: E402
from lattice import LatticePlanner  # noqa: E402
from mapper import Mapper  # noqa: E402
from recorder import Recorder  # noqa: E402


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="192.168.4.1")
    p.add_argument("--turn-scale", type=float, default=0.64)
    p.add_argument("--maze-size", type=float, default=60.0)
    p.add_argument("--forward", type=float, default=8.0, help="cm to drive forward (then back); keep it inside the maze")
    a = p.parse_args()
    t0 = time.time()
    lines = []

    def log(msg):
        line = f"[{time.strftime('%H:%M:%S')}] {msg}"
        print(line, flush=True)
        lines.append(line)
        if rec is not None:
            rec.event(msg)

    rec = None
    cam_model = CameraModel()
    cam = Camera(a.host).start()
    cam.latest(wait=6)
    mapper = Mapper(cam_model, maze_size_cm=a.maze_size)
    mapper.rot.scale = a.turn_scale
    rec = Recorder(mapper.out_dir, every=1)               # every frame: this run is short
    drv = Driver(cam, mapper, log=log)
    drv.recorder = rec
    drv.calibrated = True
    log(f"measuring run: turn scale {a.turn_scale}, maze size {a.maze_size}, recording to {rec.dir}")

    def still(s):
        end = time.time() + s
        while time.time() < end:
            drv.step()

    def stop_now(reason):
        return reason in ("wall ahead", "maze edge", "climbing", "aborted", "odometry lost")

    try:
        log("1. still 3 s")
        still(3.0)
        if drv.room_ahead:
            log("the room is in view straight ahead: skipping the forward drive")
        else:
            log(f"2. forward {a.forward} cm")
            driven, reason = drv.straight(a.forward, min_gap=3.0)
            log(f"   back {driven:.1f} cm (the same track)")
            drv.straight(-driven)
        for deg in (45, -45, 90, -90):
            log(f"3. turn {deg:+d}")
            _, reason = drv.turn(deg)
            if reason == "climbing":
                log("   climbing: skipping the remaining turns")
                break
            still(0.5)
        lp = LatticePlanner(mapper.grid, pose=drv.pose)
        if lp.spin_ok(drv.pose):
            log("4. look-around 8 x 45")
            for _ in range(8):
                if drv.turn(45)[1] == "climbing":
                    break
        else:
            log("4. no room for a full spin: sweep +-30")
            for d in (-30, 60, -30):
                if drv.turn(d)[1] == "climbing":
                    break
        log("5. still 2 s")
        still(2.0)
    except KeyboardInterrupt:
        log("interrupted")
    finally:
        try:
            drv.close()
        except Exception:
            pass
        cam.stop()
        try:
            log(f"map saved to {mapper.save()}")
        except Exception as e:
            log(f"could not save the map: {e}")
        rec.close()
        print(f"done in {time.time() - t0:.0f} s; replay with: python replay.py {mapper.out_dir}")


if __name__ == "__main__":
    main()
