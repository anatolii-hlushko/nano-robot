"""Live tests on the tank (phases 1-2). Every command that drives also builds a fresh map.

  python run_phase1.py fps                    stream rate and odometry quality, tank still
  python run_phase1.py scan                   one floor mask + range scan, saved to out/
  python run_phase1.py straight CM [SPEED]    closed-loop straight drive (stops at walls)
  python run_phase1.py turn DEG [SPEED]       closed-loop turn, clockwise positive
  python run_phase1.py square                 straight 8 cm, turn 90, x4 (checks drift)
  python run_phase1.py route "f15 r90 f8 l90 s"
                                              moves: fN forward N cm, bN back, rN / lN turn right /
                                              left N deg, s = 360 deg look-around in 8 steps

Driving commands save the pass (map.png, route.csv, summary.json) under maze-map/passes/<time>/.
"""
import os
import sys
import time

import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera import Camera  # noqa: E402
from drive import Driver  # noqa: E402
from floor import FloorModel, draw_scan, range_scan  # noqa: E402
from geometry import CameraModel  # noqa: E402
from mapper import Mapper  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")


def save_view(name, frame, floor, cam):
    m = floor.mask(frame, cam.horizon)
    cv2.imwrite(os.path.join(OUT, name), draw_scan(frame, m, range_scan(m, cam), cam))


def run_route(drv, spec):
    for tok in spec.split():
        kind, val = tok[0], float(tok[1:]) if len(tok) > 1 else 0.0
        if kind == "f":
            drv.straight(val)
        elif kind == "b":
            drv.straight(-val)
        elif kind == "r":
            drv.turn(val)
        elif kind == "l":
            drv.turn(-val)
        elif kind == "s":
            for _ in range(8):
                drv.turn(45)
        else:
            print("unknown move", tok)


def main(args):
    os.makedirs(OUT, exist_ok=True)
    cam = CameraModel()
    camera = Camera().start()
    idx, _, frame = camera.latest(wait=6)
    cmd = args[0]
    if cmd in ("fps", "scan"):
        floor = FloorModel().fit(frame)
        save_view(f"{cmd}.jpg", frame, floor, cam)
        mapper = Mapper(cam)
        n_ok = n = 0
        end = time.time() + (3 if cmd == "fps" else 0.5)
        while time.time() < end:
            idx, _, frame = camera.latest(idx)
            mapper.process(frame)
            n_ok += mapper.odom.last is not None
            n += 1
        x, y, h = mapper.pose
        print(f"stream {camera.fps:.1f} fps, {n} frames, odometry fixes {n_ok}/{max(1, n - 1)}, "
              f"still-pose drift x {x:+.2f} y {y:+.2f} cm h {h if h < 180 else h - 360:+.2f} deg")
        camera.stop()
        return
    mapper = Mapper(cam)
    drv = Driver(camera, mapper)
    try:
        if cmd == "straight":
            drv.straight(float(args[1]), int(args[2]) if len(args) > 2 else 60)
        elif cmd == "turn":
            drv.turn(float(args[1]), int(args[2]) if len(args) > 2 else 55)
        elif cmd == "square":
            run_route(drv, "f8 r90 f8 r90 f8 r90 f8 r90")
        elif cmd == "route":
            run_route(drv, args[1])
        else:
            print(__doc__)
            return
        x, y, h = mapper.pose
        print(f"final pose x {x:+.1f} y {y:+.1f} cm, heading {h:.1f} deg, stream {camera.fps:.1f} fps")
        print("map saved to", mapper.save(), mapper.stats())
    finally:
        drv.close()
        camera.stop()


if __name__ == "__main__":
    main(sys.argv[1:])
