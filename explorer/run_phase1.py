"""Phase 1 live tests on the tank.

  python run_phase1.py fps                  stream frame rate and odometry quality, tank still
  python run_phase1.py scan                 one floor mask + range scan, saved to out/
  python run_phase1.py straight CM [SPEED]  closed-loop straight drive (stops at walls)
  python run_phase1.py turn DEG [SPEED]     closed-loop turn, clockwise positive
  python run_phase1.py square               straight 8 cm, turn 90, x4 (checks drift)

Each run saves the first and last frame with the range scan drawn, to out/.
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
from odometry import FloorOdometry  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")


def save(name, frame, floor, cam):
    m = floor.mask(frame, cam.horizon)
    cv2.imwrite(os.path.join(OUT, name), draw_scan(frame, m, range_scan(m, cam), cam))


def main(args):
    os.makedirs(OUT, exist_ok=True)
    cam = CameraModel()
    camera = Camera().start()
    idx, _, frame = camera.latest(wait=6)
    floor = FloorModel().fit(frame)
    odom = FloorOdometry(cam)
    save(f"{args[0]}_start.jpg", frame, floor, cam)
    cmd = args[0]
    if cmd in ("fps", "scan"):
        n_ok = n = 0
        end = time.time() + (3 if cmd == "fps" else 0.5)
        while time.time() < end:
            idx, _, frame = camera.latest(idx)
            if odom.update(frame, floor.mask(frame, cam.horizon)) is not None:
                n_ok += 1
            n += 1
        x, y, h = odom.pose
        print(f"stream {camera.fps:.1f} fps, {n} frames, odometry fixes {n_ok}/{max(1, n - 1)}, "
              f"still-pose drift x {x:+.2f} y {y:+.2f} cm h {h if h < 180 else h - 360:+.2f} deg")
        camera.stop()
        return
    drv = Driver(camera, odom, floor)
    try:
        if cmd == "straight":
            drv.straight(float(args[1]), int(args[2]) if len(args) > 2 else 60)
        elif cmd == "turn":
            drv.turn(float(args[1]), int(args[2]) if len(args) > 2 else 55)
        elif cmd == "square":
            for _ in range(4):
                drv.straight(8)
                drv.turn(90)
        x, y, h = odom.pose
        print(f"final pose x {x:+.1f} y {y:+.1f} cm, heading {h:.1f} deg, stream {camera.fps:.1f} fps")
        _, _, frame = camera.latest(0)
        save(f"{cmd}_end.jpg", frame, floor, cam)
    finally:
        drv.close()
        camera.stop()


if __name__ == "__main__":
    main(sys.argv[1:])
