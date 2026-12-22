"""Replay a recorded live run (recorder.py) through the current perception code, offline.

  python replay.py ../maze-map/passes/<time>            summary + replay_map.png
  python replay.py ../maze-map/passes/<time> --video     also replay.mp4 (frames with scan overlay)

What it reports:
  - how the tank actually moved: turn overshoot (asked vs measured), heading drift on straight
    drives, and the measured turn rate, from the mission log;
  - what perception did then (recorded) and does now (re-run on the saved frames): wall-ahead
    distance, 'wall ahead' stops under 2 cm, room-in-view frames;
  - a map rebuilt from the recorded poses with today's floor scan, so perception changes can be
    judged on real frames without driving.
"""
import argparse
import json
import math
import os
import re
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from drive import Driver  # noqa: E402
from floor import FloorModel, draw_scan, range_scan  # noqa: E402
from geometry import CameraModel  # noqa: E402
from grid import OccupancyGrid  # noqa: E402
from room_view import room_in_view  # noqa: E402


def load(run_dir):
    rec = os.path.join(run_dir, "rec")
    frames = [json.loads(l) for l in open(os.path.join(rec, "frames.jsonl"), encoding="utf-8") if l.strip()]
    events = [json.loads(l) for l in open(os.path.join(rec, "events.jsonl"), encoding="utf-8") if l.strip()] \
        if os.path.exists(os.path.join(rec, "events.jsonl")) else []
    return rec, frames, events


def motion_stats(events):
    turns, drifts = [], []
    for e in events:
        m = re.search(r"turn: ([+-][\d.]+) of ([+-][\d.]+) deg \(([^)]*)\)", e["msg"])
        if m:
            turns.append((float(m.group(2)), float(m.group(1)), m.group(3)))
        m = re.search(r"straight: ([\d.]+) of ([\d.]+) cm \(([^)]*)\), heading drift ([+-][\d.]+)", e["msg"])
        if m:
            drifts.append((float(m.group(1)), float(m.group(2)), m.group(3), float(m.group(4))))
    return turns, drifts


def main():
    p = argparse.ArgumentParser()
    p.add_argument("run_dir")
    p.add_argument("--maze-size", type=float, default=60.0)
    p.add_argument("--video", action="store_true")
    a = p.parse_args()
    rec, frames, events = load(a.run_dir)
    cam = CameraModel()
    imgs = [f for f in frames if f.get("img")]
    dur = frames[-1]["t"] - frames[0]["t"] if len(frames) > 1 else 0
    print(f"{len(frames)} frames over {dur:.0f} s ({len(frames) / max(dur, 1e-6):.1f} fps processed), {len(imgs)} saved")

    # --- how it moved ----------------------------------------------------------------------
    turns, drifts = motion_stats(events)
    full = [(asked, got) for asked, got, why in turns if why == "angle reached" and abs(asked) >= 20]
    if full:
        over = [got - asked if asked > 0 else asked - got for asked, got in full]
        print(f"turns: {len(turns)} ({sum(1 for t in turns if t[2] != 'angle reached')} stopped early: "
              f"{', '.join(sorted(set(t[2] for t in turns if t[2] != 'angle reached'))) or '-'}); "
              f"overshoot on turns >= 20 deg: median {np.median(over):+.1f} deg, range {min(over):+.1f}..{max(over):+.1f}")
    if drifts:
        moved = [d for d in drifts if d[0] >= 2.0]
        print(f"straight drives: {len(drifts)}; stops: "
              + ", ".join(f"{k} {sum(1 for d in drifts if d[2] == k)}" for k in sorted(set(d[2] for d in drifts))))
        if moved:
            per = [abs(d[3]) / d[0] for d in moved]
            print(f"  heading drift on drives >= 2 cm: median {np.median([abs(d[3]) for d in moved]):.1f} deg "
                  f"({np.median(per):.2f} deg/cm), worst {max(abs(d[3]) for d in moved):.1f} deg")
        zero = sum(1 for d in drifts if d[2] == "wall ahead" and d[0] < 0.5)
        print(f"  'wall ahead' before moving 0.5 cm: {zero} of {len(drifts)} drives")
    srcs = {}
    for f in frames:
        srcs[f.get("src")] = srcs.get(f.get("src"), 0) + 1
    print("pose from: " + ", ".join(f"{k} {100 * v / len(frames):.0f}%" for k, v in sorted(srcs.items(), key=lambda kv: -kv[1])))
    print(f"recorded: room in view on {sum(f.get('room', False) for f in frames)} frames; "
          f"wall ahead < 2 cm on {sum(1 for f in frames if f.get('front', 99) < 2)} frames")

    # --- perception re-run on the saved frames ----------------------------------------------
    floor = None
    grid = OccupancyGrid(150.0, 0.5)
    room_now, front_now, writer = 0, [], None
    for i, f in enumerate(imgs):
        img = cv2.imread(os.path.join(rec, "frames", f["img"]))
        if img is None:
            continue
        img = cv2.resize(img, (cam.width, cam.height))
        if floor is None:
            floor = FloorModel().fit(img)
        mask = floor.mask(img, cam.horizon)
        scan = range_scan(mask, cam)
        front_now.append(Driver.front_range(scan))
        if not f.get("spin") and room_in_view(img, a.maze_size, cam):
            room_now += 1
        if f.get("pose") and not f.get("spin"):
            grid.insert_scan(tuple(f["pose"]), scan, open_beyond=a.maze_size, mark_outside=False)
            if f.get("room"):
                grid.mark_outside_view(tuple(f["pose"]), hits=1)
        if a.video:
            v = draw_scan(img.copy(), mask, scan, cam)
            x, y, h = f.get("pose") or (0, 0, 0)
            txt = f"t {f['t']:.1f}s  pose ({x:.0f},{y:.0f}) {h:.0f}deg  {f.get('src')}  cmd {f.get('cmd')}"
            cv2.putText(v, txt, (8, 590), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
            if f.get("room"):
                cv2.putText(v, "ROOM IN VIEW", (560, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2, cv2.LINE_AA)
            if writer is None:
                writer = cv2.VideoWriter(os.path.join(a.run_dir, "replay.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 5,
                                         (v.shape[1], v.shape[0]))
            writer.write(v)
    if writer is not None:
        writer.release()
        print(f"video: {os.path.join(a.run_dir, 'replay.mp4')}")
    if front_now:
        fa = np.array(front_now)
        print(f"re-run now: room in view on {room_now} of {len(imgs)} saved frames; wall ahead < 2 cm on "
              f"{int((fa < 2).sum())}, median wall-ahead distance {np.median(fa[fa < 99]) if (fa < 99).any() else float('nan'):.1f} cm")
    route = [tuple(f["pose"]) for f in frames if f.get("pose")]
    cv2.imwrite(os.path.join(a.run_dir, "replay_map.png"), grid.render(route=route, pose=route[-1] if route else None))
    print(f"map from recorded poses: {os.path.join(a.run_dir, 'replay_map.png')}")


if __name__ == "__main__":
    main()
