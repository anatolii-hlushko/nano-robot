#!/usr/bin/env python3
"""Minimal MCP client for nanotank_mcp.py: spawns the server over stdio (JSON-RPC 2.0)
and runs a sequence of tool calls given on the command line.

Commands:
  f:SPEED:MS  b:SPEED:MS  sl:SPEED:MS  sr:SPEED:MS  tl:SPEED:MS  tr:SPEED:MS   (move)
  d:LEFT:RIGHT:MS   (drive)      look[:label]      status      cam:SETTING:VALUE
  stop              wait:MS
"""
import base64
import json
import os
import subprocess
import sys
import time

SERVER = r"C:\Projects\nano-robot\mcp\nanotank_mcp.py"
MAPDIR = r"C:\Projects\nano-robot\maze-map"
POSE_FILE = os.path.join(MAPDIR, "pose.json")
ROUTE_FILE = os.path.join(MAPDIR, "route.csv")
CM_PER_MS = 0.0035     # forward speed at 100% (3.5 cm/s; 3-7 cm/s depending on battery)
DEG_PER_MS = 0.15      # spin rate at 100% (300 ms ~ 45 deg)


def load_pose():
    try:
        with open(POSE_FILE) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {"x": 0.0, "y": 0.0, "h": 0.0}


def save_pose(p):
    with open(POSE_FILE, "w") as f:
        json.dump(p, f)


def log_route(p, cmd, photo=""):
    new = not os.path.exists(ROUTE_FILE)
    with open(ROUTE_FILE, "a") as f:
        if new:
            f.write("time,x_cm,y_cm,heading_deg,command,photo\n")
        f.write(f"{time.strftime('%H:%M:%S')},{p['x']:.1f},{p['y']:.1f},{p['h']:.0f},{cmd},{photo}\n")


def update_pose(p, left, right, ms):
    """Dead reckoning from track percentages (-100..100) and duration."""
    import math
    fwd = (left + right) / 200 * CM_PER_MS * ms
    turn = (left - right) / 200 * DEG_PER_MS * ms   # left faster -> turns right (clockwise)
    p["h"] = (p["h"] + turn / 2) % 360
    p["x"] += fwd * math.sin(math.radians(p["h"]))
    p["y"] += fwd * math.cos(math.radians(p["h"]))
    p["h"] = (p["h"] + turn / 2) % 360
SHOTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "shots")
os.makedirs(SHOTS, exist_ok=True)
DIRS = {"f": "forward", "b": "backward", "sl": "spin_left", "sr": "spin_right",
        "tl": "turn_left", "tr": "turn_right"}


def main():
    env = dict(os.environ, NANOTANK_HOST="192.168.4.1")
    p = subprocess.Popen([sys.executable, "-u", SERVER], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                         text=True, bufsize=1, env=env)
    counter = [0]

    def send(obj):
        p.stdin.write(json.dumps(obj) + "\n")
        p.stdin.flush()

    def rpc(method, params=None):
        counter[0] += 1
        send({"jsonrpc": "2.0", "id": counter[0], "method": method, "params": params or {}})
        while True:
            line = p.stdout.readline()
            if not line:
                raise RuntimeError("MCP server closed")
            msg = json.loads(line)
            if msg.get("id") == counter[0]:
                return msg

    rpc("initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                       "clientInfo": {"name": "claude-tank-client", "version": "1.0"}})
    send({"jsonrpc": "2.0", "method": "notifications/initialized"})
    t0 = time.time()
    pose = load_pose()
    factors = {"f": (1, 1), "b": (-1, -1), "sl": (-1, 1), "sr": (1, -1), "tl": (0.35, 1), "tr": (1, 0.35)}
    for cmd in sys.argv[1:]:
        parts = cmd.split(":")
        op = parts[0]
        if op == "pose":   # pose:reset  or  pose:set:X:Y:HEADING  (after recognising a landmark)
            pose = {"x": 0.0, "y": 0.0, "h": 0.0} if parts[1] == "reset" else \
                {"x": float(parts[2]), "y": float(parts[3]), "h": float(parts[4])}
            save_pose(pose)
            log_route(pose, cmd)
            print(f"pose -> x={pose['x']:.1f} y={pose['y']:.1f} h={pose['h']:.0f}")
            continue
        if op in factors:
            lf, rf = factors[op]
            update_pose(pose, int(parts[1]) * lf, int(parts[1]) * rf, int(parts[2]))
        elif op == "d":
            update_pose(pose, int(parts[1]), int(parts[2]), int(parts[3]))
        if op in DIRS:
            name, args = "move", {"direction": DIRS[op], "speed": int(parts[1]), "duration_ms": int(parts[2])}
        elif op == "d":
            name, args = "drive", {"left": int(parts[1]), "right": int(parts[2]), "duration_ms": int(parts[3])}
        elif op == "look":
            name, args = "look", {}
        elif op == "status":
            name, args = "get_status", {}
        elif op == "cam":
            name, args = "set_camera", {"setting": parts[1], "value": int(parts[2])}
        elif op == "stop":
            name, args = "stop", {}
        elif op == "wait":
            time.sleep(int(parts[1]) / 1000)
            continue
        else:
            print(f"?? unknown command {cmd}")
            continue
        res = rpc("tools/call", {"name": name, "arguments": args})
        result = res.get("result") or {}
        out = []
        for c in result.get("content", []):
            if c.get("type") == "image":
                existing = [f for f in os.listdir(SHOTS) if f.endswith(".jpg")]
                label = parts[1] if len(parts) > 1 else ""
                fname = f"{len(existing) + 1:03d}{('_' + label) if label else ''}.jpg"
                path = os.path.join(SHOTS, fname)
                with open(path, "wb") as fh:
                    fh.write(base64.b64decode(c["data"]))
                out.append(f"IMAGE {path}")
            elif c.get("type") == "text" and name != "look":
                out.append(c["text"])
        if res.get("error"):
            out.append(f"RPC ERROR {res['error']}")
        photo = next((o[6:] for o in out if o.startswith("IMAGE ")), "")
        if op in factors or op in ("d", "look"):
            save_pose(pose)
            log_route(pose, cmd, os.path.basename(photo))
        print(f"[{time.time() - t0:5.2f}s] {cmd}: " + " | ".join(out)
              + f"  @ x={pose['x']:.1f} y={pose['y']:.1f} h={pose['h']:.0f}")
    p.stdin.close()
    p.wait(timeout=5)


if __name__ == "__main__":
    main()
