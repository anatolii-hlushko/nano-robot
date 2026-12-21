"""MCP server for autonomous maze search with the NanoTank (stdio JSON-RPC; any MCP client).

  <finder venv python> C:\\Projects\\nano-robot\\explorer\\mcp_server.py

Tools:
  explore_start   start a search mission (target text, optional reference photos / colours, budget)
  explore_status  progress: state, log, map stats, sighting; with the live map image and camera view
  explore_stop    stop the mission (the tank stops, the map is saved)

One mission at a time. The mission drives on its own at ~10 Hz; the model only starts, watches
and stops it, so slow model replies no longer cost battery.
"""
import base64
import json
import os
import sys
import traceback

import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mission import Mission  # noqa: E402

PROTOCOLS = ["2025-06-18", "2025-03-26", "2024-11-05"]
INSTRUCTIONS = ("Runs an autonomous search with a small camera robot in a maze: it maps the maze (fresh map each "
                "pass), explores every reachable unseen area, and watches every camera frame for the target. Start "
                "with explore_start, then poll explore_status every 20-60 s (each status includes the live map); "
                "the mission ends by itself when the target is photographed, nothing reachable is left unexplored, "
                "or the battery budget is used. Always check the final photo yourself before reporting a find.")

TOOLS = [
    {"name": "explore_start", "description": "Start an autonomous search mission with the tank.",
     "inputSchema": {"type": "object", "properties": {
         "target": {"type": "string", "description": "what to find, e.g. 'Luigi figurine'; empty = map only"},
         "references": {"type": "array", "items": {"type": "string"}, "description": "photos of the exact object"},
         "colors": {"type": "array", "items": {"type": "string"}, "description": "colour hints, e.g. ['green','blue']"},
         "time_budget_s": {"type": "number", "description": "battery to use, seconds (default 780 = 13 min)"},
         "verify": {"type": "boolean", "description": "confirm the final photo with the configured vision LLM"},
         "max_dist_cm": {"type": "number", "description": "ignore sightings farther than this (default 60)"},
         "max_height_cm": {"type": "number", "description": "ignore sightings taller than this (default 15, toy-sized); raise for bigger objects"},
         "maze_size_cm": {"type": "number", "description": "maze size: walls farther than this count as the room outside (default 35, the block maze); raise for bigger mazes"},
         "fence_behind_cm": {"type": "number", "description": "never go more than this behind the start line (start facing into the maze)"}}}},
    {"name": "explore_status", "description": "Mission progress with the live map and the current camera view.",
     "inputSchema": {"type": "object", "properties": {}}},
    {"name": "explore_stop", "description": "Stop the mission now; the map is saved.",
     "inputSchema": {"type": "object", "properties": {}}},
]

_mission = None


def _img(img, max_side=640):
    h, w = img.shape[:2]
    s = min(1.0, max_side / max(h, w))
    if s < 1:
        img = cv2.resize(img, (int(w * s), int(h * s)), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
    return {"type": "image", "data": base64.b64encode(buf.tobytes()).decode("ascii"), "mimeType": "image/jpeg"}


def call_tool(name, args):
    global _mission
    if name == "explore_start":
        if _mission and _mission.state in ("running", "approaching target"):
            return {"content": [{"type": "text", "text": "A mission is already running; stop it first."}], "isError": True}
        _mission = Mission(args.get("target") or None, args.get("references", []), args.get("colors") or None,
                           float(args.get("time_budget_s", 780)), verify=bool(args.get("verify")),
                           y_min=-float(args["fence_behind_cm"]) if args.get("fence_behind_cm") is not None else None,
                           max_dist_cm=float(args.get("max_dist_cm", 60)), max_height_cm=float(args.get("max_height_cm", 15)),
                           maze_size_cm=float(args.get("maze_size_cm", 35))).start()
        return {"content": [{"type": "text", "text": "Mission started. Poll explore_status."}]}
    if name == "explore_status":
        if not _mission:
            return {"content": [{"type": "text", "text": "No mission yet."}]}
        content = [{"type": "text", "text": json.dumps(_mission.status(), indent=1, default=str)}]
        mp = _mission.map_image()
        if mp is not None:
            content.append(_img(mp))
        if _mission.camera:
            try:
                _, _, frame = _mission.camera.latest(0, wait=0.5)
                content.append(_img(frame))
            except TimeoutError:
                pass
        photo = (_mission.result or {}).get("photo")
        if photo and os.path.exists(photo):
            content.append(_img(cv2.imread(photo)))
        return {"content": content}
    if name == "explore_stop":
        if _mission:
            _mission.stop()
            _mission.wait(15)
        return {"content": [{"type": "text", "text": json.dumps(_mission.status() if _mission else {}, default=str)}]}
    raise ValueError(f"unknown tool {name}")


_proto = sys.stdout


def reply(msg_id, result=None, error=None):
    msg = {"jsonrpc": "2.0", "id": msg_id}
    msg["error" if error else "result"] = error or result
    _proto.write(json.dumps(msg) + "\n")
    _proto.flush()


def main():
    global _proto
    _proto, sys.stdout = sys.stdout, sys.stderr      # keep library prints off the protocol channel
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            reply(None, error={"code": -32700, "message": "Parse error"})
            continue
        method, msg_id, params = msg.get("method"), msg.get("id"), msg.get("params") or {}
        if msg_id is None:
            continue
        if method == "initialize":
            v = params.get("protocolVersion")
            reply(msg_id, {"protocolVersion": v if v in PROTOCOLS else PROTOCOLS[0],
                           "capabilities": {"tools": {"listChanged": False}},
                           "serverInfo": {"name": "nanotank-explorer", "version": "0.1.0"}, "instructions": INSTRUCTIONS})
        elif method == "ping":
            reply(msg_id, {})
        elif method == "tools/list":
            reply(msg_id, {"tools": TOOLS})
        elif method == "tools/call":
            try:
                reply(msg_id, call_tool(params.get("name"), params.get("arguments") or {}))
            except Exception as e:
                traceback.print_exc(file=sys.stderr)
                reply(msg_id, {"content": [{"type": "text", "text": f"Error: {e}"}], "isError": True})
        else:
            reply(msg_id, error={"code": -32601, "message": f"Method not found: {method}"})
    if _mission:
        _mission.stop()


if __name__ == "__main__":
    main()
