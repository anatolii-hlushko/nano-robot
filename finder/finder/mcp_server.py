"""MCP server for the finder (stdio, JSON-RPC 2.0, one message per line; no MCP SDK needed).

Works with any MCP client: Claude Desktop / Claude Code, LM Studio, Cursor, VS Code, ...

  python -m finder.mcp_server

Tools:
  find_object       find a target in an image file / URL
  find_in_camera    find a target in a fresh frame from an MJPEG camera (default: the NanoTank)
  finder_status     which backends are available

Results come back as JSON text (for any model) plus the annotated image (for models with vision).
"""
import base64
import json
import os
import sys
import traceback

import cv2

from . import __version__, sources
from .backends import status
from .core import Finder, annotate

PROTOCOLS = ["2025-06-18", "2025-03-26", "2024-11-05"]
DEFAULT_CAMERA = os.environ.get("FINDER_CAMERA_URL", "http://192.168.4.1:81/raw")
INSTRUCTIONS = ("Finds objects in images by text description, optionally with reference photos and colour hints. "
                "Use find_in_camera to look through a robot's camera. 'best_horizontal_position' tells where the "
                "object is: -1 left edge, 0 centre, +1 right edge. Confirm important finds with verify=true.")

_COMMON = {
    "target": {"type": "string", "description": "what to find, e.g. 'Luigi figurine' or 'red toy car'"},
    "references": {"type": "array", "items": {"type": "string"},
                   "description": "optional paths or URLs of photos of the exact object"},
    "colors": {"type": "array", "items": {"type": "string"},
               "description": "optional colour hints: red, orange, yellow, lime, green, teal, blue, purple, pink, white, black"},
    "backends": {"type": "array", "items": {"type": "string", "enum": ["yolo", "reference", "llm"]},
                 "description": "optional; default uses every available local backend"},
    "verify": {"type": "boolean", "description": "ask the configured vision LLM to confirm the best candidate"},
    "min_confidence": {"type": "number", "description": "default 0.25"},
}

TOOLS = [
    {"name": "find_object", "description": "Find an object in an image file or image URL.",
     "inputSchema": {"type": "object", "properties": {
         "image": {"type": "string", "description": "file path or http(s) URL"}, **_COMMON},
         "required": ["image", "target"]}},
    {"name": "find_in_camera", "description": "Grab a fresh frame from an MJPEG camera and find an object in it.",
     "inputSchema": {"type": "object", "properties": {
         "camera_url": {"type": "string", "description": f"MJPEG stream URL (default {DEFAULT_CAMERA})"}, **_COMMON},
         "required": ["target"]}},
    {"name": "finder_status", "description": "Show which detection backends are available and how they are configured.",
     "inputSchema": {"type": "object", "properties": {}}},
]


def _run(img, args):
    finder = Finder(args.get("backends") or None, float(args.get("min_confidence", 0.25)))
    refs = [sources.load(r) for r in args.get("references", [])]
    res = finder.find(img, args["target"], refs, args.get("colors") or None, bool(args.get("verify")))
    ok, buf = cv2.imencode(".jpg", annotate(img, res), [cv2.IMWRITE_JPEG_QUALITY, 85])
    return {"content": [
        {"type": "text", "text": json.dumps(res.to_dict(), indent=1)},
        {"type": "image", "data": base64.b64encode(buf.tobytes()).decode("ascii"), "mimeType": "image/jpeg"},
    ]}


def call_tool(name, args):
    if name == "find_object":
        return _run(sources.load(args["image"]), args)
    if name == "find_in_camera":
        return _run(sources.from_mjpeg(args.get("camera_url") or DEFAULT_CAMERA), args)
    if name == "finder_status":
        return {"content": [{"type": "text", "text": json.dumps(status(), indent=1)}]}
    raise ValueError(f"unknown tool {name}")


# The protocol channel. Everything else that prints (Ultralytics logs, download bars) must not
# reach stdout, or it would corrupt the JSON-RPC stream, so main() points sys.stdout at stderr.
_proto = sys.stdout


def reply(msg_id, result=None, error=None):
    msg = {"jsonrpc": "2.0", "id": msg_id}
    msg["error" if error else "result"] = error or result
    _proto.write(json.dumps(msg) + "\n")
    _proto.flush()


def main():
    global _proto
    _proto = sys.stdout
    sys.stdout = sys.stderr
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
                           "serverInfo": {"name": "finder", "version": __version__}, "instructions": INSTRUCTIONS})
        elif method == "ping":
            reply(msg_id, {})
        elif method == "tools/list":
            reply(msg_id, {"tools": TOOLS})
        elif method == "tools/call":
            try:
                reply(msg_id, call_tool(params.get("name"), params.get("arguments") or {}))
            except Exception as e:  # report to the model as a tool error it can act on
                traceback.print_exc(file=sys.stderr)
                reply(msg_id, {"content": [{"type": "text", "text": f"Error: {e}"}], "isError": True})
        else:
            reply(msg_id, error={"code": -32601, "message": f"Method not found: {method}"})


if __name__ == "__main__":
    main()
