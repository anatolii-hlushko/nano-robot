#!/usr/bin/env python3
"""MCP server for the Camera NanoTank.

Lets an LLM (in LM Studio, Claude Desktop or any other MCP client) look
through the tank's camera, drive it and change camera settings.

No dependencies: Python 3.8+ only. The MCP client starts this script and
talks to it over stdin/stdout (JSON-RPC 2.0, one message per line).

The computer running the client must reach the tank: join the tank's WiFi
(NanoTank) or put the tank on your home WiFi (HOME_SSID in the firmware).

Check the camera without an MCP client (saves one photo):
  python3 nanotank_mcp.py --snapshot photo.jpg

Environment variables:
  NANOTANK_HOST         tank address (default 192.168.4.1)
  NANOTANK_HTTP_PORT    control page port (default 80)
  NANOTANK_STREAM_PORT  video stream port (default 81)
"""
import base64
import json
import os
import socket
import sys
import tempfile
import time
import urllib.parse
import urllib.request

HOST = os.environ.get("NANOTANK_HOST", "192.168.4.1")
HTTP_PORT = int(os.environ.get("NANOTANK_HTTP_PORT", "80"))
STREAM_PORT = int(os.environ.get("NANOTANK_STREAM_PORT", "81"))
TIMEOUT = 5.0
MAX_DRIVE_MS = 5000      # one command never drives longer than this
RESEND_MS = 100          # the firmware stops the motors after 500 ms of silence
SERVER_INFO = {"name": "nanotank", "version": "1.0.1"}
PROTOCOLS = ["2025-06-18", "2025-03-26", "2024-11-05"]

INSTRUCTIONS = """You control the Camera NanoTank: a palm-sized tracked robot with a forward-facing camera.
Work in small steps: call look to see, then move for a short time (300-1000 ms), then look again.
Speeds are percentages; 40-70 is a good range indoors. Turning in place uses spin_left / spin_right.
Every movement stops by itself when its duration ends. Call stop at once if anything looks wrong."""


# ---------- talking to the tank ----------

def http_json(path):
    url = f"http://{HOST}:{HTTP_PORT}{path}"
    with urllib.request.urlopen(url, timeout=TIMEOUT) as r:
        return json.loads(r.read().decode("utf-8"))


SKIP_FRAMES = 2  # the first frames of a new connection can be stale or dark


def snapshot():
    """Returns a fresh JPEG frame from the tank's /raw stream.

    The first frames after connecting can be old buffers, and the first one
    after a camera setting changes is often black. In a browser they flash
    by unnoticed; a single photo must not be one of them, so the first
    SKIP_FRAMES are dropped. The tank serves one viewer at a time, so an open
    browser page takes the stream back after a second or so: if that cuts
    the connection early, the newest frame received is returned.
    """
    frames = []
    with socket.create_connection((HOST, STREAM_PORT), timeout=TIMEOUT) as s:
        s.sendall(f"GET /raw HTTP/1.1\r\nHost: {HOST}\r\nConnection: close\r\n\r\n".encode())
        buf = b""
        deadline = time.time() + TIMEOUT
        while time.time() < deadline and len(frames) <= SKIP_FRAMES:
            try:
                chunk = s.recv(16384)
            except socket.timeout:
                break
            if not chunk:
                break
            buf += chunk
            while True:  # take every complete part out of the buffer
                start = buf.find(b"--frame\r\n")
                head_end = buf.find(b"\r\n\r\n", start) if start >= 0 else -1
                if head_end < 0:
                    break
                headers = buf[start:head_end].decode("latin-1")
                length = next((int(line.split(":", 1)[1]) for line in headers.split("\r\n")
                               if line.lower().startswith("content-length:")), None)
                if length is None:
                    raise RuntimeError("stream part without Content-Length")
                body_start = head_end + 4
                if len(buf) < body_start + length:
                    break
                frames.append(buf[body_start:body_start + length])
                buf = buf[body_start + length:]
    if not frames:
        raise RuntimeError("no camera frame arrived (is the camera working?)")
    return frames[-1]


class DriveSocket:
    """Minimal WebSocket client for the tank's /ws drive channel."""

    def __init__(self):
        self.s = socket.create_connection((HOST, HTTP_PORT), timeout=TIMEOUT)
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall((f"GET /ws HTTP/1.1\r\nHost: {HOST}\r\nUpgrade: websocket\r\n"
                        f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
                        f"Sec-WebSocket-Version: 13\r\n\r\n").encode())
        reply = b""
        while b"\r\n\r\n" not in reply:
            chunk = self.s.recv(1024)
            if not chunk:
                break
            reply += chunk
        if b" 101 " not in reply.split(b"\r\n", 1)[0]:
            self.s.close()
            raise RuntimeError("the tank refused the drive connection")

    def _frame(self, opcode, payload):
        mask = os.urandom(4)
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.s.sendall(bytes([0x80 | opcode, 0x80 | len(payload)]) + mask + masked)

    def send(self, left, right):
        self._frame(0x1, f"{left},{right}".encode())

    def close(self):
        try:
            self._frame(0x8, b"")
        finally:
            self.s.close()


def drive_for(left_pct, right_pct, duration_ms):
    """Drives both tracks for duration_ms, then stops. Percent -100..100."""
    left = round(max(-100, min(100, left_pct)) * 2.55)
    right = round(max(-100, min(100, right_pct)) * 2.55)
    duration_ms = max(0, min(MAX_DRIVE_MS, int(duration_ms)))
    ws = DriveSocket()
    try:
        end = time.time() + duration_ms / 1000
        while time.time() < end:
            ws.send(left, right)
            time.sleep(min(RESEND_MS / 1000, max(0.0, end - time.time())))
        ws.send(0, 0)
        ws.send(0, 0)
    finally:
        ws.close()
    return left, right, duration_ms


# ---------- tools ----------

MOVES = {  # direction -> (left factor, right factor)
    "forward": (1, 1), "backward": (-1, -1),
    "turn_left": (0.35, 1), "turn_right": (1, 0.35),
    "spin_left": (-1, 1), "spin_right": (1, -1),
}
CAMERA_SETTINGS = ["framesize", "quality", "brightness", "contrast", "saturation", "special_effect",
                   "awb", "wb_mode", "aec", "ae_level", "agc", "gainceiling", "hmirror", "vflip"]

TOOLS = [
    {"name": "look",
     "description": "Take a photo with the tank's forward camera and return it as an image.",
     "inputSchema": {"type": "object", "properties": {}}},
    {"name": "move",
     "description": "Move the tank for a short time, then stop automatically.",
     "inputSchema": {"type": "object", "properties": {
         "direction": {"type": "string", "enum": list(MOVES),
                       "description": "turn_* curves while moving forward; spin_* turns in place"},
         "speed": {"type": "integer", "minimum": 1, "maximum": 100, "default": 60,
                   "description": "percent of full speed"},
         "duration_ms": {"type": "integer", "minimum": 50, "maximum": MAX_DRIVE_MS, "default": 600}},
         "required": ["direction"]}},
    {"name": "drive",
     "description": "Set each track's speed directly for a short time, then stop. Positive is forward.",
     "inputSchema": {"type": "object", "properties": {
         "left": {"type": "integer", "minimum": -100, "maximum": 100, "description": "left track, percent"},
         "right": {"type": "integer", "minimum": -100, "maximum": 100, "description": "right track, percent"},
         "duration_ms": {"type": "integer", "minimum": 50, "maximum": MAX_DRIVE_MS, "default": 600}},
         "required": ["left", "right"]}},
    {"name": "stop",
     "description": "Stop both tracks immediately.",
     "inputSchema": {"type": "object", "properties": {}}},
    {"name": "get_status",
     "description": "Read the tank's status: firmware version, camera sensor and current camera settings.",
     "inputSchema": {"type": "object", "properties": {}}},
    {"name": "set_camera",
     "description": ("Change one camera setting. framesize uses the values listed by get_status; "
                     "quality 8-40 (lower is sharper); brightness/contrast/saturation/ae_level -2..2; "
                     "awb/aec/agc/hmirror/vflip 0 or 1."),
     "inputSchema": {"type": "object", "properties": {
         "setting": {"type": "string", "enum": CAMERA_SETTINGS},
         "value": {"type": "integer"}},
         "required": ["setting", "value"]}},
]


PHOTO_PATH = os.path.join(tempfile.gettempdir(), "nanotank-look.jpg")


def save_photo(jpeg, path=PHOTO_PATH):
    """Keeps a copy of the last photo, so you can see exactly what the model got."""
    with open(path, "wb") as f:
        f.write(jpeg)
    return path


def text(msg):
    return {"content": [{"type": "text", "text": msg}]}


def call_tool(name, args):
    if name == "look":
        jpeg = snapshot()
        path = save_photo(jpeg)
        note = f"Camera frame, {len(jpeg) // 1024} KB, also saved to {path}."
        if len(jpeg) < 4000:  # a dark frame compresses to almost nothing
            note += " The frame is very small, so the scene is probably very dark."
        return {"content": [
            {"type": "image", "data": base64.b64encode(jpeg).decode("ascii"), "mimeType": "image/jpeg"},
            {"type": "text", "text": note}]}
    if name == "move":
        direction = args.get("direction")
        if direction not in MOVES:
            raise ValueError(f"direction must be one of {', '.join(MOVES)}")
        speed = max(1, min(100, int(args.get("speed", 60))))
        lf, rf = MOVES[direction]
        _, _, ms = drive_for(speed * lf, speed * rf, args.get("duration_ms", 600))
        return text(f"Moved {direction} at {speed}% for {ms} ms, then stopped.")
    if name == "drive":
        left, right, ms = drive_for(int(args["left"]), int(args["right"]), args.get("duration_ms", 600))
        return text(f"Drove left={left}/255, right={right}/255 for {ms} ms, then stopped.")
    if name == "stop":
        drive_for(0, 0, 0)
        return text("Stopped.")
    if name == "get_status":
        s = http_json("/status")
        if not s.get("ready"):
            return text(f"Camera not ready: {s.get('error', 'unknown error')}. Firmware {s.get('version', '?')}.")
        sizes = ", ".join(f"{v}={label}" for v, label in s.get("sizes", []))
        current = dict((v, label) for v, label in s.get("sizes", [])).get(s.get("framesize"), s.get("framesize"))
        return text(f"Firmware {s.get('version', '?')}. Camera ready, resolution {current}, quality {s.get('quality')}, "
                    f"brightness {s.get('brightness')}, flip {s.get('vflip')}, mirror {s.get('hmirror')}. "
                    f"Microphone {'built in' if s.get('mic') else 'off'}. framesize values: {sizes}.")
    if name == "set_camera":
        setting, value = args.get("setting"), int(args.get("value"))
        if setting not in CAMERA_SETTINGS:
            raise ValueError(f"setting must be one of {', '.join(CAMERA_SETTINGS)}")
        q = urllib.parse.urlencode({"var": setting, "val": value})
        http_json(f"/control?{q}")
        return text(f"Set {setting} to {value}.")
    raise ValueError(f"unknown tool {name}")


# ---------- MCP over stdio ----------

def reply(msg_id, result=None, error=None):
    msg = {"jsonrpc": "2.0", "id": msg_id}
    if error:
        msg["error"] = error
    else:
        msg["result"] = result
    sys.stdout.write(json.dumps(msg) + "\n")
    sys.stdout.flush()


def handle(msg):
    method, msg_id, params = msg.get("method"), msg.get("id"), msg.get("params") or {}
    if msg_id is None:  # notifications need no answer
        return
    if method == "initialize":
        wanted = params.get("protocolVersion")
        reply(msg_id, {"protocolVersion": wanted if wanted in PROTOCOLS else PROTOCOLS[0],
                       "capabilities": {"tools": {"listChanged": False}},
                       "serverInfo": SERVER_INFO, "instructions": INSTRUCTIONS})
    elif method == "ping":
        reply(msg_id, {})
    elif method == "tools/list":
        reply(msg_id, {"tools": TOOLS})
    elif method == "tools/call":
        try:
            reply(msg_id, call_tool(params.get("name"), params.get("arguments") or {}))
        except (OSError, RuntimeError, ValueError, KeyError, TypeError) as e:
            # Tool failures go back to the model as a result it can read and act on.
            reply(msg_id, {"content": [{"type": "text", "text": f"Error: {e}. "
                                        f"Is this computer on the tank's WiFi ({HOST})?"}],
                           "isError": True})
    else:
        reply(msg_id, error={"code": -32601, "message": f"Method not found: {method}"})


def main():
    # Test without any MCP client:  python3 nanotank_mcp.py --snapshot photo.jpg
    if len(sys.argv) >= 2 and sys.argv[1] == "--snapshot":
        path = sys.argv[2] if len(sys.argv) > 2 else "nanotank-snapshot.jpg"
        jpeg = snapshot()
        save_photo(jpeg, path)
        print(f"Saved a {len(jpeg)} byte photo from {HOST} to {os.path.abspath(path)}")
        return
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            reply(None, error={"code": -32700, "message": "Parse error"})
            continue
        handle(msg)


if __name__ == "__main__":
    main()
