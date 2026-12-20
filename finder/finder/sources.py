"""Image sources: a file, an image URL, or one frame from an MJPEG camera stream."""
import socket
import time
import urllib.parse
import urllib.request

import cv2
import numpy as np


def from_url(url, timeout=10):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        data = r.read()
    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError(f"{url} did not return an image")
    return img


def from_mjpeg(url="http://192.168.4.1:81/raw", skip=2, timeout=5.0):
    """Grabs a fresh frame from a multipart MJPEG stream (e.g. the NanoTank's port 81)."""
    u = urllib.parse.urlparse(url)
    host, port, path = u.hostname, u.port or 80, u.path or "/"
    frames = []
    with socket.create_connection((host, port), timeout=timeout) as s:
        s.sendall(f"GET {path} HTTP/1.1\r\nHost: {host}\r\nConnection: close\r\n\r\n".encode())
        buf, deadline = b"", time.time() + timeout
        while time.time() < deadline and len(frames) <= skip:
            chunk = s.recv(65536)
            if not chunk:
                break
            buf += chunk
            while True:
                a = buf.find(b"\xff\xd8")
                b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                if b < 0:
                    break
                frames.append(buf[a:b + 2])
                buf = buf[b + 2:]
    if not frames:
        raise RuntimeError(f"no frame from {url}")
    img = cv2.imdecode(np.frombuffer(frames[-1], np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError("could not decode the camera frame")
    return img


def load(source):
    """source: file path, http(s) image URL, or 'mjpeg:<url>' for a stream frame."""
    if isinstance(source, np.ndarray):
        return source
    s = str(source)
    if s.startswith("mjpeg:"):
        return from_mjpeg(s[6:])
    if s.startswith(("http://", "https://")):
        return from_url(s)
    img = cv2.imread(s)
    if img is None:
        raise ValueError(f"cannot read image {s}")
    return img
