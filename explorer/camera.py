"""Background reader for the tank's MJPEG stream (port 81, /raw). Keeps only the newest frame."""
import socket
import threading
import time

import cv2
import numpy as np


class Camera:
    def __init__(self, host="192.168.4.1", port=81, timeout=5.0):
        self.host, self.port, self.timeout = host, port, timeout
        self._lock = threading.Lock()
        self._frame, self._t, self._n = None, 0.0, 0
        self._stop = threading.Event()
        self._thread = None
        self.fps = 0.0

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()

    def latest(self, newer_than=0, wait=1.5):
        """Returns (index, time, BGR frame) of the newest frame, waiting for one newer than newer_than."""
        end = time.time() + wait
        while time.time() < end:
            with self._lock:
                if self._frame is not None and self._n > newer_than:
                    return self._n, self._t, self._frame
            time.sleep(0.005)
        raise TimeoutError("no new camera frame")

    def _run(self):
        while not self._stop.is_set():
            try:
                self._read_stream()
            except (OSError, ValueError):
                time.sleep(0.5)  # reconnect

    def _read_stream(self):
        with socket.create_connection((self.host, self.port), timeout=self.timeout) as s:
            s.sendall(f"GET /raw HTTP/1.1\r\nHost: {self.host}\r\nConnection: close\r\n\r\n".encode())
            buf, t_last, count = b"", time.time(), 0
            while not self._stop.is_set():
                chunk = s.recv(65536)
                if not chunk:
                    return
                buf += chunk
                while True:
                    start = buf.find(b"--frame\r\n")
                    head_end = buf.find(b"\r\n\r\n", start) if start >= 0 else -1
                    if head_end < 0:
                        break
                    headers = buf[start:head_end].decode("latin-1")
                    length = next((int(l.split(":", 1)[1]) for l in headers.split("\r\n")
                                   if l.lower().startswith("content-length:")), None)
                    if length is None:
                        raise ValueError("part without Content-Length")
                    body = head_end + 4
                    if len(buf) < body + length:
                        break
                    jpeg = buf[body:body + length]
                    buf = buf[body + length:]
                    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                    if img is None:
                        continue
                    now = time.time()
                    with self._lock:
                        self._frame, self._t, self._n = img, now, self._n + 1
                    count += 1
                    if now - t_last >= 1.0:
                        self.fps, t_last, count = count / (now - t_last), now, 0
