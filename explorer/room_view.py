"""'Room in view': is the camera looking out of the maze, at the open room?

Inside the block maze the floor straight ahead always ends at a block wall within the maze size.
Looking out through an opening, the floor runs on to furniture or a skirting board far away.
This finds, for each image column in the middle of the view, where the floor ends, comparing
colour tint only (Lab a/b, not brightness: in evening light the far floor is lighter, and the
floor model read it as wall). Works from the current image alone, so heading or map errors don't
matter.
"""
import cv2
import numpy as np

from geometry import CameraModel


def floor_end_rows(frame, cam: CameraModel = None, cols=(0.36, 0.64), step=6, tint=9.0, run=6):
    """Row where the floor ends in each sampled central column (None = floor up to the horizon)."""
    cam = cam or CameraModel()
    img = cv2.resize(frame, (cam.width, cam.height)) if frame.shape[1] != cam.width else frame
    lab = cv2.cvtColor(cv2.GaussianBlur(img, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    h, w = lab.shape[:2]
    hor = int(cam.horizon)
    ref = np.median(lab[int(h * 0.88):, int(w * cols[0]):int(w * cols[1]), 1:].reshape(-1, 2), axis=0)
    out = []
    for c in range(int(w * cols[0]), int(w * cols[1]), step):
        d = np.linalg.norm(lab[hor:, max(0, c - 2):c + 3, 1:].mean(axis=1) - ref, axis=1)   # rows hor..h-1
        off = d > tint
        end = None
        for r in range(len(off) - 1, -1, -1):               # walk up from the bottom
            if off[r] and off[max(0, r - run + 1):r + 1].all():
                end = hor + r
                break
        out.append(end)
    return out


def bottom_is_floor(frame, cam: CameraModel = None):
    """Is the bottom-middle of the picture wood floor (yellowish tint, some grain)? A wall that
    fills the view is neutral or bluish and smooth. Measured 21 Dec: floor b* +6..+18, grain >= 2;
    close walls b* <= 0, grain < 1."""
    cam = cam or CameraModel()
    img = cv2.resize(frame, (cam.width, cam.height)) if frame.shape[1] != cam.width else frame
    h, w = img.shape[:2]
    patch = img[int(h * 0.88):, int(w * 0.36):int(w * 0.64)]
    lab = cv2.cvtColor(cv2.GaussianBlur(patch, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
    grain = float(cv2.Laplacian(cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY), cv2.CV_32F).var())
    a = float(np.median(lab[..., 1])) - 128
    b = float(np.median(lab[..., 2])) - 128
    # wood: yellowish, not red (21 Dec daylight: floor a <= +2, b - a >= +4; pale pink blocks filling
    # the view a +6..+14, b - a <= +2 - they read as 'floor to the horizon' before this)
    return b >= 3.0 and a <= 4.0 and (b - a) >= 3.0 and grain >= 1.0   # stream frames are softer than stills


def floor_end_cm(frame, cam: CameraModel = None):
    """Median distance (cm) to where the floor ends straight ahead (inf: floor to the horizon;
    0 if the bottom of the picture isn't floor - a wall right in front)."""
    cam = cam or CameraModel()
    if not bottom_is_floor(frame, cam):
        return 0.0
    f = cam.f * cam.cam_h
    ds = [f / (r - cam.horizon) if r is not None and r > cam.horizon + 1 else float("inf")
          for r in floor_end_rows(frame, cam)]
    return float(np.median(ds))


def room_in_view(frame, maze_size_cm=35.0, cam: CameraModel = None, factor=1.2):
    """True when the floor ahead runs on well past the maze size: the camera is looking out of the
    maze. On 21 Dec photos: inside the maze <= 57 cm, looking out >= 105 cm (or to the horizon)."""
    return floor_end_cm(frame, cam) > factor * maze_size_cm
