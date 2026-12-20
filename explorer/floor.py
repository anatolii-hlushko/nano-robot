"""Floor segmentation and a 'camera lidar' range scan.

The floor is low-saturation wood; the maze blocks are saturated plastic. A colour model of the
floor (mean and covariance in Lab) is fitted from a patch known to be floor, and every pixel is
classified by Mahalanobis distance. The lowest non-floor pixel in each column is the foot of a
wall, and its row gives the distance through the camera model.
"""
import math

import cv2
import numpy as np

from geometry import CameraModel


class FloorModel:
    def __init__(self, thresh=3.5, edge_thresh=18.0):
        self.thresh = thresh
        self.edge_thresh = edge_thresh   # vertical-gradient strength that marks a wall/floor boundary
        self.mean = None
        self.icov = None

    def fit(self, frame, rect=None):
        """rect = (x0, y0, x1, y1) of a floor patch; default: just above the bottom edge, centre."""
        h, w = frame.shape[:2]
        x0, y0, x1, y1 = rect or (int(w * 0.35), int(h * 0.85), int(w * 0.65), int(h * 0.98))
        lab = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(np.float64)
        self.mean = lab.mean(axis=0)
        cov = np.cov(lab.T) + np.diag([9.0, 1.0, 1.0])  # tight: unsure pixels count as wall (conservative)
        self.icov = np.linalg.inv(cov)
        return self

    def mask(self, frame, horizon=None):
        """Boolean floor mask (True = floor). Rows above the horizon are never floor."""
        small = cv2.resize(frame, (frame.shape[1] // 2, frame.shape[0] // 2), interpolation=cv2.INTER_AREA)
        small = cv2.GaussianBlur(small, (5, 5), 0)
        lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(np.float64) - self.mean
        d2 = np.einsum("ij,jk,ik->i", lab, self.icov, lab).reshape(small.shape[:2])
        m = (d2 < self.thresh ** 2).astype(np.uint8)
        # Second cue: a strong, mostly horizontal edge (the foot of a wall, a block seam). Wood grain is
        # fine and low-contrast after blurring, so it stays below the threshold.
        gray = cv2.GaussianBlur(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), (5, 5), 0).astype(np.float32)
        gy = np.abs(cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3))
        gx = np.abs(cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3))
        edge = ((gy > self.edge_thresh) & (gy > gx)).astype(np.uint8)
        edge = cv2.dilate(edge, np.ones((5, 3), np.uint8))
        m[edge > 0] = 0
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        m = cv2.resize(m, (frame.shape[1], frame.shape[0]), interpolation=cv2.INTER_NEAREST).astype(bool)
        if horizon is not None:
            m[: int(horizon) + 2] = False
        return m


def range_scan(mask, cam: CameraModel, step=8, min_run=8, solid=0.75, max_range=60.0):
    """Returns a list of (bearing_deg, range_cm, hit) for columns every `step` px.

    bearing is clockwise from straight ahead; range is the horizontal distance to the wall foot.
    hit=False means floor was visible up to the horizon band (free beyond max_range or unknown).
    range 0 with hit=True means the wall is closer than the bottom edge of the image (< ~8 cm).

    A wall is solid from its foot up to the horizon (the blocks are taller than the camera), so a
    candidate foot only counts if at least `solid` of the column between it and the horizon is
    non-floor. That rejects small blobs of misclassified floor.
    """
    h, w = mask.shape
    top = int(cam.horizon) + 3
    scan = []
    for u in range(step // 2, w, step):
        col = mask[top:, u][::-1]          # from the bottom row upward
        foot = None
        run = 0
        for i, is_floor in enumerate(col):
            run = 0 if is_floor else run + 1
            if run >= min_run:
                start = i - min_run + 1
                above = col[start:]
                if above.size and (1.0 - above.mean()) >= solid:
                    foot = h - 1 - start
                    break
                run = 0
        bearing = math.degrees(math.atan2(u - cam.cx, cam.f))
        if foot is None:
            scan.append((bearing, max_range, False))
            continue
        g = cam.ground_from_pixel(u, foot)
        if foot >= h - 2 or g is None:
            scan.append((bearing, 0.0, True))
            continue
        x, z = g
        scan.append((bearing, min(math.hypot(x, z), max_range), True))
    return scan


def draw_scan(frame, mask, scan, cam: CameraModel):
    out = frame.copy()
    tint = np.zeros_like(out)
    tint[mask] = (0, 180, 0)
    out = cv2.addWeighted(out, 1.0, tint, 0.35, 0)
    cv2.line(out, (0, int(cam.horizon)), (cam.width, int(cam.horizon)), (255, 255, 0), 1)
    for bearing, rng, hit in scan:
        if not hit or rng <= 0:
            continue
        a = math.radians(bearing)
        x, z = rng * math.sin(a), rng * math.cos(a)
        u, v = cam.pixel_from_ground(x, z)
        cv2.circle(out, (int(u), int(v)), 4, (0, 0, 255), -1)
    hits = [r for _, r, h in scan if h and r > 0]
    if hits:
        cv2.putText(out, f"nearest wall {min(hits):.1f} cm", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
    return out
