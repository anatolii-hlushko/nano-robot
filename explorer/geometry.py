"""Camera model for the NanoTank: a level pinhole camera at a known height above a flat floor.

Coordinates: robot frame X = right, Z = forward (cm), origin at the camera.
World frame: x = right of the start pose, y = forward at the start, heading h in degrees,
clockwise positive from +y (so h = 90 faces +x).
"""
import math
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class CameraModel:
    width: int = 800
    height: int = 600
    f: float = 785.0          # px at 800x600 (OV2640, ~65 deg diagonal FOV)
    cam_h: float = 3.0        # camera height above the floor, cm
    horizon: float = 300.0    # image row of the horizon (camera is level)

    @property
    def cx(self):
        return self.width / 2

    def scaled(self, width, height):
        s = width / self.width
        return CameraModel(width, height, self.f * s, self.cam_h, self.horizon * height / self.height)

    def ground_from_pixel(self, u, v):
        """Floor point (X, Z) in cm seen at pixel (u, v); None above the horizon."""
        dv = v - self.horizon
        if dv <= 0.5:
            return None
        z = self.f * self.cam_h / dv
        return (u - self.cx) * z / self.f, z

    def pixel_from_ground(self, x, z):
        return self.cx + self.f * x / z, self.horizon + self.f * self.cam_h / z


class BirdsEye:
    """Inverse perspective mapping of the floor to a top-down image with a fixed scale."""

    def __init__(self, cam: CameraModel, x_max=12.0, z_min=8.0, z_max=24.0, px_per_cm=10.0):
        self.cam, self.x_max, self.z_min, self.z_max, self.s = cam, x_max, z_min, z_max, px_per_cm
        self.w = int(2 * x_max * px_per_cm)
        self.h = int((z_max - z_min) * px_per_cm)
        ground = [(-x_max, z_max), (x_max, z_max), (x_max, z_min), (-x_max, z_min)]
        src = np.float32([cam.pixel_from_ground(x, z) for x, z in ground])
        dst = np.float32([self.bird_from_ground(x, z) for x, z in ground])
        self.H = cv2.getPerspectiveTransform(src, dst)

    def bird_from_ground(self, x, z):
        return (x + self.x_max) * self.s, (self.z_max - z) * self.s

    def ground_from_bird(self, pts):
        pts = np.asarray(pts, np.float32).reshape(-1, 2)
        return np.stack([pts[:, 0] / self.s - self.x_max, self.z_max - pts[:, 1] / self.s], axis=1)

    def warp(self, img, interp=cv2.INTER_LINEAR):
        return cv2.warpPerspective(img, self.H, (self.w, self.h), flags=interp)


def near_limit_cm(tilt_deg=0.0, cam_h=3.0, f=785.0, half_rows=300.0):
    """Closest floor the camera sees (cm) when tilted tilt_deg downward: the bottom image row looks
    atan(half_rows / f) + tilt below level. Level: ~7.8 cm; 10 deg: ~5.0 cm; 15 deg: ~4.1 cm."""
    return cam_h / math.tan(math.atan(half_rows / f) + math.radians(tilt_deg))


def compose(pose, dX, dZ, dh):
    """Applies a motion (dX right, dZ forward, dh clockwise deg, in the robot frame) to a world pose."""
    x, y, h = pose
    r = math.radians(h)
    x += dX * math.cos(r) + dZ * math.sin(r)
    y += -dX * math.sin(r) + dZ * math.cos(r)
    return x, y, (h + dh) % 360
