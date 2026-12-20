"""Floor-plane visual odometry.

The camera is level at a known height over a flat, textured floor, so the floor can be warped to
a metric top-down view (inverse perspective mapping). Floor features tracked between two top-down
views move by a 2-D rigid transform, which is the inverse of the camera's own motion. Scale comes
from the camera height, so a single camera is enough.
"""
import math

import cv2
import numpy as np

from geometry import BirdsEye, CameraModel, compose


class FloorOdometry:
    def __init__(self, cam: CameraModel, work_width=400, min_inliers=10):
        self.cam_full = cam
        self.work_w = work_width
        self.work_h = int(cam.height * work_width / cam.width)
        self.cam = cam.scaled(self.work_w, self.work_h)
        self.bird = BirdsEye(self.cam)
        self.min_inliers = min_inliers
        self.prev = None          # (top-down gray, top-down floor mask)
        self.pose = (0.0, 0.0, 0.0)
        self.last = None          # last per-frame motion (dX, dZ, dh) or None
        self.quality = 0          # inliers in the last match

    def reset(self, pose=(0.0, 0.0, 0.0)):
        self.prev, self.pose = None, pose

    def _topdown(self, frame, floor_mask=None):
        small = cv2.resize(frame, (self.work_w, self.work_h), interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        gray = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4)).apply(gray)   # lifts faint wood grain
        top = self.bird.warp(gray)
        if floor_mask is None:
            m = np.full(top.shape, 255, np.uint8)
        else:
            fm = cv2.resize(floor_mask.astype(np.uint8) * 255, (self.work_w, self.work_h),
                            interpolation=cv2.INTER_NEAREST)
            m = self.bird.warp(fm, cv2.INTER_NEAREST)
            m = cv2.erode(m, np.ones((7, 7), np.uint8))   # keep features away from wall edges
        return top, m

    def update(self, frame, floor_mask=None):
        """Feeds one frame. Returns the motion since the previous frame (dX, dZ, dh) or None."""
        top, m = self._topdown(frame, floor_mask)
        prev, self.prev = self.prev, (top, m)
        self.last, self.quality = None, 0
        if prev is None:
            return None
        p_top, p_m = prev
        pts = cv2.goodFeaturesToTrack(p_top, maxCorners=200, qualityLevel=0.01, minDistance=5, mask=p_m)
        if pts is None or len(pts) < self.min_inliers:
            return None
        nxt, st, _ = cv2.calcOpticalFlowPyrLK(p_top, top, pts, None, winSize=(21, 21), maxLevel=3)
        ok = st.reshape(-1) == 1
        if ok.sum() < self.min_inliers:
            return None
        a = self.bird.ground_from_bird(pts.reshape(-1, 2)[ok])    # (X, Z) cm, previous frame
        b = self.bird.ground_from_bird(nxt.reshape(-1, 2)[ok])    # same floor points, current frame
        M, inl = cv2.estimateAffinePartial2D(a, b, method=cv2.RANSAC, ransacReprojThreshold=0.15,
                                             maxIters=500, confidence=0.99)
        if M is None or inl is None or inl.sum() < self.min_inliers:
            return None
        self.quality = int(inl.sum())
        # Floor points move by p_cur = R p_prev + t. The camera moved by the inverse transform.
        R, t = M[:, :2], M[:, 2]
        sc = math.hypot(R[0, 0], R[1, 0])
        R = R / sc                                     # rigid: drop the tiny scale term
        Rm = R.T
        tm = -Rm @ t
        # (X right, Z forward) is a right-handed x/y plane, so a right (clockwise) turn is a negative angle.
        dh = -math.degrees(math.atan2(Rm[1, 0], Rm[0, 0]))
        dX, dZ = float(tm[0]), float(tm[1])
        self.last = (dX, dZ, dh)
        self.pose = compose(self.pose, dX, dZ, dh)
        return self.last
