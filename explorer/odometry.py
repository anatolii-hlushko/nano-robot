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


def view_offset(ref, cur, cam: CameraModel, work_width=200):
    """Where the start view's centre appears in the current frame: (angle_deg, score).
    angle > 0: the start view is still to the right, i.e. the turn (clockwise) hasn't reached it
    yet. score is the normalised correlation (1 = identical). Used to spot the start view coming
    back after a full spin, which is exactly 360 deg whatever the turn sensor says."""
    size = (work_width, int(cam.height * work_width / cam.width))
    sc = cam.scaled(*size)
    def prep(img):
        g = cv2.cvtColor(cv2.resize(img, size, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        g = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4)).apply(g)
        return cv2.GaussianBlur(g, (3, 3), 0).astype(np.float32)
    a, b = prep(ref), prep(cur)
    w = size[0]
    tpl = a[:, w // 4: 3 * w // 4]                       # centre half of the start view
    res = cv2.matchTemplate(b, tpl, cv2.TM_CCOEFF_NORMED)
    _, score, _, loc = cv2.minMaxLoc(res)
    dx = (loc[0] + tpl.shape[1] / 2) - sc.cx             # where the start view's centre is now
    return float(np.degrees(np.arctan(dx / sc.f))), float(score)


class RotationEstimator:
    """Yaw from the whole image, for turning in place.

    A pure rotation shifts every point by the same angle whatever its distance, so walls, blocks
    and the room all count, not just the floor (which the camera barely sees when turning in a
    narrow corridor). Each tracked feature gives an angle change atan((u - cx) / f); the median
    over many features is the camera's yaw change. The camera sits ~2.5 cm ahead of the turning
    centre, so very close walls add some parallax; the median keeps that small.
    """

    def __init__(self, cam: CameraModel, work_width=400, min_tracks=12):
        self.cam = cam.scaled(work_width, int(cam.height * work_width / cam.width))
        self.size = (self.cam.width, self.cam.height)
        self.min_tracks = min_tracks
        self.prev = None
        self.last = None
        self.quality = 0
        # correction learned by Driver.calibrate_turn (spin until the start view returns = 360 deg).
        # Live on 20 Dec the raw reading was ~30-40% too large.
        self.scale = 1.0
        self.pitch = 0.0              # last frame's pitch change (deg, + = nose up)

    def reset(self):
        self.prev = None

    def update(self, frame):
        """Returns the yaw change (deg, clockwise positive) since the previous frame, or None."""
        gray = cv2.cvtColor(cv2.resize(frame, self.size, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        gray = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4)).apply(gray)
        prev, self.prev = self.prev, gray
        self.last, self.quality, self.pitch = None, 0, 0.0
        if prev is None:
            return None
        pts = cv2.goodFeaturesToTrack(prev, maxCorners=300, qualityLevel=0.005, minDistance=6)
        if pts is None or len(pts) < self.min_tracks:
            return None
        nxt, st, _ = cv2.calcOpticalFlowPyrLK(prev, gray, pts, None, winSize=(25, 25), maxLevel=4)
        ok = st.reshape(-1) == 1
        if ok.sum() < self.min_tracks:
            return None
        u0 = pts.reshape(-1, 2)[ok][:, 0]
        u1 = nxt.reshape(-1, 2)[ok][:, 0]
        v0 = pts.reshape(-1, 2)[ok][:, 1]
        v1 = nxt.reshape(-1, 2)[ok][:, 1]
        # nose-up tilt (deg): the scene slides down when the camera pitches up (riding up a wall)
        self.pitch = float(np.degrees(np.median(np.arctan((v1 - self.cam.horizon) / self.cam.f)
                                                - np.arctan((v0 - self.cam.horizon) / self.cam.f))))
        cx, f = self.cam.cx, self.cam.f
        d = np.degrees(np.arctan((u1 - cx) / f) - np.arctan((u0 - cx) / f))
        med = float(np.median(d))
        spread = float(np.median(np.abs(d - med)))
        if spread > max(1.0, 0.3 * abs(med)):
            return None                                  # features disagree: blur or parallax, don't trust it
        self.quality = int(ok.sum())
        self.last = -med * self.scale                    # scene moves left when the camera turns right
        return self.last
