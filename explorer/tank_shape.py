"""The tank's footprint, measured from the 3D model built from the photos (cad/blender, body and
tracks only). Positions are in the tank frame: x forward, y left, cm, origin at the camera lens.

A skid-steer tank pivots about the middle of its tracks, 1.8 cm behind the lens. Turning in place
sweeps a circle of SWING_R = 3.24 cm, so in a 7 cm corridor a turn has room only when the tank is
within ~0.26 cm of the centre line: that is why live turns in corridors caught a wall and climbed.
"""
import math

FRONT = 0.96          # lens to front of the tracks
BACK = 4.57           # lens to back of the body
HALF_W = 1.60         # half the width over the tracks (model edited 21 Dec: 3.1 cm wide, max side 1.60)
PIVOT_BEHIND = (BACK - FRONT) / 2              # pivot is this far behind the lens (~1.8 cm)
HALF_L = (FRONT + BACK) / 2                    # half the length (~2.77 cm)
SWING_R = math.hypot(HALF_L, HALF_W)           # radius swept when turning in place (~3.24 cm)

# Scraping: the rubber tracks slide along a wall they brush, so a light side contact doesn't stop
# the tank; a head-on contact does (and live, a nose riding up is caught by the tilt check).
# The simulator lets the footprint press into a wall by this much; the planner uses a little less.
SIDE_SLACK = 0.35       # cm the sides may press into a wall (tracks sliding along it)
END_SLACK = 0.15        # cm the front/back may (bumpers flex; more than this is a stop)


def pivot(pose):
    """Pivot point (world) of a tank whose camera pose is (x, y, heading deg, clockwise from +y)."""
    x, y, h = pose
    a = math.radians(h)
    return x - PIVOT_BEHIND * math.sin(a), y - PIVOT_BEHIND * math.cos(a)


def corners(pose):
    """The footprint's 4 corners (world), for a camera pose."""
    px, py = pivot(pose)
    a = math.radians(pose[2])
    fx, fy = math.sin(a), math.cos(a)          # forward
    rx, ry = math.cos(a), -math.sin(a)         # right
    return [(px + fx * dl + rx * dw, py + fy * dl + ry * dw)
            for dl, dw in ((HALF_L, HALF_W), (HALF_L, -HALF_W), (-HALF_L, -HALF_W), (-HALF_L, HALF_W))]


def hits_segment(pose, seg, margin=0.0, side_margin=None):
    """True if the footprint (grown by margin; by side_margin at the sides if given, negative =
    shrunk) overlaps a wall segment (x0, y0, x1, y1)."""
    sm = margin if side_margin is None else side_margin
    px, py = pivot(pose)
    a = math.radians(pose[2])
    fx, fy = math.sin(a), math.cos(a)
    rx, ry = math.cos(a), -math.sin(a)
    x0, y0, x1, y1 = seg
    n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.25) + 1)
    for i in range(n):
        t = i / (n - 1)
        qx, qy = x0 + t * (x1 - x0) - px, y0 + t * (y1 - y0) - py
        if abs(qx * fx + qy * fy) <= HALF_L + margin and abs(qx * rx + qy * ry) <= HALF_W + sm:
            return True
    return False


def spin_motion(dh):
    """Camera motion (dX right, dZ forward, dh) in the robot frame for a turn in place of dh deg
    (clockwise). The tank pivots about the middle of its tracks, so the camera swings on a circle
    of PIVOT_BEHIND: treating it as turning about the camera put the pose off by up to 3.6 cm."""
    a = math.radians(dh)
    return PIVOT_BEHIND * math.sin(a), PIVOT_BEHIND * (math.cos(a) - 1.0), dh
