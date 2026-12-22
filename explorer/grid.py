"""Occupancy grid built from the camera range scan, with scan matching to correct drift.

World frame: x right, y forward at the start (cm); heading h in degrees, clockwise from +y.
Image/grid frame: row 0 at the top (largest y), column 0 at the left (smallest x).

Each cell holds a log-odds value: negative = free floor seen, positive = wall seen, 0 = unknown.
Every scan updates each cell at most once, so a long stay in one place doesn't over-count.
"""
import math

import cv2
import numpy as np

L_FREE, L_OCC, L_MIN, L_MAX = -0.4, 0.9, -4.0, 4.0


class OccupancyGrid:
    def __init__(self, size_cm=150.0, res_cm=0.5, origin=(0.0, 0.0)):
        self.res = res_cm
        self.n = int(round(size_cm / res_cm))
        self.x0 = origin[0] - size_cm / 2       # world x of the left edge
        self.y1 = origin[1] + size_cm / 2       # world y of the top edge
        self.logodds = np.zeros((self.n, self.n), np.float32)
        self.seen_from = np.zeros((self.n, self.n), np.uint8)   # count of distinct poses that saw the cell
        # 'Outside' evidence: in a block maze every corridor ends in a wall within camera range, so a
        # ray that sees floor all the way to the horizon is looking out through an opening.
        self.outside_hits = np.zeros((self.n, self.n), np.uint8)
        # Walls found by touch: the tank stopped against something it couldn't see (a wall end in the
        # camera's blind zone while rounding a corner). Scans never clear these.
        self.contacts = np.zeros((self.n, self.n), bool)
        # Floor the camera has seen free at some point, unlike the tank's own footprint area, which is
        # only assumed free (reversing onto assumed floor behind the tank bumped a wall, 21 Dec)
        self.cam_seen_free = np.zeros((self.n, self.n), bool)
        # 'A wall is somewhere along here': rays that saw a wall closer than the camera can see. Not
        # drawn as walls (that made a fake ring in corridors); the heading-aware planner just won't
        # drive into these cells while they are unknown.
        self.suspect = np.zeros((self.n, self.n), np.uint8)

    # --- coordinates -------------------------------------------------------------------------
    def cell(self, x, y):
        return (x - self.x0) / self.res, (self.y1 - y) / self.res      # (col, row), float

    def world(self, col, row):
        return self.x0 + col * self.res, self.y1 - row * self.res

    # --- updates -----------------------------------------------------------------------------
    def insert_scan(self, pose, scan, min_visible=7.5, free_limit=30.0, robot_radius=2.5, back_offset=2.5, open_beyond=35.0,
                    mark_outside=True):
        """pose: camera (x, y, h). scan: [(bearing_deg, range_cm, hit)] from floor.range_scan."""
        x, y, h = pose
        free = np.zeros_like(self.logodds, np.uint8)
        outside = np.zeros_like(self.logodds, np.uint8)
        occ = np.zeros_like(self.logodds, np.uint8)
        # How far the maze reaches in this view: the farthest maze-wall hit (maze walls are within
        # open_beyond; room objects are farther). Along a ray that looks out (floor to the horizon,
        # or only far objects), floor up to this extent is maze and beyond it is outside. Looking
        # down a corridor at its exit, the side walls run up to the exit, so 'outside' starts there.
        maze_hits = [r for b, r, hit in scan if hit and 0 < r <= open_beyond]
        extent = max(maze_hits) if maze_hits else min_visible
        for bearing, rng, hit in scan:
            a = math.radians(h + bearing)
            dx, dy = math.sin(a), math.cos(a)
            if hit and rng <= 0:
                # Wall closer than the camera can see (< ~7.5 cm): we don't know where, so the map
                # draws no wall (marking one at 7.5 cm drew a fake ring of walls in corridors). It
                # only notes 'a wall is somewhere along here' for the heading-aware planner.
                # Only straight ahead (the edge rays graze side walls and would box the tank in), and
                # only beyond the tank's front edge (~1 cm ahead of the camera).
                if abs(bearing) <= 10:
                    s0 = self.cell(x + dx * 1.3, y + dy * 1.3)
                    s1 = self.cell(x + dx * min_visible, y + dy * min_visible)
                    cv2.line(self.suspect, (int(s0[0]), int(s0[1])), (int(s1[0]), int(s1[1])), 1, 1)
                continue
            looks_out = not hit or rng > open_beyond
            far = min(free_limit, extent) if looks_out else rng
            if looks_out and mark_outside:
                end = open_beyond + 10.0 if not hit else min(rng, open_beyond + 10.0)
                o_from = extent + 2.0
                o0 = self.cell(x + dx * o_from, y + dy * o_from)
                o1 = self.cell(x + dx * end, y + dy * end)
                cv2.line(outside, (int(o0[0]), int(o0[1])), (int(o1[0]), int(o1[1])), 1, 1)
            start = min_visible / max(0.3, math.cos(math.radians(bearing)))
            if far > start:
                c0 = self.cell(x + dx * start, y + dy * start)
                c1 = self.cell(x + dx * (far - self.res), y + dy * (far - self.res))
                cv2.line(free, (int(c0[0]), int(c0[1])), (int(c1[0]), int(c1[1])), 1, 1)
            if hit:
                cc, cr = (int(v) for v in self.cell(x + dx * rng, y + dy * rng))
                if 0 <= cc < self.n and 0 <= cr < self.n:
                    occ[cr, cc] = 1                  # one cell: keeps walls thin, so corridors stay open
        # the tank's own footprint is free floor (the camera is ~back_offset cm ahead of its centre)
        hr = math.radians(h)
        cx, cy = self.cell(x - math.sin(hr) * back_offset, y - math.cos(hr) * back_offset)
        cam_free = free.copy()                   # floor the camera itself saw as free (not assumed)
        cv2.circle(free, (int(cx), int(cy)), int(robot_radius / self.res), 1, -1)
        free[occ > 0] = 0
        cam_free[occ > 0] = 0
        self.cam_seen_free[cam_free > 0] = True
        self.logodds[free > 0] += L_FREE
        self.logodds[occ > 0] += L_OCC
        np.clip(self.logodds, L_MIN, L_MAX, out=self.logodds)
        seen = (free > 0) | (occ > 0)
        self.seen_from[seen] = np.minimum(255, self.seen_from[seen].astype(np.int16) + 1).astype(np.uint8)
        self.outside_hits[outside > 0] = np.minimum(255, self.outside_hits[outside > 0].astype(np.int16) + 1).astype(np.uint8)

    # --- scan matching -----------------------------------------------------------------------
    def _likelihood_field(self, sigma_cm=1.0):
        occ = (self.logodds > 0.6).astype(np.uint8)
        if occ.sum() < 30:
            return None
        dist = cv2.distanceTransform(1 - occ, cv2.DIST_L2, 5) * self.res
        return np.exp(-(dist ** 2) / (2 * sigma_cm ** 2)).astype(np.float32)

    def _score(self, field, pose, hits):
        x, y, h = pose
        a = np.radians(h + hits[:, 0])
        px = x + np.sin(a) * hits[:, 1]
        py = y + np.cos(a) * hits[:, 1]
        cols = ((px - self.x0) / self.res).astype(int)
        rows = ((self.y1 - py) / self.res).astype(int)
        ok = (cols >= 0) & (cols < self.n) & (rows >= 0) & (rows < self.n)
        return float(field[rows[ok], cols[ok]].sum())

    def match(self, pose, scan, xy_cm=1.5, xy_step=0.5, th_deg=6.0, th_step=1.0, min_hits=12):
        """Searches near `pose` for the pose whose wall hits best fit the walls already in the map.

        Returns (corrected_pose, gain); gain is 0 when there's too little to match against.
        """
        hits = np.array([(b, r) for b, r, hit in scan if hit and r > 0], np.float32)
        field = self._likelihood_field()
        if field is None or len(hits) < min_hits:
            return pose, 0.0
        base = self._score(field, pose, hits)
        best, best_s = pose, base
        for dth in np.arange(-th_deg, th_deg + 1e-6, th_step):
            for dx in np.arange(-xy_cm, xy_cm + 1e-6, xy_step):
                for dy in np.arange(-xy_cm, xy_cm + 1e-6, xy_step):
                    cand = (pose[0] + dx, pose[1] + dy, (pose[2] + dth) % 360)
                    s = self._score(field, cand, hits)
                    if s > best_s:
                        best, best_s = cand, s
        # only accept a clear improvement, and only if the scan really fits somewhere
        if best_s <= 1.02 * base or best_s < 0.25 * len(hits):
            return pose, 0.0
        return best, best_s - base

    # --- queries -----------------------------------------------------------------------------
    def mark_outside_view(self, pose, from_cm=10.0, to_cm=60.0, half_deg=10.0, hits=3):
        """The camera sees the open room straight ahead (room_view): that direction, beyond the
        nearest few cm, is outside the maze. Enough hits at once to count (outside_mask)."""
        x, y, h = pose
        mark = np.zeros_like(self.outside_hits)
        for b in np.arange(-half_deg, half_deg + 0.1, 2.5):
            a = math.radians(h + b)
            p0 = self.cell(x + from_cm * math.sin(a), y + from_cm * math.cos(a))
            p1 = self.cell(x + to_cm * math.sin(a), y + to_cm * math.cos(a))
            cv2.line(mark, (int(p0[0]), int(p0[1])), (int(p1[0]), int(p1[1])), 1, 2)
        self.outside_hits[mark > 0] = np.minimum(255, self.outside_hits[mark > 0].astype(np.int16) + hits).astype(np.uint8)

    def outside_mask(self, min_hits=3):
        return self.outside_hits >= min_hits

    def free_mask(self):
        return (self.logodds < -0.6) & ~self.contacts

    def occupied_mask(self):
        return (self.logodds > 0.6) | self.contacts

    def mark_contact(self, x, y, h, dist_cm=2.3, half_deg=30.0):
        """Records a wall touched (not seen) ahead of pose (x, y, h): an arc dist_cm ahead."""
        for d in (dist_cm, dist_cm + 0.5):
            for b in np.arange(-half_deg, half_deg + 0.1, 5.0):
                a = math.radians(h + b)
                c, r = (int(round(v)) for v in self.cell(x + d * math.sin(a), y + d * math.cos(a)))
                if 0 <= c < self.n and 0 <= r < self.n:
                    self.contacts[r, c] = True

    def frontiers(self, min_size=6):
        """Free cells next to unknown ones, grouped; returns a list of (x, y, size) in world cm."""
        free = self.free_mask().astype(np.uint8)
        unknown = (np.abs(self.logodds) <= 0.6).astype(np.uint8)
        edge = free & cv2.dilate(unknown, np.ones((3, 3), np.uint8))
        n, labels, stats, cents = cv2.connectedComponentsWithStats(edge, connectivity=8)
        out = []
        for i in range(1, n):
            if stats[i, cv2.CC_STAT_AREA] >= min_size:
                out.append((*self.world(cents[i][0], cents[i][1]), int(stats[i, cv2.CC_STAT_AREA])))
        return out

    # --- output ------------------------------------------------------------------------------
    def render(self, route=None, pose=None, frontiers=None, crop=True, scale=4, detections=None):
        img = np.full((self.n, self.n, 3), 140, np.uint8)            # unknown: grey
        img[self.free_mask()] = (245, 245, 245)                       # free: white
        img[self.outside_mask()] = (240, 215, 170)                    # outside the maze: light blue
        img[self.occupied_mask()] = (40, 40, 40)                      # wall: black
        img = cv2.resize(img, (self.n * scale, self.n * scale), interpolation=cv2.INTER_NEAREST)
        to_px = lambda x, y: tuple(int(v * scale) for v in self.cell(x, y))  # noqa: E731
        if frontiers:
            for fx, fy, size in frontiers:
                cv2.circle(img, to_px(fx, fy), 6, (0, 140, 255), 2)
        if route and len(route) > 1:
            pts = np.array([to_px(x, y) for x, y, _ in route], np.int32)
            cv2.polylines(img, [pts], False, (230, 120, 30), 2)
        for d in detections or []:
            cv2.drawMarker(img, to_px(d[0], d[1]), (0, 180, 0), cv2.MARKER_STAR, 22, 3)
        if pose:
            x, y, h = pose
            p = to_px(x, y)
            q = to_px(x + 4 * math.sin(math.radians(h)), y + 4 * math.cos(math.radians(h)))
            cv2.arrowedLine(img, p, q, (0, 0, 220), 3, tipLength=0.4)
        if crop:
            seen = np.argwhere(np.abs(self.logodds) > 0.6)
            if len(seen):
                (r0, c0), (r1, c1) = seen.min(0), seen.max(0)
                pad = int(8 / self.res)
                r0, c0 = max(0, r0 - pad) * scale, max(0, c0 - pad) * scale
                r1, c1 = min(self.n, r1 + pad) * scale, min(self.n, c1 + pad) * scale
                img = img[r0:r1, c0:c1]
        return img
