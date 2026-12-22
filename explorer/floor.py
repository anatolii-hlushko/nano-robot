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


DEFAULT_PATCH = (0.35, 0.85, 0.65, 0.98)   # floor just ahead of the tank, as fractions of the frame


class FloorModel:
    """Floor colour model: one to three Lab clusters (for two-tone, patterned or tiled floors).

    fit() learns it from a patch known to be floor; refit() blends in a new patch during a run so
    the model follows changing light. Anything not close to a floor cluster counts as wall
    (conservative: the explorer drives closer to resolve doubt).
    """

    def __init__(self, thresh=3.5, edge_thresh=18.0, max_clusters=3, tint=True, tint_thresh=6.0,
                 light_range=(-3.0, 55.0)):
        self.thresh = thresh
        # Tint cue: floor farther away catches more light (glare by day, lamp light by night) and was
        # read as wall ~14-20 cm out (21 Dec recordings). A pixel whose colour tint (Lab a/b) matches
        # the floor counts as floor even when its brightness differs by light_range.
        self.tint, self.tint_thresh, self.light_range = tint, tint_thresh, light_range
        self.min_tint_chroma = 8.0
        self.edge_thresh = edge_thresh   # vertical-gradient strength that marks a wall/floor boundary
        self.max_clusters = max_clusters
        self.clusters = []               # list of (mean, inverse covariance)

    @staticmethod
    def _patch(frame, rect):
        h, w = frame.shape[:2]
        fx0, fy0, fx1, fy1 = DEFAULT_PATCH
        x0, y0, x1, y1 = rect or (int(w * fx0), int(h * fy0), int(w * fx1), int(h * fy1))
        return cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(np.float32)

    def _fit_clusters(self, lab):
        """Picks the number of clusters: more only when the patch really holds distinct colours."""
        best = [lab]
        for k in range(2, self.max_clusters + 1):
            _, labels, centers = cv2.kmeans(lab, k, None, (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 20, 0.5),
                                            3, cv2.KMEANS_PP_CENTERS)
            labels = labels.ravel()
            parts = [lab[labels == i] for i in range(k)]
            if min(len(p) for p in parts) < 0.08 * len(lab):
                break                                   # a tiny cluster is noise, not a floor colour
            spread = np.sqrt(np.mean([p.var(axis=0).sum() for p in parts]))
            gap = min(np.linalg.norm(centers[i] - centers[j]) for i in range(k) for j in range(i + 1, k))
            if gap < 2.5 * spread:
                break                                   # clusters overlap: one colour is enough
            best = parts
        out = []
        for p in best:
            p = p.astype(np.float64)
            cov = np.cov(p.T) + np.diag([9.0, 1.0, 1.0])   # tight: unsure pixels count as wall
            out.append((p.mean(axis=0), np.linalg.inv(cov)))
        return out

    def fit(self, frame, rect=None):
        """rect = (x0, y0, x1, y1) of a floor patch; default: just above the bottom edge, centre."""
        self.clusters = self._fit_clusters(self._patch(frame, rect))
        return self

    def refit(self, frame, rect=None, weight=0.3):
        """Blends a fresh floor patch into the model (call when the patch is known to be floor)."""
        new = self._fit_clusters(self._patch(frame, rect))
        if not self.clusters:
            self.clusters = new
            return self
        merged = []
        for m_new, ic_new in new:
            # pair each new cluster with the nearest old one and move it toward the new colour
            i = int(np.argmin([np.linalg.norm(m - m_new) for m, _ in self.clusters]))
            m_old, ic_old = self.clusters[i]
            merged.append(((1 - weight) * m_old + weight * m_new, (1 - weight) * ic_old + weight * ic_new))
        self.clusters = merged
        return self

    @property
    def mean(self):           # kept for older callers: the main cluster's colour
        return self.clusters[0][0] if self.clusters else None

    def mask(self, frame, horizon=None):
        """Boolean floor mask (True = floor). Rows above the horizon are never floor."""
        small = cv2.resize(frame, (frame.shape[1] // 2, frame.shape[0] // 2), interpolation=cv2.INTER_AREA)
        small = cv2.GaussianBlur(small, (5, 5), 0)
        lab_all = cv2.cvtColor(small, cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(np.float64)
        d2 = np.full(lab_all.shape[0], np.inf)
        for mean, icov in self.clusters:
            lab = lab_all - mean
            d2 = np.minimum(d2, np.einsum("ij,jk,ik->i", lab, icov, lab))
        d2 = d2.reshape(small.shape[:2])
        m = (d2 < self.thresh ** 2)
        # the floor's own colour strength: with almost none (dim light), tint can't tell floor from
        # walls (old-maze night photos: chroma 2-5 vs 9-15 in the wide maze by day and night)
        chroma = max(float(np.hypot(mn[1] - 128, mn[2] - 128)) for mn, _ in self.clusters) if self.clusters else 0.0
        if self.tint and chroma >= self.min_tint_chroma:
            ok = np.zeros(lab_all.shape[0], bool)
            for mean, icov in self.clusters:
                cov = np.linalg.inv(icov)
                ab_icov = np.linalg.inv(cov[1:, 1:])
                d = lab_all[:, 1:] - mean[1:]
                t2 = np.einsum("ij,jk,ik->i", d, ab_icov, d)
                dl = lab_all[:, 0] - mean[0]
                ok |= (t2 < self.tint_thresh ** 2) & (dl > self.light_range[0]) & (dl < self.light_range[1])
            tint_ok = ok.reshape(small.shape[:2])
        else:
            tint_ok = None
        m = m.astype(np.uint8)
        # Second cue: a strong, mostly horizontal edge (the foot of a wall, a block seam). Wood grain is
        # fine and low-contrast after blurring, so it stays below the threshold.
        gray = cv2.GaussianBlur(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), (5, 5), 0).astype(np.float32)
        gy = np.abs(cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3))
        gx = np.abs(cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3))
        edge = ((gy > self.edge_thresh) & (gy > gx)).astype(np.uint8)
        edge = cv2.dilate(edge, np.ones((5, 3), np.uint8))
        m[edge > 0] = 0
        if tint_ok is not None:
            # tint-only pixels count only where they join the floor at the bottom of the picture
            # without crossing an edge: lamp-lit or faded walls can share the floor's tint, and the
            # wall's foot (a strong horizontal edge) stops the floor from spreading up into them
            both = ((m > 0) | tint_ok) & (edge == 0)
            n, lab = cv2.connectedComponents(both.astype(np.uint8), connectivity=4)
            seeds = np.unique(lab[int(lab.shape[0] * 0.85):][m[int(lab.shape[0] * 0.85):] > 0])
            keep = np.isin(lab, seeds[seeds > 0])
            m = (m > 0) | (keep & tint_ok)
            m = m.astype(np.uint8)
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
