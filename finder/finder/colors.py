"""Named colour ranges (HSV, OpenCV scale: H 0-179) and a fast colour gate.

The gate is optional. It finds regions holding the hinted colours, so the slower backends can
focus on them, and it can re-score detections whose crop lacks the expected colours.
"""
import cv2
import numpy as np

# (h_lo, h_hi, s_min, v_min); red wraps around 0, so it has two ranges.
NAMED = {
    "red":    [(0, 8, 120, 70), (172, 179, 120, 70)],
    "orange": [(9, 20, 130, 90)],
    "yellow": [(21, 33, 110, 90)],
    "lime":   [(34, 45, 110, 80)],
    "green":  [(46, 85, 45, 35)],
    "teal":   [(86, 100, 90, 50)],
    "blue":   [(101, 128, 45, 25)],
    "purple": [(129, 150, 60, 40)],
    "pink":   [(151, 171, 60, 90)],
    "white":  [(0, 179, 0, 200)],      # s_max handled below
    "black":  [(0, 179, 0, 0)],        # v_max handled below
}


def color_mask(img_bgr, name):
    hsv = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    if name == "white":
        return (s < 40) & (v > 200)
    if name == "black":
        return v < 40
    if name not in NAMED:
        raise ValueError(f"unknown colour {name!r}; known: {', '.join(NAMED)}")
    m = np.zeros(h.shape, bool)
    for lo, hi, smin, vmin in NAMED[name]:
        m |= (h >= lo) & (h <= hi) & (s >= smin) & (v >= vmin)
    return m


def color_fractions(img_bgr, names):
    total = img_bgr.shape[0] * img_bgr.shape[1]
    return {n: float(color_mask(img_bgr, n).sum()) / max(1, total) for n in names}


def color_candidates(img_bgr, names, min_area_frac=0.0005, max_boxes=8):
    """Boxes where all hinted colours occur close together (e.g. a green cap above blue overalls)."""
    h, w = img_bgr.shape[:2]
    masks = [color_mask(img_bgr, n).astype(np.uint8) for n in names]
    k = max(3, int(min(h, w) * 0.04)) | 1
    grown = [cv2.dilate(m, np.ones((k, k), np.uint8)) for m in masks]
    both = grown[0].copy()
    for g in grown[1:]:
        both &= g
    any_raw = np.zeros_like(masks[0])
    for m in masks:
        any_raw |= m
    region = cv2.dilate(both, np.ones((k, k), np.uint8)) & any_raw
    n, _, stats, _ = cv2.connectedComponentsWithStats(region)
    boxes = []
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        if area >= min_area_frac * h * w:
            boxes.append(((int(x), int(y), int(x + bw), int(y + bh)), int(area)))
    boxes.sort(key=lambda b: -b[1])
    return [b for b, _ in boxes[:max_boxes]]
