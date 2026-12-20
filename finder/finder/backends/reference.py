"""Reference-photo matching (OpenCV only): finds a known object from one or more photos of it.

Two tools:
- `detect`: ORB feature matching + homography, for objects with enough texture or print.
- `similarity`: colour-histogram similarity of a crop to the references, used to re-score boxes
  from other backends (e.g. tells Luigi's green from Mario's red at a glance).
"""
import cv2
import numpy as np

from ..types import Detection

_orb = cv2.ORB_create(nfeatures=1500)
_matcher = cv2.BFMatcher(cv2.NORM_HAMMING)


def available():
    return True, "OpenCV ORB + colour histograms (needs reference photos)"


def _features(img):
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    return _orb.detectAndCompute(gray, None)


def detect(image_bgr, target, references=None, min_inliers=12):
    if not references:
        return []
    kp_s, des_s = _features(image_bgr)
    if des_s is None:
        return []
    dets = []
    for ref in references:
        kp_r, des_r = _features(ref)
        if des_r is None or len(kp_r) < min_inliers:
            continue
        pairs = _matcher.knnMatch(des_r, des_s, k=2)
        good = [m for m, *rest in pairs if rest and m.distance < 0.75 * rest[0].distance]
        if len(good) < min_inliers:
            continue
        src = np.float32([kp_r[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
        dst = np.float32([kp_s[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
        H, inl = cv2.findHomography(src, dst, cv2.RANSAC, 5.0)
        if H is None or inl is None or inl.sum() < min_inliers:
            continue
        h, w = ref.shape[:2]
        corners = cv2.perspectiveTransform(np.float32([[0, 0], [w, 0], [w, h], [0, h]]).reshape(-1, 1, 2), H)
        x0, y0 = corners.min(axis=0).ravel()
        x1, y1 = corners.max(axis=0).ravel()
        H_img, W_img = image_bgr.shape[:2]
        box = (int(max(0, x0)), int(max(0, y0)), int(min(W_img, x1)), int(min(H_img, y1)))
        if box[2] - box[0] < 8 or box[3] - box[1] < 8:
            continue
        conf = min(1.0, float(inl.sum()) / 60.0)
        dets.append(Detection(box, conf, "reference", target, f"{int(inl.sum())} matched features"))
    return dets


def _hist(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    # ignore dull pixels (floor, shadows): the object's identity is in its saturated colours
    mask = ((hsv[..., 1] > 60) & (hsv[..., 2] > 40)).astype(np.uint8)
    h = cv2.calcHist([hsv], [0, 1], mask, [30, 8], [0, 180, 0, 256])
    return cv2.normalize(h, h).flatten()


def similarity(crop_bgr, references):
    """0..1: how close the crop's saturated colours are to the best-matching reference."""
    if not references or crop_bgr.size == 0:
        return None
    hc = _hist(crop_bgr)
    best = 0.0
    for ref in references:
        best = max(best, float(cv2.compareHist(hc, _hist(ref), cv2.HISTCMP_CORREL)))
    return max(0.0, best)
