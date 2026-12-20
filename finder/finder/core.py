"""The Finder: runs the chosen backends, re-scores with reference photos and colour hints,
merges duplicates, and optionally asks a vision LLM to confirm the best candidate."""
import cv2
import numpy as np

from . import colors as colormod
from .backends import BACKENDS
from .backends import llm as llm_backend
from .backends import reference as ref_backend
from .types import Detection, FindResult


def _load(img):
    if isinstance(img, np.ndarray):
        return img
    out = cv2.imread(str(img))
    if out is None:
        raise ValueError(f"cannot read image {img}")
    return out


def _iou(a, b):
    ax0, ay0, ax1, ay1 = a
    bx0, by0, bx1, by1 = b
    iw, ih = max(0, min(ax1, bx1) - max(ax0, bx0)), max(0, min(ay1, by1) - max(ay0, by0))
    inter = iw * ih
    union = (ax1 - ax0) * (ay1 - ay0) + (bx1 - bx0) * (by1 - by0) - inter
    return inter / union if union > 0 else 0.0


def _crop(img, box, margin=0.15):
    h, w = img.shape[:2]
    x0, y0, x1, y1 = box
    mx, my = int((x1 - x0) * margin), int((y1 - y0) * margin)
    return img[max(0, y0 - my):min(h, y1 + my), max(0, x0 - mx):min(w, x1 + mx)]


class Finder:
    def __init__(self, backends=None, min_confidence=0.25):
        """backends: names to use, e.g. ["yolo", "reference"]; None = every available local backend."""
        self.backends = backends
        self.min_confidence = min_confidence

    def _pick(self, references):
        if self.backends:
            return list(self.backends)
        names = []
        for name in ("yolo", "reference"):
            ok, _ = BACKENDS[name].available()
            if ok and (name != "reference" or references):
                names.append(name)
        if not names and llm_backend.available()[0]:
            names = ["llm"]                       # no local detector: let the LLM search directly
        return names

    def find(self, image, target, references=None, colors=None, verify=False):
        """Finds `target` (text) in `image` (path or BGR array).

        references: photos of the object (paths or arrays); colors: hint names like ["green", "blue"];
        verify: True to have the vision LLM confirm the best candidate (if one is configured).
        """
        img = _load(image)
        refs = [_load(r) for r in (references or [])]
        h, w = img.shape[:2]
        result = FindResult(target, False, None, image_size=(w, h))
        dets = []
        for name in self._pick(refs):
            try:
                dets += BACKENDS[name].detect(img, target, refs)
                result.backends_used.append(name)
            except Exception as e:  # a failing backend must not stop the others
                result.errors.append(f"{name}: {e}")
        if colors and not dets:                   # colour gate as a last-resort candidate source
            dets = [Detection(b, 0.2, "colors", target, "colour hint only")
                    for b in colormod.color_candidates(img, colors)]
            result.backends_used.append("colors")

        for d in dets:                            # re-score with what we know about the object
            crop = _crop(img, d.box, 0.0)
            notes = []
            if refs:
                sim = ref_backend.similarity(crop, refs)
                if sim is not None:
                    # detectors find the kind of object; the reference photos decide which one it is
                    d.confidence = 0.5 * d.confidence + 0.5 * sim
                    notes.append(f"colour match to reference {sim:.2f}")
            if colors:
                fr = colormod.color_fractions(crop, colors)
                missing = [c for c, f in fr.items() if f < 0.01]
                if missing:
                    # cheap cameras wash colours out, so a missing hint lowers the score but does not veto
                    d.confidence *= 0.6 if len(missing) == len(colors) else 0.85
                    notes.append("missing colours: " + ", ".join(missing))
            if d.source == "colors":
                # colour alone only says where to look; it never confirms a find by itself
                d.confidence = min(d.confidence, 0.9 * self.min_confidence)
                notes.append("colour-only candidate: needs a detector or LLM confirmation")
            if notes:
                d.notes = "; ".join(filter(None, [d.notes] + notes))

        dets.sort(key=lambda d: -d.confidence)
        merged = []
        for d in dets:                            # drop duplicates of a stronger box
            if all(_iou(d.box, m.box) < 0.5 for m in merged):
                merged.append(d)
        result.detections = merged
        result.best = merged[0] if merged else None

        if verify and result.best is not None:
            ok, why = llm_backend.available()
            if ok:
                try:
                    match, conf, reason = llm_backend.verify(_crop(img, result.best.box), target, refs)
                    result.llm_verdict = f"{'match' if match else 'no match'} ({conf:.2f}): {reason}"
                    result.best.confidence = (result.best.confidence + conf) / 2 if match else \
                        result.best.confidence * (1 - conf)
                except Exception as e:
                    result.errors.append(f"llm verify: {e}")
            else:
                result.errors.append(f"llm verify skipped: {why}")
        result.found = result.best is not None and result.best.confidence >= self.min_confidence
        return result


def annotate(image, result: FindResult):
    img = _load(image).copy()
    for i, d in enumerate(result.detections[:5]):
        best = i == 0 and result.found
        color = (0, 200, 0) if best else (0, 165, 255)
        x0, y0, x1, y1 = d.box
        cv2.rectangle(img, (x0, y0), (x1, y1), color, 3 if best else 1)
        cv2.putText(img, f"{d.source} {d.confidence:.2f}", (x0, max(18, y0 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    label = f"{result.target}: {'FOUND' if result.found else 'not found'}"
    cv2.putText(img, label, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 200, 0) if result.found else (0, 0, 255), 2)
    return img
