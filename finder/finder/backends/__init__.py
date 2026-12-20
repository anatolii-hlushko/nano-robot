"""Detector backends. Each one exposes `available() -> (bool, reason)` and
`detect(image_bgr, target, references) -> list[Detection]`."""
from . import llm, reference, yolo

BACKENDS = {"yolo": yolo, "reference": reference, "llm": llm}


def status():
    out = {}
    for name, mod in BACKENDS.items():
        ok, why = mod.available()
        out[name] = {"available": ok, "detail": why}
    return out
