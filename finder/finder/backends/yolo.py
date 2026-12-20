"""YOLO-World: open-vocabulary detection from a text prompt, run locally on CPU or GPU.

Model weights (default yolov8s-worldv2.pt, ~25 MB) are downloaded by Ultralytics on first use.
Set FINDER_YOLO_MODEL to use another (e.g. yolov8x-worldv2.pt on a GPU machine) and
FINDER_DEVICE to force a device ("cpu", "cuda", "cuda:0", "mps").
"""
import os

from ..types import Detection

_FINDER_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
# Weights live in the finder folder whatever the working directory (Ultralytics downloads them on first use).
MODEL_NAME = os.environ.get("FINDER_YOLO_MODEL", os.path.join(_FINDER_DIR, "yolov8s-worldv2.pt"))
_model = None
_classes = None


def _device():
    dev = os.environ.get("FINDER_DEVICE")
    if dev:
        return dev
    try:
        import torch
        if torch.cuda.is_available():
            return "cuda"
        if getattr(torch.backends, "mps", None) and torch.backends.mps.is_available():
            return "mps"
    except ImportError:
        pass
    return "cpu"


def available():
    try:
        import ultralytics  # noqa: F401
        return True, f"{MODEL_NAME} on {_device()}"
    except ImportError:
        return False, "pip install ultralytics"


def _load(classes):
    global _model, _classes
    if _model is None:
        from ultralytics import YOLOWorld
        _model = YOLOWorld(MODEL_NAME)
    if classes != _classes:
        _model.set_classes(classes)
        _classes = classes
    return _model


# Open-vocabulary detectors know common categories far better than names: YOLO-World does not
# know "Luigi" or "figurine", but it sees a figurine as a "person". So the target text is searched
# together with a general category, and identity is decided afterwards (reference photos, colour
# hints, vision LLM).
CATEGORY_WORDS = {
    "person": ("figur", "doll", "character", "action figure", "mario", "luigi", "lego man", "minifig", "person"),
    "car": ("car", "truck", "vehicle"),
    "teddy bear": ("teddy", "plush", "stuffed"),
    "ball": ("ball",),
}


def category_for(target):
    low = target.lower()
    for cat, words in CATEGORY_WORDS.items():
        if any(w in low for w in words):
            return cat
    return None


def prompts_for(target, category=None):
    t = target.strip()
    classes = [t]
    cat = category or category_for(t)
    if cat and cat not in classes:
        classes.append(cat)
    return classes


def detect(image_bgr, target, references=None, min_conf=0.05, imgsz=800, category=None):
    classes = prompts_for(target, category)
    model = _load(classes)
    res = model.predict(image_bgr, conf=min_conf, imgsz=imgsz, device=_device(), verbose=False)[0]
    dets = []
    for box, conf, cls in zip(res.boxes.xyxy.tolist(), res.boxes.conf.tolist(), res.boxes.cls.tolist()):
        x0, y0, x1, y1 = (int(round(v)) for v in box)
        label = classes[int(cls)]
        dets.append(Detection((x0, y0, x1, y1), float(conf), "yolo", label,
                              "" if label == target else f"matched the category '{label}'"))
    return dets
