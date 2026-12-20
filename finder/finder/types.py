from dataclasses import asdict, dataclass, field
from typing import List, Optional, Tuple


@dataclass
class Detection:
    box: Tuple[int, int, int, int]      # x0, y0, x1, y1 in pixels
    confidence: float                   # 0..1, after any re-scoring
    source: str                         # backend that produced it
    label: str = ""
    notes: str = ""

    @property
    def center(self):
        x0, y0, x1, y1 = self.box
        return (x0 + x1) / 2, (y0 + y1) / 2


@dataclass
class FindResult:
    target: str
    found: bool
    best: Optional[Detection]
    detections: List[Detection] = field(default_factory=list)
    image_size: Tuple[int, int] = (0, 0)          # width, height
    backends_used: List[str] = field(default_factory=list)
    errors: List[str] = field(default_factory=list)
    llm_verdict: str = ""

    def to_dict(self):
        d = asdict(self)
        if self.best is not None:
            w, h = self.image_size
            cx, cy = self.best.center
            # bearing hint for robots: -1 = left edge, 0 = centre, +1 = right edge
            d["best_horizontal_position"] = round((cx - w / 2) / (w / 2), 3) if w else None
        return d
