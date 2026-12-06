"""Data models for Mini GCS computer vision and target tracking."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any


@dataclass(frozen=True)
class BoundingBox:
    """Pixel-space bounding rectangle of a detected target."""

    x: int
    y: int
    width: int
    height: int

    def center(self) -> tuple[float, float]:
        """Return the (cx, cy) center pixel coordinates."""
        return (self.x + self.width / 2.0, self.y + self.height / 2.0)

    def to_dict(self) -> dict[str, int]:
        return {
            "x": int(self.x),
            "y": int(self.y),
            "width": int(self.width),
            "height": int(self.height),
        }


@dataclass(frozen=True)
class TargetDetection:
    """Normalized target detection output independent of frame resolution.

    Normalized axis convention:
      - offset_x: -1.0 (left edge) -> 0.0 (center) -> +1.0 (right edge)
      - offset_y: -1.0 (top edge)  -> 0.0 (center) -> +1.0 (bottom edge)
    """

    label: str
    confidence: float
    bbox: BoundingBox
    offset_x: float
    offset_y: float
    area_ratio: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "label": self.label,
            "confidence": round(float(self.confidence), 3),
            "bbox": self.bbox.to_dict(),
            "offset_x": round(float(self.offset_x), 4),
            "offset_y": round(float(self.offset_y), 4),
            "area_ratio": round(float(self.area_ratio), 5),
        }


@dataclass
class VisionState:
    """Live runtime snapshot of the vision pipeline."""

    active: bool = False
    source: str = ""
    target_color: str = "red"
    frame_count: int = 0
    fps: float = 0.0
    latency_ms: float = 0.0
    target_locked: bool = False
    detections: list[TargetDetection] = field(default_factory=list)
    last_frame_ts: float | None = None
    error: str | None = None

    def to_dict(self) -> dict[str, Any]:
        serialized = [d.to_dict() for d in self.detections]
        return {
            "active": self.active,
            "source": self.source,
            "target_color": self.target_color,
            "frame_count": self.frame_count,
            "fps": round(float(self.fps), 1),
            "latency_ms": round(float(self.latency_ms), 2),
            "target_locked": self.target_locked,
            "primary_target": serialized[0] if serialized else None,
            "detections": serialized,
            "last_frame_ts": self.last_frame_ts,
            "error": self.error,
        }
