"""Target detection abstractions and HSV color-based target detector."""

from __future__ import annotations

from abc import ABC, abstractmethod

import cv2
import numpy as np

from mini_gcs.vision.models import BoundingBox, TargetDetection

COLOR_HSV_RANGES: dict[str, list[tuple[tuple[int, int, int], tuple[int, int, int]]]] = {
    "red": [((0, 100, 80), (10, 255, 255)), ((170, 100, 80), (179, 255, 255))],
    "blue": [((100, 100, 80), (130, 255, 255))],
    "green": [((38, 80, 60), (85, 255, 255))],
    "yellow": [((20, 100, 80), (35, 255, 255))],
}

SUPPORTED_COLORS: tuple[str, ...] = tuple(COLOR_HSV_RANGES.keys())


class TargetDetector(ABC):
    """Abstract base class for pluggable frame-level target detectors."""

    @abstractmethod
    def detect(self, frame: np.ndarray) -> list[TargetDetection]:
        """Detect candidate targets in a BGR image frame."""


class ColorTargetDetector(TargetDetector):
    """Dual-range HSV color detector with morphological noise filtering."""

    def __init__(
        self,
        *,
        target_color: str = "red",
        min_area: int = 400,
        kernel_size: int = 5,
        max_detections: int = 5,
    ) -> None:
        normalized = target_color.strip().lower()
        if normalized not in COLOR_HSV_RANGES:
            supported = ", ".join(SUPPORTED_COLORS)
            raise ValueError(f"Desteklenmeyen hedef rengi '{target_color}'. Seçenekler: {supported}")
        if min_area < 1:
            raise ValueError("min_area 1 veya daha büyük olmalıdır")
        if kernel_size < 1:
            raise ValueError("kernel_size 1 veya daha büyük olmalıdır")
        if max_detections < 1:
            raise ValueError("max_detections 1 veya daha büyük olmalıdır")

        self.target_color = normalized
        self.min_area = min_area
        self.max_detections = max_detections
        self._ranges = [
            (np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8))
            for lo, hi in COLOR_HSV_RANGES[normalized]
        ]
        self._kernel = np.ones((kernel_size, kernel_size), np.uint8)

    def detect(self, frame: np.ndarray) -> list[TargetDetection]:
        """Return sorted TargetDetection items for the configured color."""
        if (
            frame is None
            or not isinstance(frame, np.ndarray)
            or frame.ndim != 3
            or frame.shape[0] <= 0
            or frame.shape[1] <= 0
            or frame.shape[2] != 3
            or frame.dtype != np.uint8
        ):
            return []

        height, width = frame.shape[:2]
        frame_area = float(width * height)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        mask = np.zeros((height, width), dtype=np.uint8)
        for lo, hi in self._ranges:
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lo, hi))

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        detections: list[TargetDetection] = []
        half_w = width / 2.0
        half_h = height / 2.0

        for contour in contours:
            area = float(cv2.contourArea(contour))
            if area < self.min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(contour)
            if bw <= 0 or bh <= 0:
                continue

            cx = x + bw / 2.0
            cy = y + bh / 2.0
            offset_x = max(-1.0, min(1.0, (cx - half_w) / half_w))
            offset_y = max(-1.0, min(1.0, (cy - half_h) / half_h))
            area_ratio = area / frame_area
            box_fill = min(1.0, area / float(bw * bh))
            confidence = min(1.0, 0.5 + 0.5 * box_fill)

            detections.append(
                TargetDetection(
                    label=self.target_color,
                    confidence=confidence,
                    bbox=BoundingBox(x=x, y=y, width=bw, height=bh),
                    offset_x=offset_x,
                    offset_y=offset_y,
                    area_ratio=area_ratio,
                )
            )

        detections.sort(key=lambda item: item.area_ratio, reverse=True)
        return detections[: self.max_detections]
