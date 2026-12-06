from __future__ import annotations

import cv2
import numpy as np
import pytest

from mini_gcs.vision import ColorTargetDetector


def _blank_frame(width: int = 640, height: int = 480) -> np.ndarray:
    return np.full((height, width, 3), (24, 28, 34), dtype=np.uint8)


def test_detector_normalized_offsets_match_target_quadrants() -> None:
    detector = ColorTargetDetector(target_color="red", min_area=400)

    top_left = _blank_frame()
    cv2.circle(top_left, (160, 120), 30, (20, 20, 235), -1)
    res_tl = detector.detect(top_left)
    assert len(res_tl) == 1
    assert res_tl[0].offset_x == pytest.approx(-0.5, abs=0.05)
    assert res_tl[0].offset_y == pytest.approx(-0.5, abs=0.05)
    assert res_tl[0].area_ratio > 0.005

    centered = _blank_frame()
    cv2.circle(centered, (320, 240), 30, (20, 20, 235), -1)
    res_c = detector.detect(centered)
    assert len(res_c) == 1
    assert abs(res_c[0].offset_x) < 0.05
    assert abs(res_c[0].offset_y) < 0.05

    bottom_right = _blank_frame()
    cv2.circle(bottom_right, (480, 360), 30, (20, 20, 235), -1)
    res_br = detector.detect(bottom_right)
    assert len(res_br) == 1
    assert res_br[0].offset_x == pytest.approx(0.5, abs=0.05)
    assert res_br[0].offset_y == pytest.approx(0.5, abs=0.05)


def test_detector_filters_noise_and_respects_selected_color() -> None:
    blue_detector = ColorTargetDetector(target_color="blue", min_area=400)

    frame = _blank_frame()
    # Large red distractor + small blue noise dots
    cv2.circle(frame, (200, 200), 35, (20, 20, 235), -1)
    cv2.circle(frame, (100, 100), 2, (235, 90, 20), -1)
    assert blue_detector.detect(frame) == []

    # Now add a real blue target
    cv2.circle(frame, (480, 240), 28, (235, 90, 20), -1)
    detections = blue_detector.detect(frame)
    assert len(detections) == 1
    assert detections[0].label == "blue"
    assert detections[0].offset_x > 0.3


def test_detector_sorts_largest_target_first() -> None:
    detector = ColorTargetDetector(target_color="red", min_area=300)
    frame = _blank_frame()
    cv2.circle(frame, (140, 240), 18, (20, 20, 235), -1)
    cv2.circle(frame, (460, 240), 40, (20, 20, 235), -1)

    detections = detector.detect(frame)
    assert len(detections) == 2
    assert detections[0].area_ratio > detections[1].area_ratio
    assert detections[0].offset_x > 0.2


def test_detector_rejects_invalid_color_and_handles_bad_frames() -> None:
    with pytest.raises(ValueError):
        ColorTargetDetector(target_color="purple")
    with pytest.raises(ValueError):
        ColorTargetDetector(target_color="red", max_detections=0)

    detector = ColorTargetDetector(target_color="green")
    assert detector.detect(_blank_frame()) == []
    assert detector.detect(np.zeros((10, 10), dtype=np.uint8)) == []
    assert detector.detect(np.zeros((10, 10, 4), dtype=np.uint8)) == []
    assert detector.detect(np.zeros((10, 10, 3), dtype=np.uint16)) == []
