import cv2
import fastapi
import numpy as np
import pymavlink

import mini_gcs


def test_package_and_dependencies_importable() -> None:
    assert mini_gcs.__version__ == "0.4.0"
    assert fastapi is not None
    assert pymavlink is not None
    assert cv2 is not None
    assert np is not None
