import fastapi
import pymavlink

import mini_gcs


def test_package_and_dependencies_importable() -> None:
    assert mini_gcs.__version__ == "0.2.0"
    assert fastapi is not None
    assert pymavlink is not None
