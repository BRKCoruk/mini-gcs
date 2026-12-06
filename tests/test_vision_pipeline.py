from __future__ import annotations

import csv
import time
from pathlib import Path

from mini_gcs.tools.sample_video import generate_demo_video
from mini_gcs.vision import VisionPipeline


def _wait_until(predicate, timeout_s: float = 4.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def test_pipeline_record_replay_logs_csv_and_stops_cleanly(tmp_path: Path) -> None:
    avi_path = generate_demo_video(tmp_path / "clip.avi", num_frames=18)
    logs_dir = tmp_path / "logs"
    pipeline = VisionPipeline(logs_dir=logs_dir)

    res = pipeline.start(str(avi_path), "red", loop_file=False, pace_file=False)
    assert res.ok

    finished = _wait_until(lambda: not pipeline.get_state().active, timeout_s=5.0)
    assert finished, "Pipeline did not finish non-looping AVI clip in time"

    state = pipeline.get_state()
    assert state.frame_count == 18
    assert state.error is None
    assert state.target_locked is False
    assert state.detections == []
    assert state.latency_ms < 30.0

    csv_files = list(logs_dir.glob("vision_*.csv"))
    assert len(csv_files) == 1
    with csv_files[0].open("r", encoding="utf-8") as handle:
        rows = list(csv.reader(handle))
    assert rows[0][0] == "timestamp"
    assert len(rows) == 19  # header + 18 frames
    assert any(row[3] == "1" for row in rows[1:])


def test_pipeline_live_loop_produces_jpeg_and_stop_resets_state(tmp_path: Path) -> None:
    avi_path = generate_demo_video(tmp_path / "loop.avi", num_frames=12)
    pipeline = VisionPipeline(logs_dir=tmp_path / "logs")

    res = pipeline.start(str(avi_path), "red", loop_file=True, pace_file=False)
    assert res.ok
    try:
        locked = _wait_until(
            lambda: pipeline.get_state().target_locked and pipeline.get_latest_jpeg() is not None,
            timeout_s=3.0,
        )
        assert locked
        jpeg = pipeline.get_latest_jpeg()
        assert jpeg is not None and jpeg.startswith(b"\xff\xd8\xff")
    finally:
        stop_res = pipeline.stop()
        assert stop_res.ok

    stopped = pipeline.get_state()
    assert stopped.active is False
    assert stopped.target_locked is False
    assert stopped.detections == []
    assert pipeline.get_latest_jpeg() is None


def test_pipeline_failsafe_on_missing_file_and_bad_color(tmp_path: Path) -> None:
    pipeline = VisionPipeline(logs_dir=tmp_path / "logs")

    res_missing = pipeline.start(str(tmp_path / "does_not_exist.avi"), "red")
    assert not res_missing.ok
    state = pipeline.get_state()
    assert state.active is False
    assert state.target_locked is False
    assert state.error is not None

    avi_path = generate_demo_video(tmp_path / "valid.avi", num_frames=5)
    res_color = pipeline.start(str(avi_path), "magenta")
    assert not res_color.ok
    assert pipeline.get_state().active is False
    assert pipeline.get_state().error is not None


class _StaleCapture:
    def __init__(self) -> None:
        self.released = False

    def isOpened(self) -> bool:
        return True

    def read(self):
        return False, None

    def get(self, _prop: int) -> float:
        return 0.0

    def release(self) -> None:
        self.released = True


def test_pipeline_failsafe_on_stale_stream_timeout(tmp_path: Path) -> None:
    fake_cap = _StaleCapture()
    pipeline = VisionPipeline(
        logs_dir=tmp_path / "logs",
        stale_timeout_s=0.15,
        capture_factory=lambda _src: fake_cap,
    )

    res = pipeline.start("rtsp://example.invalid/live", "red")
    assert res.ok

    stopped = _wait_until(lambda: not pipeline.get_state().active, timeout_s=2.0)
    assert stopped
    state = pipeline.get_state()
    assert state.active is False
    assert state.target_locked is False
    assert state.detections == []
    assert state.error is not None and "zaman aşımı" in state.error.lower()
    assert fake_cap.released is True


def test_pipeline_invalid_restart_stops_previous_stream_cleanly(tmp_path: Path) -> None:
    avi_path = generate_demo_video(tmp_path / "running.avi", num_frames=10)
    pipeline = VisionPipeline(logs_dir=tmp_path / "logs")

    assert pipeline.start(str(avi_path), "red", loop_file=True, pace_file=False).ok
    assert _wait_until(lambda: pipeline.get_state().frame_count >= 1, timeout_s=2.0)

    bad_res = pipeline.start(str(avi_path), "invalid_color")
    assert not bad_res.ok
    time.sleep(0.05)
    after = pipeline.get_state()
    assert after.active is False
    assert after.target_locked is False
    assert after.error is not None
