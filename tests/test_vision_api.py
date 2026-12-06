from __future__ import annotations

from pathlib import Path

from fastapi.testclient import TestClient

from mini_gcs.server.app import create_app
from mini_gcs.tools.sample_video import generate_demo_video


def test_vision_endpoints_and_mjpeg_stream(tmp_path: Path) -> None:
    avi_path = generate_demo_video(tmp_path / "api_demo.avi", num_frames=12)
    app = create_app(logs_dir=tmp_path / "logs", allow_remote_tiles=False)

    with TestClient(app) as client:
        state_resp = client.get("/api/state")
        assert state_resp.status_code == 200
        body = state_resp.json()
        assert "vision" in body
        assert body["vision"]["active"] is False

        stream_inactive = client.get("/api/vision/stream")
        assert stream_inactive.status_code == 204

        missing_resp = client.post(
            "/api/vision/start",
            json={"source": str(tmp_path / "missing.avi"), "target_color": "red"},
        )
        assert missing_resp.status_code == 400
        assert missing_resp.json()["ok"] is False

        start_resp = client.post(
            "/api/vision/start",
            json={
                "source": str(avi_path),
                "target_color": "red",
                "loop_file": True,
                "pace_file": False,
            },
        )
        assert start_resp.status_code == 200
        assert start_resp.json()["ok"] is True

        with client.stream("GET", "/api/vision/stream") as stream:
            assert stream.status_code == 200
            assert "multipart/x-mixed-replace" in stream.headers["content-type"]
            collected = b""
            for chunk in stream.iter_bytes():
                collected += chunk
                if b"\xff\xd8\xff" in collected and b"--frame" in collected:
                    break
            assert b"--frame" in collected
            assert b"\xff\xd8\xff" in collected

        vision_state = client.get("/api/vision/state")
        assert vision_state.status_code == 200
        vdata = vision_state.json()
        assert vdata["active"] is True
        assert vdata["frame_count"] >= 1

        stop_resp = client.post("/api/vision/stop")
        assert stop_resp.status_code == 200
        assert stop_resp.json()["ok"] is True

        stopped_state = client.get("/api/vision/state").json()
        assert stopped_state["active"] is False
        assert stopped_state["target_locked"] is False
