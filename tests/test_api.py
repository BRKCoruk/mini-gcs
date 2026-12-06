import csv
import http.client
import time
from pathlib import Path
from unittest.mock import patch

from fastapi.testclient import TestClient

from mini_gcs.server import create_app


def test_api_lifecycle_and_websocket_telemetry(tmp_path: Path) -> None:
    app = create_app(logs_dir=tmp_path, ws_interval_s=0.05)

    with TestClient(app) as client:
        # Initial state is disconnected
        initial = client.get("/api/state")
        assert initial.status_code == 200
        assert initial.json()["telemetry"]["connected"] is False

        # Commands while disconnected return HTTP 400
        rejected = client.post("/api/command", json={"action": "arm"})
        assert rejected.status_code == 400
        assert rejected.json()["ok"] is False

        # Connect to mock drone -> creates CSV flight log
        connected = client.post(
            "/api/connect",
            json={"backend": "mock", "endpoint": "mock://test"},
        )
        assert connected.status_code == 200
        assert connected.json()["ok"] is True

        csv_files = list(tmp_path.glob("mock_*.csv"))
        assert len(csv_files) == 1

        # Arm, takeoff, and land commands succeed
        for payload in (
            {"action": "arm"},
            {"action": "takeoff", "altitude_m": 12.0},
            {"action": "land"},
        ):
            resp = client.post("/api/command", json=payload)
            assert resp.status_code == 200
            assert resp.json()["ok"] is True

        # WebSocket streams telemetry frames
        with client.websocket_connect("/ws/telemetry") as ws:
            msg1 = ws.receive_json()
            msg2 = ws.receive_json()
            assert msg1["telemetry"]["connected"] is True
            assert msg2["telemetry"]["connected"] is True
            assert msg2["backend"] == "mock"

        # Disconnect resets connection state
        disc = client.post("/api/disconnect")
        assert disc.status_code == 200
        assert disc.json()["ok"] is True

        after = client.get("/api/state")
        assert after.status_code == 200
        assert after.json()["telemetry"]["connected"] is False


def test_web_dashboard_and_static_assets_served(tmp_path: Path) -> None:
    app = create_app(logs_dir=tmp_path)

    with TestClient(app) as client:
        home = client.get("/")
        assert home.status_code == 200
        assert "text/html" in home.headers["content-type"]
        assert "Mini GCS" in home.text

        js = client.get("/static/app.js")
        assert js.status_code == 200
        assert "WebSocket" in js.text

        css = client.get("/static/style.css")
        assert css.status_code == 200
        assert "#map" in css.text

        leaflet_js = client.get("/static/vendor/leaflet/leaflet.js")
        assert leaflet_js.status_code == 200

        leaflet_css = client.get("/static/vendor/leaflet/leaflet.css")
        assert leaflet_css.status_code == 200


def test_mission_api_upload_start_and_clear(tmp_path: Path) -> None:
    app = create_app(logs_dir=tmp_path)

    with TestClient(app) as client:
        assert client.post("/api/connect", json={"backend": "mock", "endpoint": "mock://wp"}).status_code == 200
        assert client.post("/api/command", json={"action": "arm"}).status_code == 200

        upload = client.post(
            "/api/mission/upload",
            json={
                "waypoints": [
                    {"lat": 40.1283, "lon": 32.9952, "alt_m": 12.0},
                    {"lat": 40.1285, "lon": 32.9955, "alt_m": 15.0},
                ],
                "rtl_on_complete": True,
            },
        )
        assert upload.status_code == 200
        assert upload.json()["ok"] is True

        start = client.post("/api/mission/start")
        assert start.status_code == 200
        assert start.json()["ok"] is True

        state = client.get("/api/state").json()
        assert state["telemetry"]["mode"] == "AUTO"
        assert state["telemetry"]["mission_total"] == 2
        assert state["rtl_on_complete"] is True
        assert len(state["mission"]) == 2

        clear = client.post("/api/mission/clear")
        assert clear.status_code == 200
        assert client.get("/api/state").json()["telemetry"]["mission_total"] == 0


def test_speed_command_api_validation_and_execution(tmp_path: Path) -> None:
    app = create_app(logs_dir=tmp_path)

    with TestClient(app) as client:
        assert client.post("/api/connect", json={"backend": "mock", "endpoint": "mock://spd"}).status_code == 200

        ok_resp = client.post("/api/command", json={"action": "set_speed", "speed_mps": 9.0})
        assert ok_resp.status_code == 200
        assert ok_resp.json()["ok"] is True

        bad_resp = client.post("/api/command", json={"action": "set_speed", "speed_mps": 50.0})
        assert bad_resp.status_code == 400
        assert bad_resp.json()["ok"] is False


def test_background_csv_logging_works_without_websocket(tmp_path: Path) -> None:
    app = create_app(logs_dir=tmp_path, log_interval_s=0.05)

    with TestClient(app) as client:
        assert client.post("/api/connect", json={"backend": "mock", "endpoint": "mock://bg"}).status_code == 200
        time.sleep(0.25)
        assert client.post("/api/disconnect").status_code == 200

    csv_files = list(tmp_path.glob("mock_*.csv"))
    assert len(csv_files) == 1
    with csv_files[0].open("r", encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) > 1


def test_tile_cache_serves_cached_tile_offline(tmp_path: Path) -> None:
    tile_dir = tmp_path / "tiles"
    sample_png = b"\x89PNG\r\n\x1a\nfake-tile-bytes"
    cached_file = tile_dir / "16" / "38775" / "24782.png"
    cached_file.parent.mkdir(parents=True, exist_ok=True)
    cached_file.write_bytes(sample_png)

    app = create_app(
        logs_dir=tmp_path / "logs",
        tile_cache_dir=tile_dir,
        allow_remote_tiles=False,
    )
    with TestClient(app) as client:
        hit = client.get("/api/tiles/16/38775/24782.png")
        assert hit.status_code == 200
        assert hit.content == sample_png

        miss = client.get("/api/tiles/16/38775/24783.png")
        assert miss.status_code == 204

        oob = client.get("/api/tiles/25/0/0.png")
        assert oob.status_code == 204


def test_tile_cache_handles_remote_fetch_errors_and_validates_png(tmp_path: Path) -> None:
    tile_dir = tmp_path / "tiles"
    app = create_app(
        logs_dir=tmp_path / "logs",
        tile_cache_dir=tile_dir,
        allow_remote_tiles=True,
    )

    class _FakeResp:
        def __init__(self, payload: bytes) -> None:
            self._payload = payload

        def read(self) -> bytes:
            return self._payload

        def __enter__(self) -> "_FakeResp":
            return self

        def __exit__(self, *_args: object) -> None:
            return None

    with TestClient(app) as client:
        # Non-PNG captive-portal HTML must return 204 and not be cached
        with patch("urllib.request.urlopen", return_value=_FakeResp(b"<html>login</html>")):
            bad = client.get("/api/tiles/16/38775/24780.png")
            assert bad.status_code == 204
            assert not (tile_dir / "16" / "38775" / "24780.png").exists()

        # IncompleteRead HTTPException must degrade cleanly to 204
        with patch("urllib.request.urlopen", side_effect=http.client.IncompleteRead(b"part")):
            err = client.get("/api/tiles/16/38775/24781.png")
            assert err.status_code == 204

        # Valid PNG is cached and returned as 200
        valid_png = b"\x89PNG\r\n\x1a\nvalid-tile"
        with patch("urllib.request.urlopen", return_value=_FakeResp(valid_png)):
            ok = client.get("/api/tiles/16/38775/24782.png")
            assert ok.status_code == 200
            assert ok.content == valid_png
            assert (tile_dir / "16" / "38775" / "24782.png").read_bytes() == valid_png





