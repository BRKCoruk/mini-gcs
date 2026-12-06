from pathlib import Path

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
