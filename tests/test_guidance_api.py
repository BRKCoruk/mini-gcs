from __future__ import annotations

import time
from pathlib import Path

from fastapi.testclient import TestClient

from mini_gcs.core.adapter import DroneAdapter
from mini_gcs.core.models import CommandResult, TelemetryState, Waypoint
from mini_gcs.server.app import create_app
from mini_gcs.tools.sample_video import generate_demo_video


class _StubFlightAdapter(DroneAdapter):
    def __init__(self) -> None:
        self.telemetry = TelemetryState(
            connected=True,
            armed=True,
            mode="GUIDED",
            alt_rel_m=12.0,
            battery_pct=92.0,
        )
        self.velocity_calls: list[tuple[float, float, float, float]] = []

    def connect(self, endpoint: str) -> CommandResult:
        return CommandResult(True, "connect", endpoint)

    def disconnect(self) -> CommandResult:
        return CommandResult(True, "disconnect", "ok")

    def get_telemetry(self) -> TelemetryState:
        return self.telemetry

    def arm(self) -> CommandResult:
        return CommandResult(True, "arm", "ok")

    def disarm(self) -> CommandResult:
        return CommandResult(True, "disarm", "ok")

    def takeoff(self, altitude_m: float) -> CommandResult:
        return CommandResult(True, "takeoff", "ok")

    def land(self) -> CommandResult:
        self.telemetry.mode = "LAND"
        return CommandResult(True, "land", "ok")

    def rtl(self) -> CommandResult:
        self.telemetry.mode = "RTL"
        return CommandResult(True, "rtl", "ok")

    def set_speed(self, speed_mps: float) -> CommandResult:
        return CommandResult(True, "set_speed", "ok")

    def set_mode(self, mode: str) -> CommandResult:
        self.telemetry.mode = mode.strip().upper()
        return CommandResult(True, "set_mode", "ok")

    def upload_mission(self, waypoints: list[Waypoint], *, rtl_on_complete: bool = False) -> CommandResult:
        return CommandResult(True, "upload_mission", "ok")

    def start_mission(self) -> CommandResult:
        return CommandResult(True, "start_mission", "ok")

    def clear_mission(self) -> CommandResult:
        return CommandResult(True, "clear_mission", "ok")

    def send_velocity_body(self, vx_mps: float, vy_mps: float, vz_mps: float, yaw_rate_dps: float) -> CommandResult:
        self.velocity_calls.append((vx_mps, vy_mps, vz_mps, yaw_rate_dps))
        return CommandResult(True, "send_velocity_body", "ok")


def test_guidance_api_endpoints_and_interlock_rejection(tmp_path: Path) -> None:
    app = create_app(logs_dir=tmp_path / "logs", allow_remote_tiles=False)

    with TestClient(app) as client:
        state_resp = client.get("/api/state")
        assert state_resp.status_code == 200
        body = state_resp.json()
        assert "guidance" in body
        assert body["guidance"]["active"] is False
        assert body["guidance"]["status"] == "IDLE"

        guidance_resp = client.get("/api/guidance/state")
        assert guidance_resp.status_code == 200
        assert guidance_resp.json()["active"] is False

        # Start rejected cleanly when drone/vision preconditions are not met
        start_bad = client.post("/api/guidance/start", json={"camera_mount": "forward"})
        assert start_bad.status_code == 400
        assert start_bad.json()["ok"] is False

        # Invalid safety limit rejected cleanly
        start_invalid = client.post(
            "/api/guidance/start",
            json={"camera_mount": "forward", "max_vx_mps": -2.0},
        )
        assert start_invalid.status_code == 400
        assert start_invalid.json()["ok"] is False

        stop_resp = client.post("/api/guidance/stop")
        assert stop_resp.status_code == 200
        assert stop_resp.json()["ok"] is True


def test_guidance_api_positive_lifecycle_and_land_cutoff(tmp_path: Path) -> None:
    avi_path = generate_demo_video(tmp_path / "api_guidance.avi", num_frames=16)
    app = create_app(logs_dir=tmp_path / "logs", allow_remote_tiles=False)
    stub = _StubFlightAdapter()
    app.state.gcs_manager._adapter = stub

    with TestClient(app) as client:
        assert client.post(
            "/api/vision/start",
            json={"source": str(avi_path), "target_color": "red", "loop_file": True, "pace_file": False},
        ).status_code == 200

        time.sleep(0.15)
        ok_resp = client.post("/api/guidance/start", json={"camera_mount": "forward"})
        assert ok_resp.status_code == 200
        assert ok_resp.json()["ok"] is True

        time.sleep(0.25)
        assert client.get("/api/guidance/state").json()["active"] is True

        # Issuing LAND automatically stops guidance and sends final brake
        assert client.post("/api/command", json={"action": "land"}).status_code == 200
        g_after = client.get("/api/guidance/state").json()
        assert g_after["active"] is False
        assert g_after["status"] == "STOPPED"
        assert stub.velocity_calls[-1] == (0.0, 0.0, 0.0, 0.0)
        client.post("/api/vision/stop")
