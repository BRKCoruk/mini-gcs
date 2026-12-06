from __future__ import annotations

import csv
import time
from pathlib import Path

from fastapi.testclient import TestClient

from mini_gcs.core.adapter import DroneAdapter
from mini_gcs.core.models import CommandResult, TelemetryState, Waypoint
from mini_gcs.server.app import create_app
from mini_gcs.tools.sample_video import generate_demo_video


class _CockpitStubAdapter(DroneAdapter):
    def __init__(self) -> None:
        self.telemetry = TelemetryState(
            connected=True,
            armed=True,
            mode="GUIDED",
            alt_rel_m=10.0,
            battery_pct=90.0,
            roll_deg=5.2,
            pitch_deg=-3.4,
            climb_rate_mps=1.2,
        )
        self.modes_requested: list[str] = []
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
        normalized = mode.strip().upper()
        self.modes_requested.append(normalized)
        self.telemetry.mode = normalized
        return CommandResult(True, "set_mode", f"Mode {normalized}")

    def upload_mission(self, waypoints: list[Waypoint], *, rtl_on_complete: bool = False) -> CommandResult:
        return CommandResult(True, "upload_mission", "ok")

    def start_mission(self) -> CommandResult:
        return CommandResult(True, "start_mission", "ok")

    def clear_mission(self) -> CommandResult:
        return CommandResult(True, "clear_mission", "ok")

    def send_velocity_body(self, vx_mps: float, vy_mps: float, vz_mps: float, yaw_rate_dps: float) -> CommandResult:
        self.velocity_calls.append((vx_mps, vy_mps, vz_mps, yaw_rate_dps))
        return CommandResult(True, "send_velocity_body", "ok")


def test_flight_logs_list_read_legacy_compat_and_path_security(tmp_path: Path) -> None:
    logs_dir = tmp_path / "logs"
    logs_dir.mkdir(parents=True, exist_ok=True)

    # Valid modern flight CSV + legacy v0.2 CSV without roll/pitch/climb columns
    (logs_dir / "flight_20261206_120000.csv").write_text(
        "timestamp_utc,connected,armed,mode,lat,lon,alt_rel_m,groundspeed_mps,heading_deg,roll_deg,pitch_deg,climb_rate_mps,battery_pct,voltage_v,gps_satellites,mission_current,mission_total,status_text\n"
        "2026-12-06T12:00:00Z,True,True,GUIDED,40.1281,32.9951,12.5,5.0,90.0,6.5,-2.1,1.4,88.0,16.1,12,0,0,\n",
        encoding="utf-8",
    )
    (logs_dir / "mock_20261206_110000.csv").write_text(
        "timestamp_utc,connected,armed,mode,lat,lon,alt_rel_m,groundspeed_mps,heading_deg,battery_pct,voltage_v,gps_satellites,mission_current,mission_total,status_text\n"
        "2026-12-06T11:00:00Z,True,True,AUTO,40.1282,32.9952,15.0,6.0,180.0,95.0,16.4,10,1,2,\n",
        encoding="utf-8",
    )
    # Non-flight CSVs and corrupt UTF-8/inf files
    (logs_dir / "vision_20261206.csv").write_text("timestamp,frame_count\n", encoding="utf-8")
    (logs_dir / "guidance_20261206.csv").write_text("timestamp,status\n", encoding="utf-8")
    (logs_dir / "flight_corrupt.csv").write_bytes(b"\xff\xfe\x00bad")
    (logs_dir / "flight_inf.csv").write_text(
        "timestamp_utc,mode,gps_satellites,alt_rel_m\n2026-12-06T12:00:00Z,GUIDED,inf,nan\n",
        encoding="utf-8",
    )
    (tmp_path / "secret.csv").write_text("secret\n", encoding="utf-8")

    app = create_app(logs_dir=logs_dir, allow_remote_tiles=False)
    with TestClient(app) as client:
        listed = client.get("/api/logs")
        assert listed.status_code == 200
        names = [item["name"] for item in listed.json()["logs"]]
        assert "flight_20261206_120000.csv" in names
        assert "mock_20261206_110000.csv" in names
        assert "vision_20261206.csv" not in names
        assert "guidance_20261206.csv" not in names

        modern = client.get("/api/logs/flight_20261206_120000.csv")
        assert modern.status_code == 200
        s0 = modern.json()["samples"][0]
        assert s0["roll_deg"] == 6.5
        assert s0["pitch_deg"] == -2.1
        assert s0["climb_rate_mps"] == 1.4

        legacy = client.get("/api/logs/mock_20261206_110000.csv")
        assert legacy.status_code == 200
        l0 = legacy.json()["samples"][0]
        assert l0["alt_rel_m"] == 15.0
        assert l0["roll_deg"] == 0.0

        # Invalid / path-traversal / non-flight / missing checks
        assert client.get("/api/logs/vision_20261206.csv").status_code == 400
        assert client.get("/api/logs/..secret.csv").status_code == 400
        assert client.get("/api/logs/%2e%2e%2fsecret.csv").status_code in (400, 404)
        assert client.get("/api/logs/flight_%5c..%5csecret.csv").status_code == 400
        assert client.get("/api/logs/flight_missing.csv").status_code == 404
        assert client.get("/api/logs/flight_corrupt.csv").status_code == 400
        inf_resp = client.get("/api/logs/flight_inf.csv")
        assert inf_resp.status_code == 200
        assert inf_resp.json()["samples"][0]["gps_satellites"] == 0
        assert inf_resp.json()["samples"][0]["alt_rel_m"] == 0.0


def test_cockpit_downsampling_and_set_mode_guidance_cutoff(tmp_path: Path) -> None:
    logs_dir = tmp_path / "logs"
    logs_dir.mkdir(parents=True, exist_ok=True)
    big_log = logs_dir / "flight_big.csv"
    with big_log.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["timestamp_utc", "mode", "alt_rel_m"])
        for idx in range(2500):
            writer.writerow([f"2026-12-06T12:00:{idx:04d}Z", "GUIDED", float(idx)])

    avi_path = generate_demo_video(tmp_path / "cockpit.avi", num_frames=12)
    app = create_app(logs_dir=logs_dir, allow_remote_tiles=False)
    stub = _CockpitStubAdapter()
    app.state.gcs_manager._adapter = stub

    with TestClient(app) as client:
        big_resp = client.get("/api/logs/flight_big.csv")
        assert big_resp.status_code == 200
        payload = big_resp.json()
        assert payload["total_rows"] == 2500
        assert len(payload["samples"]) <= 2000
        assert payload["samples"][-1]["alt_rel_m"] == 2499.0

        assert client.post(
            "/api/vision/start",
            json={"source": str(avi_path), "target_color": "red", "loop_file": True, "pace_file": False},
        ).status_code == 200
        time.sleep(0.12)
        assert client.post("/api/guidance/start", json={"camera_mount": "forward"}).status_code == 200
        time.sleep(0.15)
        assert client.get("/api/guidance/state").json()["active"] is True

        # Switching mode away from GUIDED automatically cuts off active guidance
        mode_resp = client.post("/api/command", json={"action": "set_mode", "mode": "LOITER"})
        assert mode_resp.status_code == 200
        assert stub.modes_requested[-1] == "LOITER"
        g_state = client.get("/api/guidance/state").json()
        assert g_state["active"] is False
        assert g_state["status"] == "STOPPED"
        assert stub.velocity_calls[-1] == (0.0, 0.0, 0.0, 0.0)
        client.post("/api/vision/stop")
