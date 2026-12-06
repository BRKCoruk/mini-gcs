from __future__ import annotations

import asyncio
import csv
import http.client
import math
import os
import re
import tempfile
import threading
import urllib.request
from collections.abc import AsyncIterator, Callable
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Literal

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from mini_gcs.core import (
    ALLOWED_FLIGHT_MODES,
    CommandResult,
    DroneAdapter,
    FlightLogger,
    MavlinkDroneAdapter,
    MockDroneAdapter,
    TelemetryState,
    Waypoint,
)
from mini_gcs.guidance import GuidanceConfig, GuidanceEngine
from mini_gcs.vision import VisionPipeline


class ConnectRequest(BaseModel):
    backend: Literal["mock", "mavlink"] = "mock"
    endpoint: str = "mock://local"


class CommandRequest(BaseModel):
    action: Literal["arm", "disarm", "takeoff", "land", "rtl", "set_speed", "set_mode"]
    altitude_m: float = 10.0
    speed_mps: float = 6.0
    mode: str = "GUIDED"


_FLIGHT_LOG_NAME_RE = re.compile(r"^(?:mock|mavlink|flight)_[A-Za-z0-9._-]+\.csv$")


def _safe_float(raw: Any, default: float = 0.0) -> float:
    try:
        val = float(raw)
        return val if math.isfinite(val) else default
    except (TypeError, ValueError):
        return default


def _safe_int(raw: Any, default: int = 0) -> int:
    try:
        val = float(raw)
        return int(val) if math.isfinite(val) else default
    except (TypeError, ValueError, OverflowError):
        return default


def _safe_bool(raw: Any) -> bool:
    return str(raw).strip().lower() in {"1", "true", "yes"}


class WaypointPayload(BaseModel):
    lat: float
    lon: float
    alt_m: float = 10.0


class MissionUploadRequest(BaseModel):
    waypoints: list[WaypointPayload]
    rtl_on_complete: bool = False


class VisionStartRequest(BaseModel):
    source: str = "samples/demo_targets.avi"
    target_color: str = "red"
    loop_file: bool = True
    pace_file: bool = True


class GuidanceStartRequest(BaseModel):
    camera_mount: Literal["forward", "downward"] = "forward"
    max_vx_mps: float = 2.0
    max_vy_mps: float = 1.5
    max_vz_mps: float = 0.8
    max_yaw_rate_dps: float = 25.0
    target_lost_timeout_s: float = 3.0


class GCSManager:
    """Coordinates active drone adapter lifecycle, commands, and flight logging."""

    def __init__(
        self,
        logs_dir: Path | str = Path("logs"),
        log_interval_s: float = 0.2,
    ) -> None:
        self._lifecycle_lock = threading.RLock()
        self._lock = threading.Lock()
        self._adapter: DroneAdapter | None = None
        self._backend: str | None = None
        self._endpoint: str | None = None
        self._mission: list[Waypoint] = []
        self._rtl_on_complete = False
        self._logger = FlightLogger(logs_dir)
        self._log_interval_s = log_interval_s
        self._log_stop_event = threading.Event()
        self._log_thread: threading.Thread | None = None

    def connect(self, backend: Literal["mock", "mavlink"], endpoint: str) -> CommandResult:
        """Disconnect any active session, connect the requested backend, and start logging."""
        with self._lifecycle_lock:
            self.disconnect()

            adapter: DroneAdapter
            if backend == "mock":
                adapter = MockDroneAdapter(auto_tick=True)
            elif backend == "mavlink":
                adapter = MavlinkDroneAdapter()
            else:
                return CommandResult(False, "connect", f"Unsupported backend: {backend}")

            result = adapter.connect(endpoint)
            if not result.ok:
                return result

            with self._lock:
                self._adapter = adapter
                self._backend = backend
                self._endpoint = endpoint
                self._mission = []
                self._rtl_on_complete = False
                self._logger.start(prefix=backend)
                self._logger.log(adapter.get_telemetry())
                self._log_stop_event.clear()
                self._log_thread = threading.Thread(
                    target=self._log_loop,
                    name="gcs-flight-logger",
                    daemon=True,
                )
                self._log_thread.start()

            return result

    def disconnect(self) -> CommandResult:
        """Disconnect the active adapter and stop background flight logging."""
        with self._lifecycle_lock:
            with self._lock:
                self._log_stop_event.set()
                log_thread = self._log_thread
                self._log_thread = None

            if log_thread is not None and log_thread.is_alive():
                log_thread.join(timeout=1.0)

            with self._lock:
                adapter = self._adapter
                self._adapter = None
                self._backend = None
                self._endpoint = None
                self._mission = []
                self._rtl_on_complete = False
                self._logger.stop()

            if adapter is None:
                return CommandResult(True, "disconnect", "Already disconnected.")
            return adapter.disconnect()

    def execute_command(
        self,
        action: str,
        altitude_m: float = 10.0,
        speed_mps: float = 6.0,
        mode: str = "GUIDED",
    ) -> CommandResult:
        """Forward a flight command to the currently connected adapter."""
        with self._lock:
            adapter = self._adapter

        if adapter is None:
            return CommandResult(False, action, "No drone is connected.")

        simple_actions: dict[str, Callable[[], CommandResult]] = {
            "arm": adapter.arm,
            "disarm": adapter.disarm,
            "land": adapter.land,
            "rtl": adapter.rtl,
        }
        if action in simple_actions:
            return simple_actions[action]()
        if action == "takeoff":
            return adapter.takeoff(altitude_m)
        if action == "set_speed":
            return adapter.set_speed(speed_mps)
        if action == "set_mode":
            return adapter.set_mode(mode)
        return CommandResult(False, action, f"Unknown command: {action}")

    def upload_mission(
        self,
        waypoints: list[Waypoint],
        *,
        rtl_on_complete: bool = False,
    ) -> CommandResult:
        """Upload a waypoint list to the connected adapter."""
        with self._lock:
            adapter = self._adapter
        if adapter is None:
            return CommandResult(False, "upload_mission", "No drone is connected.")
        result = adapter.upload_mission(waypoints, rtl_on_complete=rtl_on_complete)
        if result.ok:
            with self._lock:
                self._mission = list(waypoints)
                self._rtl_on_complete = bool(rtl_on_complete)
        return result

    def start_mission(self) -> CommandResult:
        """Start autonomous execution of the uploaded mission."""
        with self._lock:
            adapter = self._adapter
        if adapter is None:
            return CommandResult(False, "start_mission", "No drone is connected.")
        return adapter.start_mission()

    def clear_mission(self) -> CommandResult:
        """Clear the uploaded mission on the connected adapter."""
        with self._lock:
            adapter = self._adapter
        if adapter is None:
            return CommandResult(False, "clear_mission", "No drone is connected.")
        result = adapter.clear_mission()
        if result.ok:
            with self._lock:
                self._mission = []
                self._rtl_on_complete = False
        return result

    def get_telemetry(self) -> TelemetryState:
        """Return latest telemetry snapshot from the active adapter."""
        with self._lock:
            adapter = self._adapter
        return TelemetryState() if adapter is None else adapter.get_telemetry()

    def send_velocity_body(
        self,
        vx_mps: float,
        vy_mps: float,
        vz_mps: float,
        yaw_rate_dps: float,
    ) -> CommandResult:
        """Forward a body-frame velocity setpoint to the connected drone adapter."""
        with self._lock:
            adapter = self._adapter
        if adapter is None:
            return CommandResult(False, "send_velocity_body", "No drone is connected.")
        return adapter.send_velocity_body(vx_mps, vy_mps, vz_mps, yaw_rate_dps)

    def get_state(self) -> dict[str, Any]:
        """Return connection metadata and latest telemetry."""
        with self._lock:
            adapter = self._adapter
            backend = self._backend
            endpoint = self._endpoint
            mission = [wp.to_dict() for wp in self._mission]
            rtl_on_complete = self._rtl_on_complete
            log_file = str(self._logger.current_path) if self._logger.current_path else None
            state = TelemetryState() if adapter is None else adapter.get_telemetry()

        return {
            "backend": backend,
            "endpoint": endpoint,
            "log_file": log_file,
            "mission": mission,
            "rtl_on_complete": rtl_on_complete,
            "telemetry": state.to_dict(),
        }

    def _log_loop(self) -> None:
        while not self._log_stop_event.wait(self._log_interval_s):
            with self._lock:
                adapter = self._adapter
                if adapter is None:
                    continue
                state = adapter.get_telemetry()
                if state.connected:
                    self._logger.log(state)


def create_app(
    *,
    logs_dir: Path | str = Path("logs"),
    web_dir: Path | None = None,
    ws_interval_s: float = 0.2,
    log_interval_s: float = 0.2,
    tile_cache_dir: Path | str = Path("tile_cache"),
    allow_remote_tiles: bool = True,
) -> FastAPI:
    """Build and configure the FastAPI application for Mini GCS."""
    resolved_logs_dir = Path(logs_dir)
    resolved_web_dir = web_dir or (Path(__file__).resolve().parent.parent / "web")
    resolved_tile_cache = Path(tile_cache_dir)
    manager = GCSManager(logs_dir=resolved_logs_dir, log_interval_s=log_interval_s)
    vision = VisionPipeline(logs_dir=resolved_logs_dir)
    guidance = GuidanceEngine(
        telemetry_provider=manager.get_telemetry,
        vision_provider=vision.get_state,
        velocity_sender=manager.send_velocity_body,
        logs_dir=resolved_logs_dir,
    )

    @asynccontextmanager
    async def lifespan(_app: FastAPI) -> AsyncIterator[None]:
        try:
            yield
        finally:
            guidance.stop(reason="Sunucu kapatıldı")
            vision.stop()
            manager.disconnect()

    application = FastAPI(title="Mini GCS", version="0.5.0", lifespan=lifespan)
    application.state.gcs_manager = manager
    application.state.vision_pipeline = vision
    application.state.guidance_engine = guidance

    if resolved_web_dir.is_dir():
        application.mount(
            "/static",
            StaticFiles(directory=str(resolved_web_dir)),
            name="static",
        )

    @application.get("/", response_model=None)
    def index() -> FileResponse | dict[str, str]:
        index_path = resolved_web_dir / "index.html"
        if index_path.is_file():
            return FileResponse(index_path)
        return {"status": "ok", "message": "Mini GCS API is running."}

    def _full_state() -> dict[str, Any]:
        payload = manager.get_state()
        payload["vision"] = vision.get_state().to_dict()
        payload["guidance"] = guidance.get_state().to_dict()
        return payload

    @application.get("/api/state")
    def get_state() -> dict[str, Any]:
        return _full_state()

    def _command_response(result: CommandResult) -> dict[str, Any] | JSONResponse:
        payload = result.to_dict()
        if not result.ok:
            return JSONResponse(status_code=400, content=payload)
        return payload

    @application.post("/api/connect", response_model=None)
    def connect(req: ConnectRequest) -> dict[str, Any] | JSONResponse:
        guidance.stop(reason="Yeni bağlantı başlatıldı")
        return _command_response(manager.connect(req.backend, req.endpoint))

    @application.post("/api/disconnect")
    def disconnect() -> dict[str, Any]:
        guidance.stop(reason="Bağlantı kesildi")
        return manager.disconnect().to_dict()

    @application.post("/api/command", response_model=None)
    def command(req: CommandRequest) -> dict[str, Any] | JSONResponse:
        if manager.get_telemetry().connected:
            if req.action in {"disarm", "land", "rtl"}:
                guidance.stop(reason=f"Kullanıcı {req.action.upper()} komutu verdi")
            elif req.action == "set_mode":
                normalized_mode = req.mode.strip().upper()
                if normalized_mode in ALLOWED_FLIGHT_MODES and normalized_mode != "GUIDED":
                    guidance.stop(reason=f"Kullanıcı {normalized_mode} moduna geçti")
        return _command_response(
            manager.execute_command(
                req.action,
                altitude_m=req.altitude_m,
                speed_mps=req.speed_mps,
                mode=req.mode,
            )
        )

    @application.post("/api/mission/upload", response_model=None)
    def upload_mission(req: MissionUploadRequest) -> dict[str, Any] | JSONResponse:
        waypoints = [Waypoint(lat=wp.lat, lon=wp.lon, alt_m=wp.alt_m) for wp in req.waypoints]
        return _command_response(
            manager.upload_mission(waypoints, rtl_on_complete=req.rtl_on_complete)
        )

    @application.post("/api/mission/start", response_model=None)
    def start_mission() -> dict[str, Any] | JSONResponse:
        guidance.stop(reason="Otonom rota görevi başlatıldı")
        return _command_response(manager.start_mission())

    @application.post("/api/mission/clear", response_model=None)
    def clear_mission() -> dict[str, Any] | JSONResponse:
        return _command_response(manager.clear_mission())

    @application.get("/api/guidance/state")
    def get_guidance_state() -> dict[str, Any]:
        return guidance.get_state().to_dict()

    @application.post("/api/guidance/start", response_model=None)
    def start_guidance(req: GuidanceStartRequest) -> dict[str, Any] | JSONResponse:
        try:
            cfg = GuidanceConfig(
                camera_mount=req.camera_mount,
                max_vx_mps=req.max_vx_mps,
                max_vy_mps=req.max_vy_mps,
                max_vz_mps=req.max_vz_mps,
                max_yaw_rate_dps=req.max_yaw_rate_dps,
                target_lost_timeout_s=req.target_lost_timeout_s,
            )
        except ValueError as exc:
            return _command_response(CommandResult(False, "GUIDANCE_START", str(exc)))
        return _command_response(guidance.start(cfg))

    @application.post("/api/guidance/stop")
    def stop_guidance() -> dict[str, Any]:
        return guidance.stop(reason="Kullanıcı durdurdu").to_dict()

    @application.get("/api/logs")
    def list_flight_logs() -> dict[str, Any]:
        if not resolved_logs_dir.is_dir():
            return {"logs": []}
        logs_root = resolved_logs_dir.resolve()
        entries: list[dict[str, Any]] = []
        for path in resolved_logs_dir.iterdir():
            if path.is_symlink() or not path.is_file() or not _FLIGHT_LOG_NAME_RE.fullmatch(path.name):
                continue
            try:
                if path.resolve().parent != logs_root:
                    continue
                stat = path.stat()
            except OSError:
                continue
            entries.append(
                {
                    "name": path.name,
                    "size_bytes": stat.st_size,
                    "modified_ts": stat.st_mtime,
                }
            )
        entries.sort(key=lambda item: item["modified_ts"], reverse=True)
        return {"logs": entries}

    @application.get("/api/logs/{filename}", response_model=None)
    def read_flight_log(filename: str) -> dict[str, Any] | JSONResponse:
        if not _FLIGHT_LOG_NAME_RE.fullmatch(filename):
            return JSONResponse(
                status_code=400,
                content={"ok": False, "message": "Geçersiz uçuş kayıt dosyası adı."},
            )
        logs_root = resolved_logs_dir.resolve()
        raw_path = resolved_logs_dir / filename
        target_path = raw_path.resolve()
        if raw_path.is_symlink() or target_path.parent != logs_root:
            return JSONResponse(
                status_code=400,
                content={"ok": False, "message": "Geçersiz kayıt yolu."},
            )
        if not target_path.is_file():
            return JSONResponse(
                status_code=404,
                content={"ok": False, "message": f"Kayıt dosyası bulunamadı: {filename}"},
            )

        all_samples: list[dict[str, Any]] = []
        try:
            with target_path.open("r", encoding="utf-8-sig", newline="") as handle:
                reader = csv.DictReader(handle)
                for idx, row in enumerate(reader):
                    if idx >= 50_000:
                        break
                    all_samples.append(
                        {
                            "timestamp_utc": str(row.get("timestamp_utc") or ""),
                            "mode": str(row.get("mode") or "UNKNOWN"),
                            "armed": _safe_bool(row.get("armed", False)),
                            "lat": _safe_float(row.get("lat", 0.0)),
                            "lon": _safe_float(row.get("lon", 0.0)),
                            "alt_rel_m": _safe_float(row.get("alt_rel_m", 0.0)),
                            "groundspeed_mps": _safe_float(row.get("groundspeed_mps", 0.0)),
                            "heading_deg": _safe_float(row.get("heading_deg", 0.0)),
                            "roll_deg": _safe_float(row.get("roll_deg", 0.0)),
                            "pitch_deg": _safe_float(row.get("pitch_deg", 0.0)),
                            "climb_rate_mps": _safe_float(row.get("climb_rate_mps", 0.0)),
                            "battery_pct": _safe_float(row.get("battery_pct", 0.0)),
                            "voltage_v": _safe_float(row.get("voltage_v", 0.0)),
                            "gps_satellites": _safe_int(row.get("gps_satellites", 0)),
                            "mission_current": _safe_int(row.get("mission_current", 0)),
                            "mission_total": _safe_int(row.get("mission_total", 0)),
                        }
                    )
        except (OSError, UnicodeDecodeError, csv.Error) as exc:
            return JSONResponse(
                status_code=400,
                content={"ok": False, "message": f"Kayıt dosyası bozuk veya okunamadı: {exc}"},
            )

        total_rows = len(all_samples)
        if total_rows > 2000:
            step = math.ceil(total_rows / 2000)
            thinned = all_samples[::step]
            if thinned[-1] is not all_samples[-1]:
                if len(thinned) >= 2000:
                    thinned[-1] = all_samples[-1]
                else:
                    thinned.append(all_samples[-1])
        else:
            thinned = all_samples

        return {"name": filename, "total_rows": total_rows, "samples": thinned}

    @application.get("/api/vision/state")
    def get_vision_state() -> dict[str, Any]:
        return vision.get_state().to_dict()

    @application.post("/api/vision/start", response_model=None)
    def start_vision(req: VisionStartRequest) -> dict[str, Any] | JSONResponse:
        guidance.stop(reason="Kamera kaynağı değiştirildi")
        return _command_response(
            vision.start(
                req.source,
                req.target_color,
                loop_file=req.loop_file,
                pace_file=req.pace_file,
            )
        )

    @application.post("/api/vision/stop")
    def stop_vision() -> dict[str, Any]:
        guidance.stop(reason="Kamera akışı kapatıldı")
        return vision.stop().to_dict()

    @application.get("/api/vision/stream", response_model=None)
    def stream_vision() -> StreamingResponse | Response:
        if not vision.get_state().active:
            return Response(status_code=204)

        def _mjpeg_generator() -> Any:
            last_count = 0
            while True:
                frame_count, jpeg, active = vision.wait_for_frame(last_count, timeout_s=0.5)
                if not active and jpeg is None:
                    break
                if jpeg is not None and frame_count > last_count:
                    last_count = frame_count
                    yield (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                        + jpeg
                        + b"\r\n"
                    )
                if not active:
                    break

        return StreamingResponse(
            _mjpeg_generator(),
            media_type="multipart/x-mixed-replace; boundary=frame",
        )

    @application.get("/api/tiles/{z}/{x}/{y}.png", response_model=None)
    def get_map_tile(z: int, x: int, y: int) -> FileResponse | Response:
        if z < 0 or z > 19:
            return Response(status_code=204)
        max_coord = (1 << z) - 1
        if x < 0 or x > max_coord or y < 0 or y > max_coord:
            return Response(status_code=204)

        cache_path = resolved_tile_cache / str(z) / str(x) / f"{y}.png"
        if cache_path.is_file():
            return FileResponse(cache_path, media_type="image/png")

        if not allow_remote_tiles:
            return Response(status_code=204)

        url = f"https://tile.openstreetmap.org/{z}/{x}/{y}.png"
        req = urllib.request.Request(url, headers={"User-Agent": "MiniGCS/0.2"})
        try:
            with urllib.request.urlopen(req, timeout=3.0) as resp:
                data = resp.read()
        except (OSError, http.client.HTTPException):
            return Response(status_code=204)

        if not data or not data.startswith(b"\x89PNG\r\n\x1a\n"):
            return Response(status_code=204)

        tmp_name: str | None = None
        try:
            cache_path.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(
                dir=cache_path.parent,
                suffix=".png.tmp",
                delete=False,
            ) as tmp_file:
                tmp_name = tmp_file.name
                tmp_file.write(data)
            os.replace(tmp_name, cache_path)
            tmp_name = None
        except OSError:
            pass
        finally:
            if tmp_name is not None:
                try:
                    os.unlink(tmp_name)
                except OSError:
                    pass

        return Response(content=data, media_type="image/png")

    @application.websocket("/ws/telemetry")
    async def telemetry_ws(websocket: WebSocket) -> None:
        await websocket.accept()
        try:
            while True:
                await websocket.send_json(_full_state())
                await asyncio.sleep(ws_interval_s)
        except WebSocketDisconnect:
            return

    return application


app = create_app()
