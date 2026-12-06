from __future__ import annotations

import asyncio
import threading
from collections.abc import AsyncIterator, Callable
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Literal

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from mini_gcs.core import (
    CommandResult,
    DroneAdapter,
    FlightLogger,
    MavlinkDroneAdapter,
    MockDroneAdapter,
    TelemetryState,
)


class ConnectRequest(BaseModel):
    backend: Literal["mock", "mavlink"] = "mock"
    endpoint: str = "mock://local"


class CommandRequest(BaseModel):
    action: Literal["arm", "disarm", "takeoff", "land", "rtl"]
    altitude_m: float = 10.0


class GCSManager:
    """Coordinates active drone adapter lifecycle, commands, and flight logging."""

    def __init__(self, logs_dir: Path | str = Path("logs")) -> None:
        self._lock = threading.Lock()
        self._adapter: DroneAdapter | None = None
        self._backend: str | None = None
        self._endpoint: str | None = None
        self._logger = FlightLogger(logs_dir)

    def connect(self, backend: Literal["mock", "mavlink"], endpoint: str) -> CommandResult:
        """Disconnect any active session, connect the requested backend, and start logging."""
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
            self._logger.start(prefix=backend)
            self._logger.log(adapter.get_telemetry())

        return result

    def disconnect(self) -> CommandResult:
        """Disconnect the active adapter and stop flight logging."""
        with self._lock:
            adapter = self._adapter
            self._adapter = None
            self._backend = None
            self._endpoint = None
            self._logger.stop()

        if adapter is None:
            return CommandResult(True, "disconnect", "Already disconnected.")
        return adapter.disconnect()

    def execute_command(self, action: str, altitude_m: float = 10.0) -> CommandResult:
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
        return CommandResult(False, action, f"Unknown command: {action}")

    def get_state(self, *, record: bool = False) -> dict[str, Any]:
        """Return connection metadata and latest telemetry, optionally logging to CSV."""
        with self._lock:
            adapter = self._adapter
            backend = self._backend
            endpoint = self._endpoint
            log_file = str(self._logger.current_path) if self._logger.current_path else None

            if adapter is None:
                state = TelemetryState()
            else:
                state = adapter.get_telemetry()
                if record and state.connected:
                    self._logger.log(state)

        return {
            "backend": backend,
            "endpoint": endpoint,
            "log_file": log_file,
            "telemetry": state.to_dict(),
        }


def create_app(
    *,
    logs_dir: Path | str = Path("logs"),
    web_dir: Path | None = None,
    ws_interval_s: float = 0.2,
) -> FastAPI:
    """Build and configure the FastAPI application for Mini GCS."""
    resolved_web_dir = web_dir or (Path(__file__).resolve().parent.parent / "web")
    manager = GCSManager(logs_dir=logs_dir)

    @asynccontextmanager
    async def lifespan(_app: FastAPI) -> AsyncIterator[None]:
        try:
            yield
        finally:
            manager.disconnect()

    application = FastAPI(title="Mini GCS", version="0.1.0", lifespan=lifespan)
    application.state.gcs_manager = manager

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

    @application.get("/api/state")
    def get_state() -> dict[str, Any]:
        return manager.get_state()

    @application.post("/api/connect", response_model=None)
    def connect(req: ConnectRequest) -> dict[str, Any] | JSONResponse:
        result = manager.connect(req.backend, req.endpoint)
        payload = result.to_dict()
        if not result.ok:
            return JSONResponse(status_code=400, content=payload)
        return payload

    @application.post("/api/disconnect")
    def disconnect() -> dict[str, Any]:
        return manager.disconnect().to_dict()

    @application.post("/api/command", response_model=None)
    def command(req: CommandRequest) -> dict[str, Any] | JSONResponse:
        result = manager.execute_command(req.action, altitude_m=req.altitude_m)
        payload = result.to_dict()
        if not result.ok:
            return JSONResponse(status_code=400, content=payload)
        return payload

    @application.websocket("/ws/telemetry")
    async def telemetry_ws(websocket: WebSocket) -> None:
        await websocket.accept()
        try:
            while True:
                await websocket.send_json(manager.get_state(record=True))
                await asyncio.sleep(ws_interval_s)
        except WebSocketDisconnect:
            return

    return application


app = create_app()
