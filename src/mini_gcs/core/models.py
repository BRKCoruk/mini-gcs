from __future__ import annotations

from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from typing import Any, Literal


def utc_now_iso() -> str:
    """Return current UTC timestamp in ISO-8601 format."""
    return datetime.now(timezone.utc).isoformat()


@dataclass
class TelemetryState:
    """Normalized drone telemetry snapshot shared across adapters, server, and UI."""

    connected: bool = False
    armed: bool = False
    mode: str = "DISCONNECTED"
    lat: float = 0.0
    lon: float = 0.0
    alt_rel_m: float = 0.0
    groundspeed_mps: float = 0.0
    heading_deg: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    climb_rate_mps: float = 0.0
    battery_pct: float = 0.0
    voltage_v: float = 0.0
    gps_satellites: int = 0
    mission_current: int = 0
    mission_total: int = 0
    status_text: str = ""
    timestamp_utc: str = field(default_factory=utc_now_iso)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class Waypoint:
    """Single target waypoint for autonomous mission execution."""

    lat: float
    lon: float
    alt_m: float = 10.0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class CommandResult:
    """Outcome of a drone connection or flight command."""

    ok: bool
    command: str
    message: str

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class ConnectionConfig:
    """Configuration describing how to connect to a drone backend."""

    backend: Literal["mock", "mavlink"] = "mock"
    endpoint: str = "mock://local"
