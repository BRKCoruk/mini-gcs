from __future__ import annotations

from abc import ABC, abstractmethod

from mini_gcs.core.models import CommandResult, TelemetryState, Waypoint

ALLOWED_FLIGHT_MODES: tuple[str, ...] = (
    "STABILIZE",
    "ALT_HOLD",
    "LOITER",
    "GUIDED",
    "LAND",
    "RTL",
)


class DroneAdapter(ABC):
    """Abstract contract for drone backends (mock simulator or MAVLink)."""

    @abstractmethod
    def connect(self, endpoint: str) -> CommandResult:
        """Connect to the drone or simulator at the given endpoint."""

    @abstractmethod
    def disconnect(self) -> CommandResult:
        """Close the active drone connection and clean up background work."""

    @abstractmethod
    def get_telemetry(self) -> TelemetryState:
        """Return a snapshot of the current telemetry state."""

    @abstractmethod
    def arm(self) -> CommandResult:
        """Arm the drone motors."""

    @abstractmethod
    def disarm(self) -> CommandResult:
        """Disarm the drone motors."""

    @abstractmethod
    def takeoff(self, altitude_m: float) -> CommandResult:
        """Command the drone to take off to a relative altitude in meters."""

    @abstractmethod
    def land(self) -> CommandResult:
        """Command the drone to land at its current position."""

    @abstractmethod
    def rtl(self) -> CommandResult:
        """Command the drone to return to launch and land."""

    @abstractmethod
    def set_speed(self, speed_mps: float) -> CommandResult:
        """Set target groundspeed in meters per second."""

    @abstractmethod
    def set_mode(self, mode: str) -> CommandResult:
        """Switch the drone flight mode (e.g. STABILIZE, LOITER, GUIDED, LAND, RTL)."""

    @abstractmethod
    def upload_mission(
        self,
        waypoints: list[Waypoint],
        *,
        rtl_on_complete: bool = False,
    ) -> CommandResult:
        """Upload an ordered list of waypoints to the drone."""

    @abstractmethod
    def start_mission(self) -> CommandResult:
        """Start executing the uploaded autonomous mission."""

    @abstractmethod
    def clear_mission(self) -> CommandResult:
        """Clear any stored mission waypoints on the drone."""

    @abstractmethod
    def send_velocity_body(
        self,
        vx_mps: float,
        vy_mps: float,
        vz_mps: float,
        yaw_rate_dps: float,
    ) -> CommandResult:
        """Send a body-frame velocity and yaw-rate setpoint (m/s, deg/s)."""
