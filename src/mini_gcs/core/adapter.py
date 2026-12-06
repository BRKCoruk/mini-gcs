from __future__ import annotations

from abc import ABC, abstractmethod

from mini_gcs.core.models import CommandResult, TelemetryState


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
