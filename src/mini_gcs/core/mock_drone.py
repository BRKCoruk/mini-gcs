from __future__ import annotations

import copy
import math
import threading
import time

from mini_gcs.core.adapter import DroneAdapter
from mini_gcs.core.models import CommandResult, TelemetryState, utc_now_iso

_METERS_PER_DEG_LAT = 111_320.0
_CLIMB_RATE_MPS = 2.5
_DESCENT_RATE_MPS = 2.0
_PATROL_RADIUS_M = 25.0
_PATROL_SPEED_MPS = 5.0
_RTL_SPEED_MPS = 6.0
_MAX_TAKEOFF_ALT_M = 120.0


class MockDroneAdapter(DroneAdapter):
    """Thread-safe simulated drone backend requiring no external simulator."""

    def __init__(
        self,
        *,
        auto_tick: bool = True,
        tick_interval_s: float = 0.2,
        home_lat: float = 40.1281,
        home_lon: float = 32.9951,
    ) -> None:
        self._auto_tick = auto_tick
        self._tick_interval_s = tick_interval_s
        self._home_lat = home_lat
        self._home_lon = home_lon

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

        self._state = TelemetryState()
        self._target_alt_m = 0.0
        self._north_m = 0.0
        self._east_m = 0.0
        self._orbit_angle = 0.0

    def connect(self, endpoint: str = "mock://local") -> CommandResult:
        """Connect to the simulated drone and optionally start background ticks."""
        self._stop_background_loop()
        with self._lock:
            self._north_m = 0.0
            self._east_m = 0.0
            self._orbit_angle = 0.0
            self._target_alt_m = 0.0
            self._state = TelemetryState(
                connected=True,
                armed=False,
                mode="STABILIZE",
                lat=self._home_lat,
                lon=self._home_lon,
                alt_rel_m=0.0,
                groundspeed_mps=0.0,
                heading_deg=0.0,
                battery_pct=100.0,
                voltage_v=16.8,
                gps_satellites=12,
                timestamp_utc=utc_now_iso(),
            )
            if self._auto_tick:
                self._stop_event.clear()
                self._thread = threading.Thread(
                    target=self._tick_loop,
                    name="mock-drone-tick",
                    daemon=True,
                )
                self._thread.start()

        return CommandResult(True, "connect", f"Connected to mock drone ({endpoint}).")

    def disconnect(self) -> CommandResult:
        """Stop background simulation ticks and mark the drone disconnected."""
        self._stop_background_loop()
        with self._lock:
            self._target_alt_m = 0.0
            self._state.connected = False
            self._state.armed = False
            self._state.mode = "DISCONNECTED"
            self._state.groundspeed_mps = 0.0
            self._state.timestamp_utc = utc_now_iso()
        return CommandResult(True, "disconnect", "Disconnected from mock drone.")

    def get_telemetry(self) -> TelemetryState:
        """Return a thread-safe copy of the current telemetry snapshot."""
        with self._lock:
            return copy.copy(self._state)

    def arm(self) -> CommandResult:
        """Arm simulated motors when connected."""
        with self._lock:
            if err := self._require_connected("arm"):
                return err
            if self._state.armed:
                return CommandResult(True, "arm", "Drone is already armed.")
            self._state.armed = True
            self._state.timestamp_utc = utc_now_iso()
            return CommandResult(True, "arm", "Motors armed.")

    def disarm(self) -> CommandResult:
        """Disarm simulated motors only when safely on the ground."""
        with self._lock:
            if err := self._require_connected("disarm"):
                return err
            if self._state.alt_rel_m > 0.2:
                return CommandResult(
                    False,
                    "disarm",
                    "Cannot disarm while airborne; land first.",
                )
            self._state.armed = False
            self._target_alt_m = 0.0
            self._state.mode = "STABILIZE"
            self._state.groundspeed_mps = 0.0
            self._state.timestamp_utc = utc_now_iso()
            return CommandResult(True, "disarm", "Motors disarmed.")

    def takeoff(self, altitude_m: float) -> CommandResult:
        """Switch to GUIDED mode and climb to the requested relative altitude."""
        with self._lock:
            if err := self._require_connected("takeoff"):
                return err
            if not self._state.armed:
                return CommandResult(False, "takeoff", "Arm motors before takeoff.")
            if altitude_m <= 0 or altitude_m > _MAX_TAKEOFF_ALT_M:
                return CommandResult(
                    False,
                    "takeoff",
                    f"Altitude must be between 0 and {_MAX_TAKEOFF_ALT_M:g} m.",
                )
            self._target_alt_m = float(altitude_m)
            self._state.mode = "GUIDED"
            self._state.timestamp_utc = utc_now_iso()
            return CommandResult(
                True,
                "takeoff",
                f"Taking off to {self._target_alt_m:.1f} m.",
            )

    def land(self) -> CommandResult:
        """Switch to LAND mode to descend vertically at the current position."""
        with self._lock:
            if err := self._require_connected("land"):
                return err
            self._target_alt_m = 0.0
            self._state.mode = "LAND"
            self._state.timestamp_utc = utc_now_iso()
            return CommandResult(True, "land", "Landing initiated.")

    def rtl(self) -> CommandResult:
        """Switch to RTL mode to return home and land."""
        with self._lock:
            if err := self._require_connected("rtl"):
                return err
            self._target_alt_m = 0.0
            self._state.mode = "RTL"
            self._state.timestamp_utc = utc_now_iso()
            return CommandResult(True, "rtl", "Returning to launch.")

    def step(self, dt: float) -> None:
        """Advance the simulated drone physics deterministically by dt seconds."""
        if dt <= 0:
            return

        with self._lock:
            if not self._state.connected:
                return

            mode = self._state.mode
            if mode == "GUIDED" and self._state.armed:
                self._step_guided(dt)
            elif mode == "LAND":
                self._step_descend(dt)
            elif mode == "RTL":
                self._step_rtl(dt)
            else:
                self._state.groundspeed_mps = 0.0

            if self._state.armed and (
                self._state.alt_rel_m > 0.05 or mode in {"GUIDED", "LAND", "RTL"}
            ):
                self._state.battery_pct = max(0.0, round(self._state.battery_pct - 0.15 * dt, 2))
                self._state.voltage_v = round(14.0 + (self._state.battery_pct / 100.0) * 2.8, 2)

            self._update_coordinates()
            self._state.timestamp_utc = utc_now_iso()

    def _require_connected(self, command: str) -> CommandResult | None:
        if not self._state.connected:
            return CommandResult(False, command, "Drone is not connected.")
        return None

    def _step_guided(self, dt: float) -> None:
        if self._state.alt_rel_m < self._target_alt_m - 0.05:
            self._state.alt_rel_m = min(
                self._target_alt_m,
                round(self._state.alt_rel_m + _CLIMB_RATE_MPS * dt, 3),
            )
            self._state.groundspeed_mps = 0.0
            return

        self._state.alt_rel_m = round(self._target_alt_m, 3)
        omega = _PATROL_SPEED_MPS / _PATROL_RADIUS_M
        self._orbit_angle = (self._orbit_angle + omega * dt) % (2.0 * math.pi)
        goal_n = _PATROL_RADIUS_M * math.cos(self._orbit_angle)
        goal_e = _PATROL_RADIUS_M * math.sin(self._orbit_angle)
        self._move_toward(goal_n, goal_e, _PATROL_SPEED_MPS, dt)

    def _step_rtl(self, dt: float) -> None:
        dist = math.hypot(self._north_m, self._east_m)
        if dist > 1.0:
            self._move_toward(0.0, 0.0, _RTL_SPEED_MPS, dt)
            return

        self._north_m = 0.0
        self._east_m = 0.0
        self._step_descend(dt)

    def _step_descend(self, dt: float) -> None:
        self._state.groundspeed_mps = 0.0
        new_alt = self._state.alt_rel_m - _DESCENT_RATE_MPS * dt
        if new_alt <= 0.05:
            self._state.alt_rel_m = 0.0
            self._state.armed = False
            self._state.mode = "STABILIZE"
            self._target_alt_m = 0.0
        else:
            self._state.alt_rel_m = round(new_alt, 3)

    def _move_toward(self, goal_n: float, goal_e: float, speed_mps: float, dt: float) -> None:
        dn = goal_n - self._north_m
        de = goal_e - self._east_m
        dist = math.hypot(dn, de)
        if dist < 1e-6:
            self._state.groundspeed_mps = 0.0
            return

        step_dist = min(dist, speed_mps * dt)
        move_n = (dn / dist) * step_dist
        move_e = (de / dist) * step_dist
        self._north_m += move_n
        self._east_m += move_e
        self._state.groundspeed_mps = round(step_dist / dt, 2)
        self._state.heading_deg = round(math.degrees(math.atan2(move_e, move_n)) % 360.0, 1)

    def _update_coordinates(self) -> None:
        cos_lat = max(0.1, math.cos(math.radians(self._home_lat)))
        self._state.lat = round(self._home_lat + (self._north_m / _METERS_PER_DEG_LAT), 7)
        self._state.lon = round(
            self._home_lon + (self._east_m / (_METERS_PER_DEG_LAT * cos_lat)),
            7,
        )

    def _tick_loop(self) -> None:
        while not self._stop_event.wait(self._tick_interval_s):
            self.step(self._tick_interval_s)

    def _stop_background_loop(self) -> None:
        self._stop_event.set()
        thread = self._thread
        self._thread = None
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)
