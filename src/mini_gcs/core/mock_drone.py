from __future__ import annotations

import copy
import math
import threading
import time

from mini_gcs.core.adapter import ALLOWED_FLIGHT_MODES, DroneAdapter
from mini_gcs.core.models import CommandResult, TelemetryState, Waypoint, utc_now_iso

# Legacy Phase 1 demo/unit-test simulator only; Phase 2+ tests must not import this module.
UI_DEMO_ONLY = True

_METERS_PER_DEG_LAT = 111_320.0
_CLIMB_RATE_MPS = 2.5
_DESCENT_RATE_MPS = 2.0
_PATROL_RADIUS_M = 25.0
_DEFAULT_CRUISE_SPEED_MPS = 6.0
_MIN_SPEED_MPS = 1.0
_MAX_SPEED_MPS = 25.0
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
        initial_battery_pct: float = 100.0,
    ) -> None:
        self._auto_tick = auto_tick
        self._tick_interval_s = tick_interval_s
        self._home_lat = home_lat
        self._home_lon = home_lon
        self._initial_battery_pct = max(0.0, min(100.0, float(initial_battery_pct)))

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

        self._state = TelemetryState()
        self._target_alt_m = 0.0
        self._north_m = 0.0
        self._east_m = 0.0
        self._orbit_angle = 0.0
        self._mission_waypoints: list[Waypoint] = []
        self._mission_index = 0
        self._rtl_on_complete = False
        self._cruise_speed_mps = _DEFAULT_CRUISE_SPEED_MPS
        self._body_vel_cmd: tuple[float, float, float, float] | None = None
        self._body_vel_expiry = 0.0

    def connect(self, endpoint: str = "mock://local") -> CommandResult:
        """Connect to the simulated drone and optionally start background ticks."""
        self._stop_background_loop()
        with self._lock:
            self._north_m = 0.0
            self._east_m = 0.0
            self._orbit_angle = 0.0
            self._target_alt_m = 0.0
            self._mission_waypoints = []
            self._mission_index = 0
            self._rtl_on_complete = False
            self._cruise_speed_mps = _DEFAULT_CRUISE_SPEED_MPS
            self._body_vel_cmd = None
            self._body_vel_expiry = 0.0
            self._state = TelemetryState(
                connected=True,
                armed=False,
                mode="STABILIZE",
                lat=self._home_lat,
                lon=self._home_lon,
                alt_rel_m=0.0,
                groundspeed_mps=0.0,
                heading_deg=0.0,
                battery_pct=self._initial_battery_pct,
                voltage_v=round(14.0 + (self._initial_battery_pct / 100.0) * 2.8, 2),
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
            self._mission_waypoints = []
            self._mission_index = 0
            self._rtl_on_complete = False
            self._state.connected = False
            self._state.armed = False
            self._state.mode = "DISCONNECTED"
            self._state.groundspeed_mps = 0.0
            self._state.mission_current = 0
            self._state.mission_total = 0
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

    def set_mode(self, mode: str) -> CommandResult:
        """Switch the simulated flight mode from the allowed flight mode set."""
        normalized = mode.strip().upper()
        if normalized not in ALLOWED_FLIGHT_MODES:
            allowed = ", ".join(ALLOWED_FLIGHT_MODES)
            return CommandResult(False, "set_mode", f"Unsupported mode '{mode}'. Allowed: {allowed}.")
        with self._lock:
            if err := self._require_connected("set_mode"):
                return err
            if normalized != "GUIDED":
                self._body_vel_cmd = None
            if normalized in {"LAND", "RTL"}:
                self._target_alt_m = 0.0
            self._state.mode = normalized
            self._state.timestamp_utc = utc_now_iso()
            return CommandResult(True, "set_mode", f"Flight mode switched to {normalized}.")

    def set_speed(self, speed_mps: float) -> CommandResult:
        """Set target horizontal cruise speed in meters per second."""
        with self._lock:
            if err := self._require_connected("set_speed"):
                return err
            if speed_mps < _MIN_SPEED_MPS or speed_mps > _MAX_SPEED_MPS:
                return CommandResult(
                    False,
                    "set_speed",
                    f"Speed must be between {_MIN_SPEED_MPS:g} and {_MAX_SPEED_MPS:g} m/s.",
                )
            self._cruise_speed_mps = round(float(speed_mps), 2)
            self._state.timestamp_utc = utc_now_iso()
            return CommandResult(
                True,
                "set_speed",
                f"Target speed set to {self._cruise_speed_mps:.1f} m/s.",
            )

    def send_velocity_body(
        self,
        vx_mps: float,
        vy_mps: float,
        vz_mps: float,
        yaw_rate_dps: float,
    ) -> CommandResult:
        """Apply a body-frame velocity setpoint in GUIDED mode for demo/UI feedback."""
        values = (vx_mps, vy_mps, vz_mps, yaw_rate_dps)
        if not all(math.isfinite(val) for val in values):
            return CommandResult(False, "send_velocity_body", "Velocity values must be finite numbers.")
        with self._lock:
            if err := self._require_connected("send_velocity_body"):
                return err
            is_brake = all(val == 0.0 for val in values)
            if not is_brake and self._state.mode != "GUIDED":
                return CommandResult(
                    False,
                    "send_velocity_body",
                    f"Velocity commands require GUIDED mode (current: {self._state.mode}).",
                )
            if is_brake:
                self._body_vel_cmd = None
                self._body_vel_expiry = 0.0
                self._state.groundspeed_mps = 0.0
            else:
                self._body_vel_cmd = (float(vx_mps), float(vy_mps), float(vz_mps), float(yaw_rate_dps))
                self._body_vel_expiry = time.monotonic() + 1.5
            self._state.timestamp_utc = utc_now_iso()
            return CommandResult(True, "send_velocity_body", "Body velocity setpoint sent.")

    def upload_mission(
        self,
        waypoints: list[Waypoint],
        *,
        rtl_on_complete: bool = False,
    ) -> CommandResult:
        """Store a validated list of mission waypoints."""
        with self._lock:
            if err := self._require_connected("upload_mission"):
                return err
            if not waypoints:
                return CommandResult(
                    False,
                    "upload_mission",
                    "Mission must contain at least one waypoint.",
                )
            for wp in waypoints:
                if wp.alt_m <= 0 or wp.alt_m > _MAX_TAKEOFF_ALT_M:
                    return CommandResult(
                        False,
                        "upload_mission",
                        f"Waypoint altitude must be between 0 and {_MAX_TAKEOFF_ALT_M:g} m.",
                    )
            self._mission_waypoints = list(waypoints)
            self._mission_index = 0
            self._rtl_on_complete = bool(rtl_on_complete)
            self._state.mission_total = len(waypoints)
            self._state.mission_current = 0
            self._state.timestamp_utc = utc_now_iso()
            suffix = " (RTL on complete)" if self._rtl_on_complete else ""
            return CommandResult(
                True,
                "upload_mission",
                f"Uploaded {len(waypoints)} waypoint(s){suffix}.",
            )

    def start_mission(self) -> CommandResult:
        """Enter AUTO mode to fly the uploaded mission waypoints in sequence."""
        with self._lock:
            if err := self._require_connected("start_mission"):
                return err
            if not self._state.armed:
                return CommandResult(
                    False,
                    "start_mission",
                    "Arm motors before starting mission.",
                )
            if not self._mission_waypoints:
                return CommandResult(
                    False,
                    "start_mission",
                    "Upload a mission before starting.",
                )
            self._mission_index = 0
            self._state.mode = "AUTO"
            self._state.mission_current = 1
            self._state.timestamp_utc = utc_now_iso()
            return CommandResult(
                True,
                "start_mission",
                f"Mission started ({len(self._mission_waypoints)} waypoints).",
            )

    def clear_mission(self) -> CommandResult:
        """Clear stored mission waypoints and reset mission counters."""
        with self._lock:
            if err := self._require_connected("clear_mission"):
                return err
            self._mission_waypoints = []
            self._mission_index = 0
            self._rtl_on_complete = False
            self._state.mission_total = 0
            self._state.mission_current = 0
            if self._state.mode == "AUTO":
                self._state.mode = "GUIDED"
                self._state.groundspeed_mps = 0.0
            self._state.timestamp_utc = utc_now_iso()
            return CommandResult(True, "clear_mission", "Mission cleared.")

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
            elif mode == "AUTO" and self._state.armed:
                self._step_auto(dt)
            elif mode == "LAND":
                self._step_descend(dt)
            elif mode == "RTL":
                self._step_rtl(dt)
            else:
                self._state.groundspeed_mps = 0.0
                self._state.climb_rate_mps = 0.0
                self._state.roll_deg = 0.0
                self._state.pitch_deg = 0.0

            if self._state.armed and (
                self._state.alt_rel_m > 0.05
                or mode in {"GUIDED", "AUTO", "LOITER", "LAND", "RTL"}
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
        if self._body_vel_cmd is not None and time.monotonic() <= self._body_vel_expiry:
            vx, vy, vz, yaw_rate_dps = self._body_vel_cmd
            hdg_rad = math.radians(self._state.heading_deg)
            vn = vx * math.cos(hdg_rad) - vy * math.sin(hdg_rad)
            ve = vx * math.sin(hdg_rad) + vy * math.cos(hdg_rad)
            self._north_m += vn * dt
            self._east_m += ve * dt
            self._state.alt_rel_m = max(0.0, round(self._state.alt_rel_m - vz * dt, 3))
            self._target_alt_m = self._state.alt_rel_m
            self._state.heading_deg = round((self._state.heading_deg + yaw_rate_dps * dt) % 360.0, 1)
            self._state.groundspeed_mps = round(math.hypot(vn, ve), 2)
            self._state.climb_rate_mps = round(-vz, 2)
            self._state.pitch_deg = round(max(-20.0, min(20.0, -vx * 4.0)), 1)
            self._state.roll_deg = round(max(-25.0, min(25.0, vy * 5.0 + yaw_rate_dps * 0.4)), 1)
            return

        if self._body_vel_cmd is not None:
            self._body_vel_cmd = None
            self._state.groundspeed_mps = 0.0
            self._state.climb_rate_mps = 0.0
            self._state.roll_deg = 0.0
            self._state.pitch_deg = 0.0

        if self._state.alt_rel_m < self._target_alt_m - 0.05:
            self._state.alt_rel_m = min(
                self._target_alt_m,
                round(self._state.alt_rel_m + _CLIMB_RATE_MPS * dt, 3),
            )
            self._state.groundspeed_mps = 0.0
            self._state.climb_rate_mps = _CLIMB_RATE_MPS
            self._state.pitch_deg = 3.0
            self._state.roll_deg = 0.0
            return

        self._state.alt_rel_m = round(self._target_alt_m, 3)
        self._state.climb_rate_mps = 0.0
        omega = self._cruise_speed_mps / _PATROL_RADIUS_M
        self._orbit_angle = (self._orbit_angle + omega * dt) % (2.0 * math.pi)
        goal_n = _PATROL_RADIUS_M * math.cos(self._orbit_angle)
        goal_e = _PATROL_RADIUS_M * math.sin(self._orbit_angle)
        self._move_toward(goal_n, goal_e, self._cruise_speed_mps, dt)
        self._state.roll_deg = round(min(18.0, self._cruise_speed_mps * 1.5), 1)
        self._state.pitch_deg = round(-min(12.0, self._cruise_speed_mps * 0.9), 1)

    def _step_auto(self, dt: float) -> None:
        if not self._mission_waypoints or self._mission_index >= len(self._mission_waypoints):
            self._state.mode = "LOITER"
            self._state.groundspeed_mps = 0.0
            return

        wp = self._mission_waypoints[self._mission_index]
        self._state.mission_current = self._mission_index + 1

        cos_lat = max(0.1, math.cos(math.radians(self._home_lat)))
        goal_n = (wp.lat - self._home_lat) * _METERS_PER_DEG_LAT
        goal_e = (wp.lon - self._home_lon) * (_METERS_PER_DEG_LAT * cos_lat)

        alt_diff = wp.alt_m - self._state.alt_rel_m
        if abs(alt_diff) > 0.05:
            rate = _CLIMB_RATE_MPS if alt_diff > 0 else _DESCENT_RATE_MPS
            step_alt = math.copysign(min(abs(alt_diff), rate * dt), alt_diff)
            self._state.alt_rel_m = round(self._state.alt_rel_m + step_alt, 3)
        else:
            self._state.alt_rel_m = round(wp.alt_m, 3)

        if self._state.alt_rel_m < 2.0 and wp.alt_m >= 2.0:
            self._state.groundspeed_mps = 0.0
            return

        self._move_toward(goal_n, goal_e, self._cruise_speed_mps, dt)

        horiz_dist = math.hypot(goal_n - self._north_m, goal_e - self._east_m)
        vert_dist = abs(wp.alt_m - self._state.alt_rel_m)
        if horiz_dist < 1.5 and vert_dist < 0.5:
            self._mission_index += 1
            if self._mission_index >= len(self._mission_waypoints):
                if self._rtl_on_complete:
                    self._state.mode = "RTL"
                else:
                    self._state.mode = "LOITER"
                    self._state.groundspeed_mps = 0.0
            else:
                self._state.mission_current = self._mission_index + 1

    def _step_rtl(self, dt: float) -> None:
        dist = math.hypot(self._north_m, self._east_m)
        if dist > 1.0:
            self._move_toward(0.0, 0.0, self._cruise_speed_mps, dt)
            return

        self._north_m = 0.0
        self._east_m = 0.0
        self._step_descend(dt)

    def _step_descend(self, dt: float) -> None:
        self._state.groundspeed_mps = 0.0
        self._state.roll_deg = 0.0
        new_alt = self._state.alt_rel_m - _DESCENT_RATE_MPS * dt
        if new_alt <= 0.05:
            self._state.alt_rel_m = 0.0
            self._state.climb_rate_mps = 0.0
            self._state.pitch_deg = 0.0
            self._state.armed = False
            self._state.mode = "STABILIZE"
            self._target_alt_m = 0.0
        else:
            self._state.alt_rel_m = round(new_alt, 3)
            self._state.climb_rate_mps = -_DESCENT_RATE_MPS
            self._state.pitch_deg = 1.5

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
