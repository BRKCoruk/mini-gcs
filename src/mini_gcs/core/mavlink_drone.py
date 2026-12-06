from __future__ import annotations

import copy
import math
import os
import queue
import threading
import time
from collections.abc import Callable
from typing import Any

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil

from mini_gcs.core.adapter import ALLOWED_FLIGHT_MODES, DroneAdapter
from mini_gcs.core.models import CommandResult, TelemetryState, Waypoint, utc_now_iso

_MAX_TAKEOFF_ALT_M = 120.0
_MIN_SPEED_MPS = 1.0
_MAX_SPEED_MPS = 25.0
_VEL_BODY_TYPE_MASK = 0x05C7
_COPTER_MODE_IDS: dict[str, int] = {
    "STABILIZE": 0,
    "ALT_HOLD": 2,
    "GUIDED": 4,
    "LOITER": 5,
    "RTL": 6,
    "LAND": 9,
}


class MavlinkDroneAdapter(DroneAdapter):
    """MAVLink drone adapter with COMMAND_ACK and mission upload handshake."""

    def __init__(
        self,
        *,
        heartbeat_timeout_s: float = 3.0,
        connect_timeout_s: float = 5.0,
        ack_timeout_s: float = 2.0,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._heartbeat_timeout_s = heartbeat_timeout_s
        self._connect_timeout_s = connect_timeout_s
        self._ack_timeout_s = ack_timeout_s
        self._clock = clock

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._conn: Any = None
        self._state = TelemetryState()
        self._last_heartbeat_monotonic: float | None = None

        self._cmd_ack_queue: queue.Queue[tuple[int, int]] = queue.Queue()
        self._mission_event_queue: queue.Queue[tuple[str, int]] = queue.Queue()

    def connect(self, endpoint: str = "udp:127.0.0.1:14550") -> CommandResult:
        """Open a MAVLink connection, wait for initial heartbeat, and start listening."""
        self.disconnect()
        try:
            conn = mavutil.mavlink_connection(endpoint)
            heartbeat = conn.wait_heartbeat(timeout=self._connect_timeout_s)
        except Exception as exc:
            return CommandResult(False, "connect", f"MAVLink connection failed: {exc}")

        if heartbeat is None:
            try:
                conn.close()
            except Exception:
                pass
            return CommandResult(
                False,
                "connect",
                f"No heartbeat received from {endpoint} within {self._connect_timeout_s:g}s.",
            )

        self._drain_queue(self._cmd_ack_queue)
        self._drain_queue(self._mission_event_queue)

        with self._lock:
            self._conn = conn
            self._state = TelemetryState(connected=True, mode="UNKNOWN")
            self._last_heartbeat_monotonic = self._clock()

        self.handle_mavlink_message(heartbeat)
        try:
            conn.mav.request_data_stream_send(
                conn.target_system,
                conn.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL,
                4,
                1,
            )
        except Exception:
            pass
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._read_loop,
            name="mavlink-reader",
            daemon=True,
        )
        self._thread.start()
        return CommandResult(True, "connect", f"Connected to MAVLink ({endpoint}).")

    def disconnect(self) -> CommandResult:
        """Stop background reader thread and close the MAVLink socket/port."""
        self._stop_event.set()
        thread = self._thread
        self._thread = None
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)

        with self._lock:
            conn = self._conn
            self._conn = None
            self._last_heartbeat_monotonic = None
            self._state.connected = False
            self._state.armed = False
            self._state.mode = "DISCONNECTED"
            self._state.groundspeed_mps = 0.0
            self._state.mission_current = 0
            self._state.mission_total = 0
            self._state.timestamp_utc = utc_now_iso()

        self._drain_queue(self._cmd_ack_queue)
        self._drain_queue(self._mission_event_queue)

        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass

        return CommandResult(True, "disconnect", "Disconnected from MAVLink.")

    def get_telemetry(self) -> TelemetryState:
        """Return current telemetry snapshot, marking disconnected on heartbeat timeout."""
        with self._lock:
            snapshot = copy.copy(self._state)
            if (
                snapshot.connected
                and self._last_heartbeat_monotonic is not None
                and (self._clock() - self._last_heartbeat_monotonic) > self._heartbeat_timeout_s
            ):
                snapshot.connected = False
            return snapshot

    def arm(self) -> CommandResult:
        """Send MAVLink arm command and wait for COMMAND_ACK."""
        return self._send_command_and_wait(
            "arm",
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            params=(1, 0, 0, 0, 0, 0, 0),
            success_msg="Motors armed.",
        )

    def disarm(self) -> CommandResult:
        """Send MAVLink disarm command and wait for COMMAND_ACK."""
        return self._send_command_and_wait(
            "disarm",
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            params=(0, 0, 0, 0, 0, 0, 0),
            success_msg="Motors disarmed.",
        )

    def takeoff(self, altitude_m: float) -> CommandResult:
        """Switch to GUIDED mode, send MAV_CMD_NAV_TAKEOFF, and wait for COMMAND_ACK."""
        if altitude_m <= 0 or altitude_m > _MAX_TAKEOFF_ALT_M:
            return CommandResult(
                False,
                "takeoff",
                f"Altitude must be between 0 and {_MAX_TAKEOFF_ALT_M:g} m.",
            )

        def _set_guided(conn: Any) -> None:
            with self._lock:
                already_guided = self._state.mode == "GUIDED"
            if not already_guided and hasattr(conn, "set_mode_apm"):
                conn.set_mode_apm("GUIDED")
                deadline = time.monotonic() + 0.6
                while time.monotonic() < deadline:
                    with self._lock:
                        if self._state.mode == "GUIDED":
                            break
                    time.sleep(0.05)

        return self._send_command_and_wait(
            "takeoff",
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            params=(0, 0, 0, 0, 0, 0, float(altitude_m)),
            success_msg=f"Takeoff accepted ({altitude_m:.1f} m).",
            pre_action=_set_guided,
        )

    def land(self) -> CommandResult:
        """Send MAV_CMD_NAV_LAND command and wait for COMMAND_ACK."""
        return self._send_command_and_wait(
            "land",
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            success_msg="Land command accepted.",
        )

    def rtl(self) -> CommandResult:
        """Send MAV_CMD_NAV_RETURN_TO_LAUNCH command and wait for COMMAND_ACK."""
        return self._send_command_and_wait(
            "rtl",
            mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            success_msg="RTL command accepted.",
        )

    def set_speed(self, speed_mps: float) -> CommandResult:
        """Send MAV_CMD_DO_CHANGE_SPEED command and wait for COMMAND_ACK."""
        if speed_mps < _MIN_SPEED_MPS or speed_mps > _MAX_SPEED_MPS:
            return CommandResult(
                False,
                "set_speed",
                f"Speed must be between {_MIN_SPEED_MPS:g} and {_MAX_SPEED_MPS:g} m/s.",
            )
        return self._send_command_and_wait(
            "set_speed",
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            params=(1, float(speed_mps), -1, 0, 0, 0, 0),
            success_msg=f"Target speed set to {speed_mps:.1f} m/s.",
        )

    def set_mode(self, mode: str) -> CommandResult:
        """Switch ArduCopter flight mode via MAV_CMD_DO_SET_MODE and wait for COMMAND_ACK."""
        normalized = mode.strip().upper()
        if normalized not in ALLOWED_FLIGHT_MODES or normalized not in _COPTER_MODE_IDS:
            allowed = ", ".join(ALLOWED_FLIGHT_MODES)
            return CommandResult(
                False,
                "set_mode",
                f"Unsupported mode '{mode}'. Allowed modes: {allowed}.",
            )

        mode_id = _COPTER_MODE_IDS[normalized]
        return self._send_command_and_wait(
            "set_mode",
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            params=(
                float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
                float(mode_id),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ),
            success_msg=f"Flight mode switched to {normalized}.",
        )

    def send_velocity_body(
        self,
        vx_mps: float,
        vy_mps: float,
        vz_mps: float,
        yaw_rate_dps: float,
    ) -> CommandResult:
        """Send SET_POSITION_TARGET_LOCAL_NED velocity + yaw_rate in BODY_OFFSET_NED."""
        values = (vx_mps, vy_mps, vz_mps, yaw_rate_dps)
        if not all(math.isfinite(val) for val in values):
            return CommandResult(False, "send_velocity_body", "Velocity values must be finite numbers.")

        conn, err = self._require_connection("send_velocity_body")
        if err is not None:
            return err

        is_brake = all(val == 0.0 for val in values)
        with self._lock:
            mode = self._state.mode
        if not is_brake and mode != "GUIDED":
            return CommandResult(
                False,
                "send_velocity_body",
                f"Velocity commands require GUIDED mode (current: {mode}).",
            )

        try:
            conn.mav.set_position_target_local_ned_send(
                0,
                conn.target_system,
                conn.target_component,
                mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                _VEL_BODY_TYPE_MASK,
                0.0,
                0.0,
                0.0,
                float(vx_mps),
                float(vy_mps),
                float(vz_mps),
                0.0,
                0.0,
                0.0,
                0.0,
                math.radians(yaw_rate_dps),
            )
            return CommandResult(True, "send_velocity_body", "Body velocity setpoint sent.")
        except Exception as exc:
            return CommandResult(False, "send_velocity_body", f"Failed to send velocity: {exc}")

    def upload_mission(
        self,
        waypoints: list[Waypoint],
        *,
        rtl_on_complete: bool = False,
    ) -> CommandResult:
        """Upload waypoints using the MAVLink mission count/request/ack handshake."""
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

        conn, err = self._require_connection("upload_mission")
        if err is not None:
            return err

        with self._lock:
            home_lat = self._state.lat if self._state.lat != 0.0 else waypoints[0].lat
            home_lon = self._state.lon if self._state.lon != 0.0 else waypoints[0].lon

        total_items = 1 + len(waypoints) + (1 if rtl_on_complete else 0)
        self._drain_queue(self._mission_event_queue)
        try:
            conn.mav.mission_count_send(
                conn.target_system,
                conn.target_component,
                total_items,
            )
        except Exception as exc:
            return CommandResult(False, "upload_mission", f"Failed to send mission count: {exc}")

        deadline = time.monotonic() + self._ack_timeout_s * max(3, total_items + 2)
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return CommandResult(
                    False,
                    "upload_mission",
                    "Timed out during MAVLink mission handshake.",
                )
            try:
                event_kind, value = self._mission_event_queue.get(timeout=remaining)
            except queue.Empty:
                return CommandResult(
                    False,
                    "upload_mission",
                    "Timed out during MAVLink mission handshake.",
                )

            if event_kind == "REQUEST":
                seq = value
                if seq == 0:
                    mav_cmd = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
                    lat_int = int(round(home_lat * 1e7))
                    lon_int = int(round(home_lon * 1e7))
                    alt_m = 0.0
                elif 1 <= seq <= len(waypoints):
                    wp = waypoints[seq - 1]
                    mav_cmd = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
                    lat_int = int(round(wp.lat * 1e7))
                    lon_int = int(round(wp.lon * 1e7))
                    alt_m = float(wp.alt_m)
                elif rtl_on_complete and seq == len(waypoints) + 1:
                    mav_cmd = mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH
                    lat_int = 0
                    lon_int = 0
                    alt_m = 0.0
                else:
                    continue

                try:
                    conn.mav.mission_item_int_send(
                        conn.target_system,
                        conn.target_component,
                        seq,
                        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                        mav_cmd,
                        0,
                        1,
                        0,
                        0,
                        0,
                        0,
                        lat_int,
                        lon_int,
                        alt_m,
                    )
                except Exception as exc:
                    return CommandResult(
                        False,
                        "upload_mission",
                        f"Failed to send waypoint {seq}: {exc}",
                    )
            elif event_kind == "ACK":
                if value == mavutil.mavlink.MAV_MISSION_ACCEPTED:
                    with self._lock:
                        self._state.mission_total = len(waypoints)
                        self._state.mission_current = 0
                        self._state.timestamp_utc = utc_now_iso()
                    return CommandResult(
                        True,
                        "upload_mission",
                        f"Uploaded {len(waypoints)} waypoint(s) via MAVLink.",
                    )
                return CommandResult(
                    False,
                    "upload_mission",
                    f"Vehicle rejected mission (MAV_MISSION_RESULT={value}).",
                )

    def start_mission(self) -> CommandResult:
        """Switch autopilot to AUTO mode, send MAV_CMD_MISSION_START, and wait for ACK."""
        with self._lock:
            has_mission = self._state.mission_total > 0

        conn, err = self._require_connection("start_mission")
        if err is not None:
            return err
        if not has_mission:
            return CommandResult(False, "start_mission", "Upload a mission before starting.")

        def _set_auto(c: Any) -> None:
            if hasattr(c, "set_mode_apm"):
                c.set_mode_apm("AUTO")

        return self._send_command_and_wait(
            "start_mission",
            mavutil.mavlink.MAV_CMD_MISSION_START,
            success_msg="AUTO mission started.",
            pre_action=_set_auto,
        )

    def clear_mission(self) -> CommandResult:
        """Clear mission items on the autopilot and wait for MISSION_ACK."""
        conn, err = self._require_connection("clear_mission")
        if err is not None:
            return err

        self._drain_queue(self._mission_event_queue)
        try:
            conn.mav.mission_clear_all_send(conn.target_system, conn.target_component)
        except Exception as exc:
            return CommandResult(False, "clear_mission", f"Failed to send clear mission: {exc}")

        deadline = time.monotonic() + self._ack_timeout_s
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return CommandResult(False, "clear_mission", "Timed out waiting for MISSION_ACK.")
            try:
                event_kind, value = self._mission_event_queue.get(timeout=remaining)
            except queue.Empty:
                return CommandResult(False, "clear_mission", "Timed out waiting for MISSION_ACK.")

            if event_kind == "ACK":
                if value == mavutil.mavlink.MAV_MISSION_ACCEPTED:
                    with self._lock:
                        self._state.mission_total = 0
                        self._state.mission_current = 0
                        self._state.timestamp_utc = utc_now_iso()
                    return CommandResult(True, "clear_mission", "Mission cleared on MAVLink vehicle.")
                return CommandResult(
                    False,
                    "clear_mission",
                    f"Vehicle rejected mission clear (MAV_MISSION_RESULT={value}).",
                )

    def handle_mavlink_message(self, msg: Any) -> None:
        """Parse a single pymavlink message into TelemetryState or handshake queues."""
        if msg is None:
            return

        msg_type = msg.get_type()
        if not msg_type or msg_type == "BAD_DATA":
            return

        if msg_type == "COMMAND_ACK":
            self._cmd_ack_queue.put_nowait((int(msg.command), int(msg.result)))
            return
        if msg_type in {"MISSION_REQUEST_INT", "MISSION_REQUEST"}:
            self._mission_event_queue.put_nowait(("REQUEST", int(msg.seq)))
            return
        if msg_type == "MISSION_ACK":
            self._mission_event_queue.put_nowait(("ACK", int(msg.type)))
            return

        with self._lock:
            if msg_type == "HEARTBEAT":
                if getattr(msg, "type", None) == mavutil.mavlink.MAV_TYPE_GCS:
                    return
                self._state.connected = True
                self._state.armed = bool(
                    msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )
                self._state.mode = mavutil.mode_string_v10(msg)
                self._last_heartbeat_monotonic = self._clock()
            elif msg_type == "GLOBAL_POSITION_INT":
                self._state.lat = round(msg.lat / 1e7, 7)
                self._state.lon = round(msg.lon / 1e7, 7)
                self._state.alt_rel_m = round(msg.relative_alt / 1000.0, 3)
                if getattr(msg, "hdg", 65535) != 65535:
                    self._state.heading_deg = round(msg.hdg / 100.0, 1)
            elif msg_type == "ATTITUDE":
                roll_rad = float(msg.roll)
                pitch_rad = float(msg.pitch)
                if math.isfinite(roll_rad):
                    self._state.roll_deg = round(math.degrees(roll_rad), 1)
                if math.isfinite(pitch_rad):
                    self._state.pitch_deg = round(math.degrees(pitch_rad), 1)
            elif msg_type == "VFR_HUD":
                gs = float(msg.groundspeed)
                hdg = float(msg.heading)
                climb = float(getattr(msg, "climb", 0.0))
                if math.isfinite(gs):
                    self._state.groundspeed_mps = round(gs, 2)
                if math.isfinite(hdg):
                    self._state.heading_deg = round(hdg, 1)
                if math.isfinite(climb):
                    self._state.climb_rate_mps = round(climb, 2)
            elif msg_type == "SYS_STATUS":
                if msg.voltage_battery != 65535:
                    self._state.voltage_v = round(msg.voltage_battery / 1000.0, 2)
                if msg.battery_remaining >= 0:
                    self._state.battery_pct = float(msg.battery_remaining)
            elif msg_type == "GPS_RAW_INT":
                if msg.satellites_visible != 255:
                    self._state.gps_satellites = int(msg.satellites_visible)
            elif msg_type == "MISSION_CURRENT":
                seq = int(msg.seq)
                self._state.mission_current = (
                    min(seq, self._state.mission_total) if self._state.mission_total > 0 else 0
                )
            elif msg_type == "STATUSTEXT":
                raw = getattr(msg, "text", "")
                if isinstance(raw, bytes):
                    cleaned = raw.decode("utf-8", errors="replace")
                else:
                    cleaned = str(raw)
                cleaned = cleaned.replace("\x00", "").strip()
                if not cleaned:
                    return
                self._state.status_text = cleaned
            else:
                return

            self._state.timestamp_utc = utc_now_iso()

    def _require_connection(self, command: str) -> tuple[Any, CommandResult | None]:
        snapshot = self.get_telemetry()
        with self._lock:
            conn = self._conn
        if not snapshot.connected or conn is None:
            return None, CommandResult(False, command, "MAVLink drone is not connected.")
        return conn, None

    def _send_command_and_wait(
        self,
        command_name: str,
        mav_cmd: int,
        *,
        params: tuple[float, float, float, float, float, float, float] = (0, 0, 0, 0, 0, 0, 0),
        success_msg: str,
        pre_action: Callable[[Any], None] | None = None,
    ) -> CommandResult:
        conn, err = self._require_connection(command_name)
        if err is not None:
            return err

        self._drain_queue(self._cmd_ack_queue)
        try:
            if pre_action is not None:
                pre_action(conn)
            conn.mav.command_long_send(
                conn.target_system,
                conn.target_component,
                mav_cmd,
                0,
                *params,
            )
        except Exception as exc:
            return CommandResult(False, command_name, f"Failed to send {command_name}: {exc}")

        accepted, result_code = self._wait_command_ack(mav_cmd)
        if accepted:
            return CommandResult(True, command_name, success_msg)
        if result_code is None:
            return CommandResult(
                False,
                command_name,
                f"Timed out waiting for {command_name} COMMAND_ACK.",
            )
        return CommandResult(
            False,
            command_name,
            f"Vehicle rejected {command_name} (MAV_RESULT={result_code}).",
        )

    def _wait_command_ack(self, expected_cmd: int) -> tuple[bool, int | None]:
        deadline = time.monotonic() + self._ack_timeout_s
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False, None
            try:
                cmd_id, result = self._cmd_ack_queue.get(timeout=remaining)
            except queue.Empty:
                return False, None
            if cmd_id == expected_cmd:
                return result == mavutil.mavlink.MAV_RESULT_ACCEPTED, result

    @staticmethod
    def _drain_queue(q: queue.Queue[Any]) -> None:
        while True:
            try:
                q.get_nowait()
            except queue.Empty:
                break

    def _read_loop(self) -> None:
        while not self._stop_event.is_set():
            with self._lock:
                conn = self._conn
            if conn is None:
                break
            try:
                msg = conn.recv_match(blocking=True, timeout=0.5)
            except Exception:
                time.sleep(0.1)
                continue
            if msg is not None:
                self.handle_mavlink_message(msg)
