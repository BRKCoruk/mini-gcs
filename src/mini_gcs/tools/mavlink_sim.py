from __future__ import annotations

import argparse
import os
import socket
import threading
import time
from typing import Any

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil

from mini_gcs.core.mock_drone import MockDroneAdapter
from mini_gcs.core.models import CommandResult, TelemetryState, Waypoint

# Legacy Phase 1 UDP demo simulator only; Phase 2+ tests must use real SITL/hardware or record-replay.
UI_DEMO_ONLY = True

_ARDUPILOT_MODE_NUMBERS: dict[str, int] = {
    "STABILIZE": 0,
    "AUTO": 3,
    "GUIDED": 4,
    "LOITER": 5,
    "RTL": 6,
    "LAND": 9,
}


class MavlinkUdpSimulator:
    """Local MAVLink v2 UDP simulator backed by MockDroneAdapter."""

    def __init__(
        self,
        *,
        host: str = "127.0.0.1",
        port: int = 14550,
        tick_interval_s: float = 0.2,
        initial_battery_pct: float = 100.0,
    ) -> None:
        self._host = host
        self._port = port
        self._tick_interval_s = tick_interval_s

        self._drone = MockDroneAdapter(
            auto_tick=False,
            initial_battery_pct=initial_battery_pct,
        )
        self._conn: Any = None
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._start_monotonic = time.monotonic()

        self._pending_count = 0
        self._pending_received = 0
        self._pending_rtl = False
        self._pending_items: dict[int, Waypoint] = {}

    def start(self) -> None:
        """Connect the underlying mock drone and start the MAVLink UDP loop."""
        self.stop()
        self._drone.connect("mavlink-sim://local")
        self._conn = _create_udp_out_connection(self._host, self._port)
        self._start_monotonic = time.monotonic()
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._loop,
            name="mavlink-udp-sim",
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        """Stop the simulator thread and close its UDP socket."""
        self._stop_event.set()
        thread = self._thread
        self._thread = None
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:
                pass
            self._conn = None
        self._drone.disconnect()

    def _loop(self) -> None:
        next_telemetry = time.monotonic()
        last_step = next_telemetry

        while not self._stop_event.is_set():
            self._drain_incoming()

            now = time.monotonic()
            if now >= next_telemetry:
                dt = max(0.01, now - last_step)
                last_step = now
                self._drone.step(dt)
                self._send_telemetry(self._drone.get_telemetry())
                next_telemetry = now + self._tick_interval_s

            time.sleep(0.02)

    def _drain_incoming(self) -> None:
        conn = self._conn
        if conn is None:
            return

        for _ in range(32):
            try:
                msg = conn.recv_match(blocking=False)
            except (ConnectionResetError, OSError):
                return
            if msg is None:
                return
            self._handle_incoming(msg)

    def _handle_incoming(self, msg: Any) -> None:
        conn = self._conn
        if conn is None:
            return

        msg_type = msg.get_type()
        if msg_type == "COMMAND_LONG":
            res = self._dispatch_command_long(msg)
            mav_result = (
                mavutil.mavlink.MAV_RESULT_ACCEPTED
                if res.ok
                else mavutil.mavlink.MAV_RESULT_DENIED
            )
            try:
                conn.mav.command_ack_send(int(msg.command), mav_result)
                if not res.ok:
                    conn.mav.statustext_send(
                        mavutil.mavlink.MAV_SEVERITY_WARNING,
                        res.message.encode("utf-8")[:50],
                    )
            except OSError:
                pass
            return

        if msg_type == "MISSION_CLEAR_ALL":
            res = self._drone.clear_mission()
            self._pending_count = 0
            self._pending_received = 0
            self._pending_rtl = False
            self._pending_items = {}
            ack = (
                mavutil.mavlink.MAV_MISSION_ACCEPTED
                if res.ok
                else mavutil.mavlink.MAV_MISSION_ERROR
            )
            try:
                conn.mav.mission_ack_send(msg.get_srcSystem(), msg.get_srcComponent(), ack)
            except OSError:
                pass
            return

        if msg_type == "MISSION_COUNT":
            count = int(msg.count)
            if count <= 0:
                try:
                    conn.mav.mission_ack_send(
                        msg.get_srcSystem(),
                        msg.get_srcComponent(),
                        mavutil.mavlink.MAV_MISSION_ERROR,
                    )
                except OSError:
                    pass
                return
            self._pending_count = count
            self._pending_received = 0
            self._pending_rtl = False
            self._pending_items = {}
            try:
                conn.mav.mission_request_int_send(msg.get_srcSystem(), msg.get_srcComponent(), 0)
            except OSError:
                pass
            return

        if msg_type == "MISSION_ITEM_INT" and self._pending_count > 0:
            seq = int(msg.seq)
            if 0 <= seq < self._pending_count:
                self._pending_received += 1
                if seq == 0:
                    pass  # ArduPilot convention: seq 0 is Home location
                elif int(msg.command) == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
                    self._pending_rtl = True
                else:
                    self._pending_items[seq] = Waypoint(
                        lat=round(msg.x / 1e7, 7),
                        lon=round(msg.y / 1e7, 7),
                        alt_m=float(msg.z),
                    )
            if self._pending_received < self._pending_count:
                next_seq = self._pending_received
                try:
                    conn.mav.mission_request_int_send(
                        msg.get_srcSystem(),
                        msg.get_srcComponent(),
                        next_seq,
                    )
                except OSError:
                    pass
            else:
                ordered = [self._pending_items[i] for i in sorted(self._pending_items)]
                rtl_flag = self._pending_rtl
                self._pending_count = 0
                self._pending_received = 0
                self._pending_rtl = False
                self._pending_items = {}
                res = self._drone.upload_mission(ordered, rtl_on_complete=rtl_flag)
                ack = (
                    mavutil.mavlink.MAV_MISSION_ACCEPTED
                    if res.ok
                    else mavutil.mavlink.MAV_MISSION_ERROR
                )
                try:
                    conn.mav.mission_ack_send(msg.get_srcSystem(), msg.get_srcComponent(), ack)
                except OSError:
                    pass

    def _dispatch_command_long(self, msg: Any) -> CommandResult:
        cmd = int(msg.command)
        if cmd == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            return self._drone.arm() if int(round(msg.param1)) == 1 else self._drone.disarm()
        if cmd == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
            alt = float(msg.param7) if float(msg.param7) > 0 else 10.0
            return self._drone.takeoff(alt)
        if cmd == mavutil.mavlink.MAV_CMD_NAV_LAND:
            return self._drone.land()
        if cmd == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
            return self._drone.rtl()
        if cmd == mavutil.mavlink.MAV_CMD_MISSION_START:
            return self._drone.start_mission()
        if cmd == mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED:
            return self._drone.set_speed(float(msg.param2))
        return CommandResult(False, f"cmd_{cmd}", "Unsupported MAVLink command.")

    def _send_telemetry(self, state: TelemetryState) -> None:
        conn = self._conn
        if conn is None:
            return

        boot_ms = int((time.monotonic() - self._start_monotonic) * 1000)
        base_mode = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if state.armed:
            base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        custom_mode = _ARDUPILOT_MODE_NUMBERS.get(state.mode, 0)

        lat_int = int(round(state.lat * 1e7))
        lon_int = int(round(state.lon * 1e7))
        alt_rel_mm = int(round(state.alt_rel_m * 1000))
        alt_msl_mm = int(round((500.0 + state.alt_rel_m) * 1000))
        hdg_cdeg = int(round(state.heading_deg * 100)) % 36000

        try:
            conn.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode,
                custom_mode,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            )
            conn.mav.global_position_int_send(
                boot_ms,
                lat_int,
                lon_int,
                alt_msl_mm,
                alt_rel_mm,
                0,
                0,
                0,
                hdg_cdeg,
            )
            conn.mav.vfr_hud_send(
                state.groundspeed_mps,
                state.groundspeed_mps,
                int(round(state.heading_deg)) % 360,
                50 if state.armed else 0,
                state.alt_rel_m,
                0.0,
            )
            conn.mav.sys_status_send(
                0,
                0,
                0,
                0,
                int(round(state.voltage_v * 1000)),
                -1,
                int(round(state.battery_pct)),
                0,
                0,
                0,
                0,
                0,
                0,
            )
            conn.mav.gps_raw_int_send(
                boot_ms * 1000,
                3,
                lat_int,
                lon_int,
                alt_msl_mm,
                100,
                100,
                int(round(state.groundspeed_mps * 100)),
                hdg_cdeg,
                state.gps_satellites,
            )
            if state.mission_total > 0:
                conn.mav.mission_current_send(state.mission_current)
        except OSError:
            pass


def _create_udp_out_connection(host: str, port: int) -> Any:
    """Create a udpout MAVLink connection bound to an ephemeral local port on Windows."""
    conn = mavutil.mavlink_connection(
        f"udpout:{host}:{port}",
        source_system=1,
        source_component=1,
    )
    if os.name == "nt":
        # pymavlink binds udpout to the destination port on Windows, colliding with local GCS.
        bind_ip = "127.0.0.1" if host in {"127.0.0.1", "localhost"} else "0.0.0.0"
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((bind_ip, 0))
        sock.setblocking(False)
        conn.port.close()
        conn.port = sock
        conn.fd = sock.fileno()
    return conn


def main() -> None:
    """Run the local MAVLink v2 UDP simulator from the command line."""
    parser = argparse.ArgumentParser(description="Local MAVLink v2 UDP Test Simulator")
    parser.add_argument("--host", default="127.0.0.1", help="Target GCS host (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=14550, help="Target GCS UDP port (default: 14550)")
    parser.add_argument(
        "--battery",
        type=float,
        default=100.0,
        help="Initial simulated battery percentage (default: 100.0)",
    )
    args = parser.parse_args()

    sim = MavlinkUdpSimulator(
        host=args.host,
        port=args.port,
        initial_battery_pct=args.battery,
    )
    sim.start()
    print(f"MAVLink UDP simulator streaming to {args.host}:{args.port} (Ctrl+C to stop)")
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        sim.stop()


if __name__ == "__main__":
    main()
