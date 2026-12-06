import time

from mini_gcs.core.mavlink_drone import MavlinkDroneAdapter
from mini_gcs.core.models import Waypoint
from mini_gcs.tools.mavlink_sim import MavlinkUdpSimulator


def _wait_until(predicate, timeout_s: float = 3.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.05)
    return False


def test_mavlink_udp_end_to_end_handshake_and_mission() -> None:
    sim = MavlinkUdpSimulator(host="127.0.0.1", port=14560, tick_interval_s=0.1)
    adapter = MavlinkDroneAdapter(
        heartbeat_timeout_s=3.0,
        connect_timeout_s=5.0,
        ack_timeout_s=2.0,
    )

    sim.start()
    try:
        time.sleep(0.15)
        conn_res = adapter.connect("udp:127.0.0.1:14560")
        assert conn_res.ok, conn_res.message

        assert _wait_until(
            lambda: (
                adapter.get_telemetry().lat != 0.0
                and adapter.get_telemetry().gps_satellites == 12
                and adapter.get_telemetry().battery_pct > 0.0
            )
        )

        # Takeoff before arming must be rejected by real COMMAND_ACK and emit STATUSTEXT
        rejected_takeoff = adapter.takeoff(10.0)
        assert not rejected_takeoff.ok
        assert _wait_until(lambda: "Arm motors" in adapter.get_telemetry().status_text)

        # Arm via real COMMAND_ACK
        assert adapter.arm().ok
        assert _wait_until(lambda: adapter.get_telemetry().armed is True)

        # Speed command via real MAV_CMD_DO_CHANGE_SPEED + COMMAND_ACK
        speed_res = adapter.set_speed(9.5)
        assert speed_res.ok, speed_res.message

        # Mission handshake: MISSION_COUNT -> MISSION_REQUEST_INT -> MISSION_ITEM_INT -> MISSION_ACK
        waypoints = [
            Waypoint(lat=40.1283, lon=32.9951, alt_m=10.0),
            Waypoint(lat=40.1283, lon=32.9954, alt_m=12.0),
        ]
        upload_res = adapter.upload_mission(waypoints)
        assert upload_res.ok, upload_res.message
        assert adapter.get_telemetry().mission_total == 2

        # Start mission -> AUTO mode and altitude climb
        start_res = adapter.start_mission()
        assert start_res.ok, start_res.message
        assert _wait_until(
            lambda: (
                adapter.get_telemetry().mode == "AUTO"
                and adapter.get_telemetry().alt_rel_m > 0.5
            ),
            timeout_s=3.0,
        )

        # Clear mission via MISSION_ACK
        clear_res = adapter.clear_mission()
        assert clear_res.ok, clear_res.message
        assert adapter.get_telemetry().mission_total == 0

        # RTL via COMMAND_ACK
        rtl_res = adapter.rtl()
        assert rtl_res.ok, rtl_res.message
        assert _wait_until(lambda: adapter.get_telemetry().mode == "RTL")
    finally:
        adapter.disconnect()
        sim.stop()
