import math

import pytest
from pymavlink import mavutil

from mini_gcs.core.mavlink_drone import MavlinkDroneAdapter
from mini_gcs.core.models import Waypoint


class FakeMessage:
    def __init__(self, msg_type: str, **kwargs: object) -> None:
        self._msg_type = msg_type
        for key, value in kwargs.items():
            setattr(self, key, value)

    def get_type(self) -> str:
        return self._msg_type


def test_mavlink_message_parsing_updates_telemetry() -> None:
    now = [100.0]
    adapter = MavlinkDroneAdapter(heartbeat_timeout_s=3.0, clock=lambda: now[0])

    # ArduCopter GUIDED mode = custom_mode 4
    hb = FakeMessage(
        "HEARTBEAT",
        type=mavutil.mavlink.MAV_TYPE_QUADROTOR,
        autopilot=mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
        base_mode=(
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            | mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        ),
        custom_mode=4,
    )
    adapter.handle_mavlink_message(hb)

    # GCS heartbeat should be ignored
    gcs_hb = FakeMessage(
        "HEARTBEAT",
        type=mavutil.mavlink.MAV_TYPE_GCS,
        autopilot=mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        base_mode=0,
        custom_mode=0,
    )
    adapter.handle_mavlink_message(gcs_hb)

    adapter.handle_mavlink_message(
        FakeMessage(
            "GLOBAL_POSITION_INT",
            lat=401281000,
            lon=329951000,
            relative_alt=15450,
            hdg=18250,
        )
    )
    adapter.handle_mavlink_message(FakeMessage("VFR_HUD", groundspeed=7.25, heading=183))
    adapter.handle_mavlink_message(
        FakeMessage("SYS_STATUS", voltage_battery=15850, battery_remaining=84)
    )
    adapter.handle_mavlink_message(FakeMessage("GPS_RAW_INT", satellites_visible=14))

    state = adapter.get_telemetry()
    assert state.connected is True
    assert state.armed is True
    assert state.mode == "GUIDED"
    assert state.lat == 40.1281
    assert state.lon == 32.9951
    assert state.alt_rel_m == 15.45
    assert state.groundspeed_mps == 7.25
    assert state.heading_deg == 183.0
    assert state.voltage_v == 15.85
    assert state.battery_pct == 84.0
    assert state.gps_satellites == 14


def test_mavlink_heartbeat_timeout_marks_disconnected() -> None:
    now = [10.0]
    adapter = MavlinkDroneAdapter(heartbeat_timeout_s=3.0, clock=lambda: now[0])
    adapter.handle_mavlink_message(
        FakeMessage(
            "HEARTBEAT",
            type=mavutil.mavlink.MAV_TYPE_QUADROTOR,
            autopilot=mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            custom_mode=0,
        )
    )

    assert adapter.get_telemetry().connected is True
    now[0] = 13.5
    assert adapter.get_telemetry().connected is False


def test_mavlink_commands_rejected_when_disconnected() -> None:
    adapter = MavlinkDroneAdapter()
    for result in (
        adapter.arm(),
        adapter.disarm(),
        adapter.takeoff(10.0),
        adapter.land(),
        adapter.rtl(),
        adapter.set_speed(8.0),
        adapter.upload_mission([Waypoint(lat=40.1282, lon=32.9952, alt_m=10.0)]),
        adapter.start_mission(),
        adapter.clear_mission(),
    ):
        assert not result.ok


def test_mavlink_mission_current_updates_state() -> None:
    adapter = MavlinkDroneAdapter()
    adapter._state.mission_total = 3
    adapter.handle_mavlink_message(FakeMessage("MISSION_CURRENT", seq=2))
    assert adapter.get_telemetry().mission_current == 2


def test_mavlink_statustext_bytes_parsed_cleanly() -> None:
    adapter = MavlinkDroneAdapter()
    adapter.handle_mavlink_message(
        FakeMessage("STATUSTEXT", text=b"PreArm: Need 3D Fix\x00\x00\x00")
    )
    assert adapter.get_telemetry().status_text == "PreArm: Need 3D Fix"


class _FakeMavSender:
    def __init__(self) -> None:
        self.sent_calls: list[tuple[object, ...]] = []

    def set_position_target_local_ned_send(self, *args: object) -> None:
        self.sent_calls.append(args)


class _FakeConn:
    target_system = 1
    target_component = 1

    def __init__(self) -> None:
        self.mav = _FakeMavSender()


def test_mavlink_send_velocity_body_encoding_and_guards() -> None:
    adapter = MavlinkDroneAdapter()
    # Rejected when disconnected
    assert not adapter.send_velocity_body(1.0, 0.0, 0.0, 10.0).ok
    # Rejected on non-finite inputs
    assert not adapter.send_velocity_body(float("nan"), 0.0, 0.0, 0.0).ok

    fake_conn = _FakeConn()
    adapter._conn = fake_conn
    adapter._state.connected = True
    adapter._state.mode = "AUTO"

    # Non-zero velocity rejected outside GUIDED, zero brake permitted
    assert not adapter.send_velocity_body(1.0, 0.0, 0.0, 10.0).ok
    assert adapter.send_velocity_body(0.0, 0.0, 0.0, 0.0).ok

    adapter._state.mode = "GUIDED"
    res = adapter.send_velocity_body(1.2, -0.3, 0.4, 20.0)
    assert res.ok
    last_call = fake_conn.mav.sent_calls[-1]
    assert last_call[3] == mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED
    assert last_call[4] == 0x05C7
    assert last_call[8:11] == (1.2, -0.3, 0.4)
    assert last_call[15] == pytest.approx(math.radians(20.0))

