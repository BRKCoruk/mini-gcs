from mini_gcs.core.mock_drone import MockDroneAdapter
from mini_gcs.core.models import Waypoint


def test_disconnected_rejects_flight_commands() -> None:
    drone = MockDroneAdapter(auto_tick=False)
    for result in (
        drone.arm(),
        drone.disarm(),
        drone.takeoff(10.0),
        drone.land(),
        drone.rtl(),
    ):
        assert not result.ok


def test_takeoff_requires_arm_and_valid_altitude() -> None:
    drone = MockDroneAdapter(auto_tick=False)
    assert drone.connect().ok

    assert not drone.takeoff(10.0).ok
    assert drone.arm().ok
    assert not drone.takeoff(0.0).ok
    assert not drone.takeoff(150.0).ok
    assert drone.takeoff(10.0).ok


def test_full_flight_climb_patrol_disarm_guard_and_land() -> None:
    drone = MockDroneAdapter(auto_tick=False, home_lat=40.1281, home_lon=32.9951)
    drone.connect()
    drone.arm()
    assert drone.takeoff(10.0).ok

    # Climb for 5 seconds at 2.5 m/s -> reaches 10.0 m
    for _ in range(10):
        drone.step(0.5)

    climbed = drone.get_telemetry()
    assert climbed.alt_rel_m == 10.0
    assert climbed.armed is True
    assert climbed.mode == "GUIDED"
    assert not drone.disarm().ok

    # Patrol for a few seconds -> drone moves horizontally away from home
    for _ in range(10):
        drone.step(0.5)

    patrolling = drone.get_telemetry()
    assert patrolling.groundspeed_mps > 0.0
    assert (patrolling.lat, patrolling.lon) != (40.1281, 32.9951)
    assert patrolling.battery_pct < 100.0

    # Land vertically -> touches down and auto-disarms
    assert drone.land().ok
    for _ in range(20):
        drone.step(0.5)

    landed = drone.get_telemetry()
    assert landed.alt_rel_m == 0.0
    assert landed.armed is False
    assert landed.mode == "STABILIZE"
    assert landed.groundspeed_mps == 0.0


def test_rtl_returns_home_and_lands() -> None:
    drone = MockDroneAdapter(auto_tick=False, home_lat=40.1281, home_lon=32.9951)
    drone.connect()
    drone.arm()
    drone.takeoff(12.0)

    for _ in range(25):
        drone.step(0.5)

    assert drone.rtl().ok
    for _ in range(40):
        drone.step(0.5)

    final_state = drone.get_telemetry()
    assert final_state.alt_rel_m == 0.0
    assert final_state.armed is False
    assert final_state.mode == "STABILIZE"
    assert abs(final_state.lat - 40.1281) < 1e-5
    assert abs(final_state.lon - 32.9951) < 1e-5


def test_auto_mission_flies_waypoints_and_clears() -> None:
    drone = MockDroneAdapter(auto_tick=False, home_lat=40.1281, home_lon=32.9951)
    drone.connect()

    # Empty mission rejected; armed required before start
    assert not drone.upload_mission([]).ok
    waypoints = [
        Waypoint(lat=40.1283, lon=32.9951, alt_m=10.0),
        Waypoint(lat=40.1283, lon=32.9954, alt_m=15.0),
        Waypoint(lat=40.1281, lon=32.9954, alt_m=12.0),
    ]
    assert drone.upload_mission(waypoints).ok
    assert drone.get_telemetry().mission_total == 3
    assert not drone.start_mission().ok  # not armed yet

    drone.arm()
    assert drone.start_mission().ok
    assert drone.get_telemetry().mode == "AUTO"
    assert drone.get_telemetry().mission_current == 1

    # Simulate flight through all 3 waypoints
    for _ in range(80):
        drone.step(0.5)
        if drone.get_telemetry().mode == "LOITER":
            break

    done = drone.get_telemetry()
    assert done.mode == "LOITER"
    assert done.groundspeed_mps == 0.0
    assert abs(done.lat - 40.1281) < 5e-4
    assert abs(done.lon - 32.9954) < 5e-4
    assert abs(done.alt_rel_m - 12.0) < 0.6

    assert drone.clear_mission().ok
    cleared = drone.get_telemetry()
    assert cleared.mission_total == 0
    assert cleared.mission_current == 0


def test_set_speed_updates_flight_groundspeed() -> None:
    drone = MockDroneAdapter(auto_tick=False)
    drone.connect()

    assert not drone.set_speed(0.5).ok
    assert not drone.set_speed(30.0).ok
    assert drone.set_speed(10.0).ok

    drone.arm()
    drone.takeoff(5.0)
    for _ in range(10):
        drone.step(0.5)

    assert drone.get_telemetry().groundspeed_mps == 10.0


def test_auto_mission_with_rtl_on_complete_returns_home_and_lands() -> None:
    drone = MockDroneAdapter(auto_tick=False, home_lat=40.1281, home_lon=32.9951)
    drone.connect()
    drone.arm()

    waypoints = [Waypoint(lat=40.1284, lon=32.9951, alt_m=10.0)]
    res = drone.upload_mission(waypoints, rtl_on_complete=True)
    assert res.ok
    assert "RTL on complete" in res.message

    assert drone.start_mission().ok
    for _ in range(80):
        drone.step(0.5)
        state = drone.get_telemetry()
        if not state.armed and state.alt_rel_m == 0.0:
            break

    final_state = drone.get_telemetry()
    assert final_state.alt_rel_m == 0.0
    assert final_state.armed is False
    assert abs(final_state.lat - 40.1281) < 1e-5
    assert abs(final_state.lon - 32.9951) < 1e-5


def test_initial_battery_pct_sets_starting_charge_and_voltage() -> None:
    drone = MockDroneAdapter(auto_tick=False, initial_battery_pct=15.0)
    drone.connect()
    state = drone.get_telemetry()
    assert state.battery_pct == 15.0
    assert state.voltage_v == 14.42



