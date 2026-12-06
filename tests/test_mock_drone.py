from mini_gcs.core.mock_drone import MockDroneAdapter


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
