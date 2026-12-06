from __future__ import annotations

import csv
import time
from pathlib import Path

from mini_gcs.core.models import CommandResult, TelemetryState
from mini_gcs.guidance import GuidanceConfig, GuidanceEngine
from mini_gcs.tools.sample_video import generate_demo_video
from mini_gcs.vision import BoundingBox, TargetDetection, VisionPipeline, VisionState


def _wait_until(predicate, timeout_s: float = 3.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def _ok_telemetry(**overrides) -> TelemetryState:
    base = TelemetryState(
        connected=True,
        armed=True,
        mode="GUIDED",
        alt_rel_m=10.0,
        battery_pct=90.0,
    )
    for k, v in overrides.items():
        setattr(base, k, v)
    return base


def _ok_vision(offset_x: float = 0.5, offset_y: float = -0.3) -> VisionState:
    return VisionState(
        active=True,
        target_locked=True,
        detections=[
            TargetDetection(
                label="red",
                confidence=0.9,
                bbox=BoundingBox(100, 100, 40, 40),
                offset_x=offset_x,
                offset_y=offset_y,
                area_ratio=0.02,
            )
        ],
    )


def test_engine_start_interlocks_block_unsafe_states(tmp_path: Path) -> None:
    sent: list[tuple[float, float, float, float]] = []
    telemetry = _ok_telemetry()
    vision = _ok_vision()

    engine = GuidanceEngine(
        telemetry_provider=lambda: telemetry,
        vision_provider=lambda: vision,
        velocity_sender=lambda vx, vy, vz, yr: sent.append((vx, vy, vz, yr))
        or CommandResult(True, "send_velocity_body", "ok"),
        logs_dir=tmp_path / "logs",
    )

    cases = [
        (_ok_telemetry(connected=False), _ok_vision()),
        (_ok_telemetry(armed=False), _ok_vision()),
        (_ok_telemetry(mode="AUTO"), _ok_vision()),
        (_ok_telemetry(alt_rel_m=1.2), _ok_vision()),
        (_ok_telemetry(alt_rel_m=55.0), _ok_vision()),
        (_ok_telemetry(battery_pct=15.0), _ok_vision()),
        (_ok_telemetry(), VisionState(active=False)),
    ]
    for bad_t, bad_v in cases:
        telemetry = bad_t
        vision = bad_v
        res = engine.start()
        assert not res.ok
        assert not engine.get_state().active

    assert sent == []


def test_engine_closed_loop_with_real_avi_vision_and_csv_logging(tmp_path: Path) -> None:
    avi_path = generate_demo_video(tmp_path / "track.avi", num_frames=24)
    logs_dir = tmp_path / "logs"
    vision = VisionPipeline(logs_dir=logs_dir)
    sent: list[tuple[float, float, float, float]] = []

    res_vis = vision.start(str(avi_path), "red", loop_file=True, pace_file=False)
    assert res_vis.ok
    try:
        assert _wait_until(lambda: vision.get_state().target_locked, timeout_s=3.0)
        telemetry = _ok_telemetry(alt_rel_m=10.0)
        engine = GuidanceEngine(
            telemetry_provider=lambda: telemetry,
            vision_provider=vision.get_state,
            velocity_sender=lambda vx, vy, vz, yr: sent.append((vx, vy, vz, yr))
            or CommandResult(True, "send_velocity_body", "ok"),
            logs_dir=logs_dir,
        )
        start_res = engine.start(GuidanceConfig(camera_mount="forward", loop_hz=30.0))
        assert start_res.ok

        assert _wait_until(
            lambda: engine.get_state().status == "TRACKING" and engine.get_state().commands_sent >= 5,
            timeout_s=3.0,
        )
        stop_res = engine.stop(reason="Test bitti")
        assert stop_res.ok
    finally:
        vision.stop()

    assert any(abs(vx) > 0.01 or abs(yr) > 0.5 for vx, _, _, yr in sent)
    assert sent[-1] == (0.0, 0.0, 0.0, 0.0)

    csv_files = list(logs_dir.glob("guidance_*.csv"))
    assert len(csv_files) == 1
    with csv_files[0].open("r", encoding="utf-8") as handle:
        rows = list(csv.reader(handle))
    assert rows[0][0] == "timestamp"
    assert any(row[1] == "TRACKING" for row in rows[1:])


def test_engine_failsafes_pilot_mode_lost_target_and_low_battery(tmp_path: Path) -> None:
    # 1. Pilot switches mode to LAND -> immediate brake and stop
    sent_mode: list[tuple[float, float, float, float]] = []
    t_state = _ok_telemetry()
    v_state = _ok_vision()
    eng_mode = GuidanceEngine(
        telemetry_provider=lambda: t_state,
        vision_provider=lambda: v_state,
        velocity_sender=lambda vx, vy, vz, yr: sent_mode.append((vx, vy, vz, yr))
        or CommandResult(True, "send_velocity_body", "ok"),
        logs_dir=tmp_path / "logs1",
    )
    assert eng_mode.start(GuidanceConfig(loop_hz=30.0)).ok
    assert _wait_until(lambda: eng_mode.get_state().status == "TRACKING", timeout_s=2.0)

    t_state = _ok_telemetry(mode="LAND")
    assert _wait_until(lambda: not eng_mode.get_state().active, timeout_s=2.0)
    assert eng_mode.get_state().status == "STOPPED"
    assert "pilot" in (eng_mode.get_state().stop_reason or "").lower()
    assert sent_mode[-1] == (0.0, 0.0, 0.0, 0.0)

    # 2. Target lost -> HOLD with brake, then STOPPED after timeout
    sent_lost: list[tuple[float, float, float, float]] = []
    t_lost = _ok_telemetry()
    v_lost = _ok_vision()
    eng_lost = GuidanceEngine(
        telemetry_provider=lambda: t_lost,
        vision_provider=lambda: v_lost,
        velocity_sender=lambda vx, vy, vz, yr: sent_lost.append((vx, vy, vz, yr))
        or CommandResult(True, "send_velocity_body", "ok"),
        logs_dir=tmp_path / "logs2",
    )
    assert eng_lost.start(GuidanceConfig(loop_hz=30.0, target_lost_timeout_s=0.15)).ok
    assert _wait_until(lambda: eng_lost.get_state().status == "TRACKING", timeout_s=2.0)

    v_lost = VisionState(active=True, target_locked=False, detections=[])
    assert _wait_until(lambda: not eng_lost.get_state().active, timeout_s=2.0)
    assert eng_lost.get_state().status == "STOPPED"
    assert "kayıp" in (eng_lost.get_state().stop_reason or "").lower()
    assert sent_lost[-1] == (0.0, 0.0, 0.0, 0.0)

    # 3. Low battery + vision stopped fail-safe
    sent_bat: list[tuple[float, float, float, float]] = []
    t_bat = _ok_telemetry()
    v_bat = _ok_vision()
    eng_bat = GuidanceEngine(
        telemetry_provider=lambda: t_bat,
        vision_provider=lambda: v_bat,
        velocity_sender=lambda vx, vy, vz, yr: sent_bat.append((vx, vy, vz, yr))
        or CommandResult(True, "send_velocity_body", "ok"),
        logs_dir=tmp_path / "logs3",
    )
    assert eng_bat.start(GuidanceConfig(loop_hz=30.0)).ok
    assert _wait_until(lambda: eng_bat.get_state().status == "TRACKING", timeout_s=2.0)
    t_bat = _ok_telemetry(battery_pct=18.0)
    assert _wait_until(lambda: not eng_bat.get_state().active, timeout_s=2.0)
    assert eng_bat.get_state().status == "STOPPED"
    assert sent_bat[-1] == (0.0, 0.0, 0.0, 0.0)

    # 4. Vision stops + stale frozen vision frame + velocity sender rejection
    sent_vis: list[tuple[float, float, float, float]] = []
    t_vis = _ok_telemetry()
    v_vis = _ok_vision()
    eng_vis = GuidanceEngine(
        telemetry_provider=lambda: t_vis,
        vision_provider=lambda: v_vis,
        velocity_sender=lambda vx, vy, vz, yr: sent_vis.append((vx, vy, vz, yr))
        or CommandResult(True, "send_velocity_body", "ok"),
        logs_dir=tmp_path / "logs4",
    )
    assert eng_vis.start(GuidanceConfig(loop_hz=30.0)).ok
    assert _wait_until(lambda: eng_vis.get_state().status == "TRACKING", timeout_s=2.0)
    v_vis = VisionState(active=False)
    assert _wait_until(lambda: not eng_vis.get_state().active, timeout_s=2.0)
    assert sent_vis[-1] == (0.0, 0.0, 0.0, 0.0)

    frozen_v = _ok_vision()
    frozen_v.frame_count = 7
    eng_stale = GuidanceEngine(
        telemetry_provider=lambda: _ok_telemetry(),
        vision_provider=lambda: frozen_v,
        velocity_sender=lambda vx, vy, vz, yr: CommandResult(True, "send_velocity_body", "ok"),
        logs_dir=tmp_path / "logs5",
    )
    assert eng_stale.start(GuidanceConfig(loop_hz=30.0, vision_stale_timeout_s=0.15)).ok
    assert _wait_until(lambda: not eng_stale.get_state().active, timeout_s=2.0)
    assert "dondu" in (eng_stale.get_state().stop_reason or "").lower()

    eng_err = GuidanceEngine(
        telemetry_provider=lambda: _ok_telemetry(),
        vision_provider=lambda: _ok_vision(),
        velocity_sender=lambda vx, vy, vz, yr: CommandResult(False, "send_velocity_body", "socket down"),
        logs_dir=tmp_path / "logs6",
    )
    assert eng_err.start(GuidanceConfig(loop_hz=30.0)).ok
    assert _wait_until(lambda: not eng_err.get_state().active, timeout_s=2.0)
    assert "reddedildi" in (eng_err.get_state().stop_reason or "").lower()
