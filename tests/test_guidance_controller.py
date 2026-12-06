from __future__ import annotations

import pytest

from mini_gcs.guidance import GuidanceConfig, VelocityCommand, VisualServoController
from mini_gcs.vision import BoundingBox, TargetDetection


def _det(ox: float, oy: float, area_ratio: float = 0.02) -> TargetDetection:
    return TargetDetection(
        label="red",
        confidence=0.95,
        bbox=BoundingBox(x=100, y=100, width=40, height=40),
        offset_x=ox,
        offset_y=oy,
        area_ratio=area_ratio,
    )


def test_forward_mount_axis_mapping_and_area_stop() -> None:
    cfg = GuidanceConfig(camera_mount="forward", target_area_ratio=0.06)
    ctrl = VisualServoController(cfg)

    # Target right (+ox), above center (-oy), and small (far) -> turn right, climb (-vz), approach (+vx)
    cmd = ctrl.compute(_det(0.6, -0.5, area_ratio=0.01), altitude_m=10.0)
    assert cmd.yaw_rate_dps > 0.0
    assert cmd.vz_mps < 0.0
    assert cmd.vx_mps > 0.0
    assert cmd.vy_mps == 0.0

    # Target already large enough -> vx stops at 0 while yaw still tracks
    close_cmd = ctrl.compute(_det(-0.5, 0.0, area_ratio=0.08), altitude_m=10.0)
    assert close_cmd.vx_mps == 0.0
    assert close_cmd.yaw_rate_dps < 0.0


def test_downward_mount_axis_mapping() -> None:
    cfg = GuidanceConfig(camera_mount="downward")
    ctrl = VisualServoController(cfg)

    # Target above center (-oy) and right (+ox) -> fly forward (+vx), shift right (+vy)
    cmd = ctrl.compute(_det(0.5, -0.5), altitude_m=12.0)
    assert cmd.vx_mps > 0.0
    assert cmd.vy_mps > 0.0
    assert cmd.vz_mps == 0.0
    assert cmd.yaw_rate_dps == 0.0


def test_deadband_saturation_and_altitude_envelope() -> None:
    cfg = GuidanceConfig(
        camera_mount="forward",
        deadband=0.05,
        kp_yaw_dps=100.0,
        max_yaw_rate_dps=25.0,
        kp_vx_mps=5.0,
        kp_vz_mps=5.0,
        max_vz_mps=0.8,
        min_altitude_m=2.0,
        max_altitude_m=50.0,
    )
    ctrl = VisualServoController(cfg)

    # Inside deadband: zero yaw and zero vertical speed
    small = ctrl.compute(_det(0.03, -0.04, area_ratio=0.06), altitude_m=10.0)
    assert small.yaw_rate_dps == 0.0
    assert small.vz_mps == 0.0

    # Saturation ceiling
    sat = ctrl.compute(_det(1.0, 1.0, area_ratio=0.0), altitude_m=10.0)
    assert sat.yaw_rate_dps == pytest.approx(25.0)
    assert sat.vz_mps == pytest.approx(0.8)
    assert sat.vx_mps == pytest.approx(cfg.max_vx_mps)

    # Altitude floor blocks positive vz (downward)
    floor_cmd = ctrl.compute(_det(0.0, 0.8), altitude_m=2.0)
    assert floor_cmd.vz_mps == 0.0

    # Altitude ceiling blocks negative vz (upward)
    ceil_cmd = ctrl.compute(_det(0.0, -0.8), altitude_m=50.0)
    assert ceil_cmd.vz_mps == 0.0

    assert ctrl.compute(None, altitude_m=10.0) == VelocityCommand.zero()


def test_invalid_guidance_config_and_nan_guards() -> None:
    with pytest.raises(ValueError):
        GuidanceConfig(max_vx_mps=-1.0)
    with pytest.raises(ValueError):
        GuidanceConfig(min_altitude_m=60.0, max_altitude_m=50.0)
    with pytest.raises(ValueError):
        GuidanceConfig(deadband=0.95)
    with pytest.raises(ValueError):
        GuidanceConfig(max_altitude_m=float("inf"))
    with pytest.raises(ValueError):
        GuidanceConfig(target_lost_timeout_s=float("nan"))

    ctrl = VisualServoController(GuidanceConfig())
    assert ctrl.compute(_det(float("nan"), 0.2), altitude_m=10.0) == VelocityCommand.zero()
    assert ctrl.compute(_det(0.5, -0.3), altitude_m=float("nan")) == VelocityCommand.zero()
