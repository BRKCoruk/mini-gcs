"""Proportional visual-servo controller converting target offsets to body velocity commands."""

from __future__ import annotations

import math

from mini_gcs.guidance.models import GuidanceConfig, VelocityCommand
from mini_gcs.vision.models import TargetDetection


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class VisualServoController:
    """Stateless visual-servo control law with deadband, saturation, and altitude limits."""

    def __init__(self, config: GuidanceConfig | None = None) -> None:
        self.config = config or GuidanceConfig()

    def _apply_deadband(self, normalized_error: float) -> float:
        bounded = _clamp(float(normalized_error), -1.0, 1.0)
        mag = abs(bounded)
        if mag < self.config.deadband:
            return 0.0
        scaled = (mag - self.config.deadband) / (1.0 - self.config.deadband)
        return math.copysign(scaled, bounded)

    def compute(self, detection: TargetDetection | None, altitude_m: float) -> VelocityCommand:
        """Compute bounded body-frame velocity command in MAV_FRAME_BODY_OFFSET_NED."""
        if detection is None:
            return VelocityCommand.zero()
        if not (
            math.isfinite(detection.offset_x)
            and math.isfinite(detection.offset_y)
            and math.isfinite(detection.area_ratio)
            and math.isfinite(altitude_m)
        ):
            return VelocityCommand.zero()

        ex = self._apply_deadband(detection.offset_x)
        ey = self._apply_deadband(detection.offset_y)
        cfg = self.config

        if cfg.camera_mount == "forward":
            yaw_rate = _clamp(ex * cfg.kp_yaw_dps, -cfg.max_yaw_rate_dps, cfg.max_yaw_rate_dps)
            vz = _clamp(ey * cfg.kp_vz_mps, -cfg.max_vz_mps, cfg.max_vz_mps)
            area_ratio = max(0.0, float(detection.area_ratio))
            if area_ratio < cfg.target_area_ratio:
                area_err = (cfg.target_area_ratio - area_ratio) / cfg.target_area_ratio
                vx = _clamp(area_err * cfg.kp_vx_mps, 0.0, cfg.max_vx_mps)
            else:
                vx = 0.0
            vy = 0.0
        else:
            # Downward mount: target above image center (-ey) moves drone forward (+vx);
            # target to the right (+ex) shifts drone right (+vy).
            vx = _clamp(-ey * cfg.kp_vx_mps, -cfg.max_vx_mps, cfg.max_vx_mps)
            vy = _clamp(ex * cfg.kp_vy_mps, -cfg.max_vy_mps, cfg.max_vy_mps)
            vz = 0.0
            yaw_rate = 0.0

        # Altitude envelope guard (NED: +vz is downward, -vz is upward)
        if altitude_m <= cfg.min_altitude_m and vz > 0.0:
            vz = 0.0
        if altitude_m >= cfg.max_altitude_m and vz < 0.0:
            vz = 0.0

        return VelocityCommand(vx_mps=vx, vy_mps=vy, vz_mps=vz, yaw_rate_dps=yaw_rate)
