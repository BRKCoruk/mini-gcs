"""Data models and immutable safety configuration for visual guidance."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Literal

CameraMount = Literal["forward", "downward"]
GuidanceStatus = Literal["IDLE", "TRACKING", "HOLD", "STOPPED"]


@dataclass(frozen=True)
class GuidanceConfig:
    """Validated parameters and hard safety limits for visual servo tracking."""

    camera_mount: CameraMount = "forward"
    kp_yaw_dps: float = 25.0
    kp_vx_mps: float = 1.5
    kp_vy_mps: float = 1.5
    kp_vz_mps: float = 0.8
    target_area_ratio: float = 0.06
    deadband: float = 0.05
    max_vx_mps: float = 2.0
    max_vy_mps: float = 1.5
    max_vz_mps: float = 0.8
    max_yaw_rate_dps: float = 25.0
    min_altitude_m: float = 2.0
    max_altitude_m: float = 50.0
    loop_hz: float = 10.0
    target_lost_timeout_s: float = 3.0
    vision_stale_timeout_s: float = 2.0
    low_battery_pct: float = 20.0

    def __post_init__(self) -> None:
        if self.camera_mount not in ("forward", "downward"):
            raise ValueError(f"Geçersiz kamera yerleşimi: {self.camera_mount}")
        if not math.isfinite(self.deadband) or not (0.0 <= self.deadband < 0.9):
            raise ValueError("deadband 0.0 ile 0.9 arasında sonlu bir sayı olmalıdır")
        for name in (
            "kp_yaw_dps",
            "kp_vx_mps",
            "kp_vy_mps",
            "kp_vz_mps",
            "max_vx_mps",
            "max_vy_mps",
            "max_vz_mps",
            "max_yaw_rate_dps",
        ):
            val = getattr(self, name)
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f"{name} 0'dan büyük sonlu bir sayı olmalıdır")
        if not math.isfinite(self.target_area_ratio) or not (0.0 < self.target_area_ratio <= 1.0):
            raise ValueError("target_area_ratio (0, 1] aralığında sonlu bir sayı olmalıdır")
        if (
            not math.isfinite(self.min_altitude_m)
            or not math.isfinite(self.max_altitude_m)
            or self.min_altitude_m < 0.5
            or self.min_altitude_m >= self.max_altitude_m
        ):
            raise ValueError("min_altitude_m >= 0.5 ve max_altitude_m'den küçük sonlu sayı olmalıdır")
        if not math.isfinite(self.loop_hz) or not (1.0 <= self.loop_hz <= 50.0):
            raise ValueError("loop_hz 1 ile 50 Hz arasında sonlu olmalıdır")
        if not math.isfinite(self.target_lost_timeout_s) or self.target_lost_timeout_s < 0.1:
            raise ValueError("target_lost_timeout_s en az 0.1 sn sonlu olmalıdır")
        if not math.isfinite(self.vision_stale_timeout_s) or self.vision_stale_timeout_s < 0.1:
            raise ValueError("vision_stale_timeout_s en az 0.1 sn sonlu olmalıdır")
        if not math.isfinite(self.low_battery_pct) or not (0.0 <= self.low_battery_pct < 100.0):
            raise ValueError("low_battery_pct [0, 100) aralığında sonlu olmalıdır")

    def to_dict(self) -> dict[str, Any]:
        return {
            "camera_mount": self.camera_mount,
            "max_vx_mps": round(float(self.max_vx_mps), 2),
            "max_vy_mps": round(float(self.max_vy_mps), 2),
            "max_vz_mps": round(float(self.max_vz_mps), 2),
            "max_yaw_rate_dps": round(float(self.max_yaw_rate_dps), 1),
            "min_altitude_m": round(float(self.min_altitude_m), 1),
            "max_altitude_m": round(float(self.max_altitude_m), 1),
            "loop_hz": round(float(self.loop_hz), 1),
            "target_lost_timeout_s": round(float(self.target_lost_timeout_s), 1),
            "low_battery_pct": round(float(self.low_battery_pct), 1),
        }


@dataclass(frozen=True)
class VelocityCommand:
    """Body-frame velocity setpoint aligned with MAV_FRAME_BODY_OFFSET_NED."""

    vx_mps: float = 0.0
    vy_mps: float = 0.0
    vz_mps: float = 0.0
    yaw_rate_dps: float = 0.0

    @classmethod
    def zero(cls) -> VelocityCommand:
        return cls(0.0, 0.0, 0.0, 0.0)

    def is_zero(self) -> bool:
        return (
            self.vx_mps == 0.0
            and self.vy_mps == 0.0
            and self.vz_mps == 0.0
            and self.yaw_rate_dps == 0.0
        )

    def to_dict(self) -> dict[str, float]:
        return {
            "vx_mps": round(float(self.vx_mps), 3),
            "vy_mps": round(float(self.vy_mps), 3),
            "vz_mps": round(float(self.vz_mps), 3),
            "yaw_rate_dps": round(float(self.yaw_rate_dps), 2),
        }


@dataclass
class GuidanceState:
    """Runtime snapshot of the autonomous visual guidance loop."""

    active: bool = False
    status: GuidanceStatus = "IDLE"
    camera_mount: CameraMount = "forward"
    command: VelocityCommand = field(default_factory=VelocityCommand.zero)
    target_locked: bool = False
    target_offset_x: float | None = None
    target_offset_y: float | None = None
    commands_sent: int = 0
    last_update_ts: float | None = None
    stop_reason: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "active": self.active,
            "status": self.status,
            "camera_mount": self.camera_mount,
            "command": self.command.to_dict(),
            "target_locked": self.target_locked,
            "target_offset_x": (
                None if self.target_offset_x is None else round(float(self.target_offset_x), 4)
            ),
            "target_offset_y": (
                None if self.target_offset_y is None else round(float(self.target_offset_y), 4)
            ),
            "commands_sent": self.commands_sent,
            "last_update_ts": self.last_update_ts,
            "stop_reason": self.stop_reason,
        }
