"""Closed-loop 10 Hz visual guidance engine with safety interlocks and CSV logging."""

from __future__ import annotations

import csv
import threading
import time
from collections.abc import Callable
from datetime import datetime, timezone
from pathlib import Path

from mini_gcs.core.models import CommandResult, TelemetryState
from mini_gcs.guidance.controller import VisualServoController
from mini_gcs.guidance.models import GuidanceConfig, GuidanceState, VelocityCommand
from mini_gcs.vision.models import VisionState


class GuidanceLogger:
    """Logs guidance velocity setpoints, tracking mode, and stop reasons to CSV."""

    HEADER = [
        "timestamp",
        "status",
        "camera_mount",
        "target_locked",
        "offset_x",
        "offset_y",
        "vx_mps",
        "vy_mps",
        "vz_mps",
        "yaw_rate_dps",
        "alt_rel_m",
        "mode",
        "stop_reason",
    ]

    def __init__(self, logs_dir: Path) -> None:
        self._logs_dir = logs_dir
        self._logs_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%f")
        self.path = self._logs_dir / f"guidance_{stamp}.csv"
        self._file = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.HEADER)
        self._file.flush()
        self._closed = False

    def write(self, state: GuidanceState, telemetry: TelemetryState) -> None:
        if self._closed:
            return
        self._writer.writerow(
            [
                datetime.now(timezone.utc).isoformat(),
                state.status,
                state.camera_mount,
                int(state.target_locked),
                "" if state.target_offset_x is None else f"{state.target_offset_x:.4f}",
                "" if state.target_offset_y is None else f"{state.target_offset_y:.4f}",
                f"{state.command.vx_mps:.3f}",
                f"{state.command.vy_mps:.3f}",
                f"{state.command.vz_mps:.3f}",
                f"{state.command.yaw_rate_dps:.2f}",
                f"{telemetry.alt_rel_m:.2f}",
                telemetry.mode,
                state.stop_reason or "",
            ]
        )
        self._file.flush()

    def close(self) -> None:
        if not self._closed:
            try:
                self._file.flush()
            finally:
                self._file.close()
                self._closed = True


class GuidanceEngine:
    """Coordinates closed-loop visual guidance, safety interlocks, and fail-safe braking."""

    def __init__(
        self,
        *,
        telemetry_provider: Callable[[], TelemetryState],
        vision_provider: Callable[[], VisionState],
        velocity_sender: Callable[[float, float, float, float], CommandResult],
        logs_dir: Path | str = Path("logs"),
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._telemetry_provider = telemetry_provider
        self._vision_provider = vision_provider
        self._velocity_sender = velocity_sender
        self._logs_dir = Path(logs_dir)
        self._clock = clock

        self._lifecycle_lock = threading.RLock()
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._logger: GuidanceLogger | None = None
        self._state = GuidanceState()

    def start(self, config: GuidanceConfig | None = None) -> CommandResult:
        """Validate safety interlocks and start the closed-loop guidance thread."""
        with self._lifecycle_lock:
            self.stop(reason="Yeniden başlatıldı")

            active_cfg = config or GuidanceConfig()
            telemetry = self._telemetry_provider()
            vision = self._vision_provider()

            err = self._check_start_preconditions(telemetry, vision, active_cfg)
            if err is not None:
                with self._lock:
                    self._state = GuidanceState(
                        active=False,
                        status="STOPPED",
                        camera_mount=active_cfg.camera_mount,
                        command=VelocityCommand.zero(),
                        stop_reason=err,
                    )
                return CommandResult(False, "GUIDANCE_START", err)

            try:
                logger = GuidanceLogger(self._logs_dir)
            except OSError as exc:
                msg = f"Güdüm günlük dosyası açılamadı: {exc}"
                with self._lock:
                    self._state = GuidanceState(
                        active=False,
                        status="STOPPED",
                        camera_mount=active_cfg.camera_mount,
                        command=VelocityCommand.zero(),
                        stop_reason=msg,
                    )
                return CommandResult(False, "GUIDANCE_START", msg)

            run_stop_event = threading.Event()
            with self._lock:
                self._stop_event = run_stop_event
                self._logger = logger
                self._state = GuidanceState(
                    active=True,
                    status="HOLD",
                    camera_mount=active_cfg.camera_mount,
                    command=VelocityCommand.zero(),
                    last_update_ts=time.time(),
                    stop_reason=None,
                )

            thread = threading.Thread(
                target=self._run_loop,
                args=(active_cfg, logger, run_stop_event),
                daemon=True,
                name="mini-gcs-guidance",
            )
            with self._lock:
                self._thread = thread
            thread.start()

            return CommandResult(
                True,
                "GUIDANCE_START",
                f"Otonom hedef takibi başlatıldı ({active_cfg.camera_mount}, {active_cfg.loop_hz:.0f} Hz).",
            )

    def stop(self, *, reason: str = "Kullanıcı durdurdu") -> CommandResult:
        """Stop the guidance loop cleanly and transmit an explicit zero-velocity brake."""
        with self._lifecycle_lock:
            with self._lock:
                was_active = self._state.active
                mount = self._state.camera_mount
                commands_sent = self._state.commands_sent
                self._stop_event.set()
                thread = self._thread

            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=2.0)

            still_alive = thread is not None and thread.is_alive() and thread is not threading.current_thread()
            telemetry = self._telemetry_provider()
            if was_active and telemetry.connected:
                self._send_brake()

            with self._lock:
                if not still_alive and self._logger is not None:
                    self._logger.close()
                self._logger = None
                self._thread = None
                if was_active or self._state.status == "STOPPED":
                    final_reason = self._state.stop_reason if (not was_active and self._state.stop_reason) else reason
                    self._state = GuidanceState(
                        active=False,
                        status="STOPPED" if was_active else self._state.status,
                        camera_mount=mount,
                        command=VelocityCommand.zero(),
                        target_locked=False,
                        target_offset_x=None,
                        target_offset_y=None,
                        commands_sent=commands_sent,
                        last_update_ts=time.time(),
                        stop_reason=final_reason if was_active else self._state.stop_reason,
                    )
            return CommandResult(True, "GUIDANCE_STOP", f"Otonom hedef takibi durduruldu ({reason}).")

    def get_state(self) -> GuidanceState:
        """Return a thread-safe snapshot of the current guidance state."""
        with self._lock:
            return GuidanceState(
                active=self._state.active,
                status=self._state.status,
                camera_mount=self._state.camera_mount,
                command=self._state.command,
                target_locked=self._state.target_locked,
                target_offset_x=self._state.target_offset_x,
                target_offset_y=self._state.target_offset_y,
                commands_sent=self._state.commands_sent,
                last_update_ts=self._state.last_update_ts,
                stop_reason=self._state.stop_reason,
            )

    def _send_brake(self) -> bool:
        try:
            res = self._velocity_sender(0.0, 0.0, 0.0, 0.0)
            return bool(res.ok)
        except Exception:
            return False

    @staticmethod
    def _check_start_preconditions(
        telemetry: TelemetryState,
        vision: VisionState,
        config: GuidanceConfig,
    ) -> str | None:
        if not telemetry.connected:
            return "Takip başlatılamadı: Drone bağlı değil."
        if not telemetry.armed:
            return "Takip başlatılamadı: Motorlar ARM değil."
        if telemetry.mode != "GUIDED":
            return f"Takip başlatılamadı: Drone GUIDED modda değil (mevcut: {telemetry.mode})."
        if telemetry.alt_rel_m < config.min_altitude_m:
            return (
                f"Takip başlatılamadı: İrtifa {config.min_altitude_m:.1f} m altında "
                f"(mevcut: {telemetry.alt_rel_m:.1f} m)."
            )
        if telemetry.alt_rel_m > config.max_altitude_m:
            return (
                f"Takip başlatılamadı: İrtifa {config.max_altitude_m:.1f} m üstünde "
                f"(mevcut: {telemetry.alt_rel_m:.1f} m)."
            )
        if 0.0 < telemetry.battery_pct <= config.low_battery_pct:
            return f"Takip başlatılamadı: Pil çok düşük (%{telemetry.battery_pct:.0f})."
        if not vision.active:
            return "Takip başlatılamadı: Kamera akışı aktif değil."
        return None

    @staticmethod
    def _check_runtime_failsafe(
        telemetry: TelemetryState,
        vision: VisionState,
        config: GuidanceConfig,
    ) -> str | None:
        if not telemetry.connected:
            return "Drone bağlantısı kesildi."
        if not telemetry.armed:
            return "Motorlar disarm edildi."
        if telemetry.mode != "GUIDED":
            return f"Uçuş modu değişti ({telemetry.mode}); pilot önceliği devreye girdi."
        if telemetry.alt_rel_m < (config.min_altitude_m - 0.5):
            return f"Güvenli minimum irtifa aşıldı ({telemetry.alt_rel_m:.1f} m); takip durduruldu."
        if telemetry.alt_rel_m > (config.max_altitude_m + 1.0):
            return f"Maksimum irtifa sınırı aşıldı ({telemetry.alt_rel_m:.1f} m); takip durduruldu."
        if 0.0 < telemetry.battery_pct <= config.low_battery_pct:
            return f"Düşük pil (%{telemetry.battery_pct:.0f}); otonom takip durduruldu."
        if not vision.active:
            return "Kamera akışı durdu."
        return None

    def _run_loop(
        self,
        config: GuidanceConfig,
        logger: GuidanceLogger,
        stop_event: threading.Event,
    ) -> None:
        controller = VisualServoController(config)
        period_s = 1.0 / config.loop_hz
        start_mono = self._clock()
        last_target_seen = start_mono
        last_vision_frame_count = self._vision_provider().frame_count
        last_vision_progress = start_mono
        commands_sent = 0
        final_reason: str | None = None

        try:
            while not stop_event.is_set():
                cycle_t0 = self._clock()
                telemetry = self._telemetry_provider()
                vision = self._vision_provider()

                if vision.frame_count != last_vision_frame_count:
                    last_vision_frame_count = vision.frame_count
                    last_vision_progress = cycle_t0

                failsafe_reason = self._check_runtime_failsafe(telemetry, vision, config)
                if failsafe_reason is None and (cycle_t0 - last_vision_progress) >= config.vision_stale_timeout_s:
                    failsafe_reason = (
                        f"Kamera karesi dondu ({config.vision_stale_timeout_s:.1f} sn yeni kare yok)."
                    )
                if failsafe_reason is not None:
                    if telemetry.connected:
                        self._send_brake()
                    final_reason = failsafe_reason
                    stopped_state = GuidanceState(
                        active=False,
                        status="STOPPED",
                        camera_mount=config.camera_mount,
                        command=VelocityCommand.zero(),
                        target_locked=False,
                        target_offset_x=None,
                        target_offset_y=None,
                        commands_sent=commands_sent,
                        last_update_ts=time.time(),
                        stop_reason=final_reason,
                    )
                    logger.write(stopped_state, telemetry)
                    with self._lock:
                        if self._stop_event is stop_event:
                            self._state = stopped_state
                    break

                primary = (
                    vision.detections[0]
                    if (vision.target_locked and vision.detections)
                    else None
                )

                if primary is not None:
                    last_target_seen = cycle_t0
                    cmd = controller.compute(primary, telemetry.alt_rel_m)
                    send_res = self._velocity_sender(
                        cmd.vx_mps, cmd.vy_mps, cmd.vz_mps, cmd.yaw_rate_dps
                    )
                    commands_sent += 1
                    if not send_res.ok:
                        self._send_brake()
                        final_reason = f"Hız komutu reddedildi: {send_res.message}"
                        stopped_state = GuidanceState(
                            active=False,
                            status="STOPPED",
                            camera_mount=config.camera_mount,
                            command=VelocityCommand.zero(),
                            target_locked=False,
                            commands_sent=commands_sent,
                            last_update_ts=time.time(),
                            stop_reason=final_reason,
                        )
                        logger.write(stopped_state, telemetry)
                        with self._lock:
                            if self._stop_event is stop_event:
                                self._state = stopped_state
                        break

                    next_state = GuidanceState(
                        active=True,
                        status="TRACKING",
                        camera_mount=config.camera_mount,
                        command=cmd,
                        target_locked=True,
                        target_offset_x=primary.offset_x,
                        target_offset_y=primary.offset_y,
                        commands_sent=commands_sent,
                        last_update_ts=time.time(),
                        stop_reason=None,
                    )
                else:
                    brake_ok = self._send_brake()
                    commands_sent += 1
                    if not brake_ok:
                        final_reason = "Fren komutu drone'a iletilemedi."
                        stopped_state = GuidanceState(
                            active=False,
                            status="STOPPED",
                            camera_mount=config.camera_mount,
                            command=VelocityCommand.zero(),
                            target_locked=False,
                            commands_sent=commands_sent,
                            last_update_ts=time.time(),
                            stop_reason=final_reason,
                        )
                        logger.write(stopped_state, telemetry)
                        with self._lock:
                            if self._stop_event is stop_event:
                                self._state = stopped_state
                        break

                    lost_elapsed = cycle_t0 - last_target_seen
                    if lost_elapsed >= config.target_lost_timeout_s:
                        final_reason = (
                            f"Hedef {config.target_lost_timeout_s:.1f} sn boyunca kayıp; "
                            "güvenli bekleme durumuna geçildi."
                        )
                        stopped_state = GuidanceState(
                            active=False,
                            status="STOPPED",
                            camera_mount=config.camera_mount,
                            command=VelocityCommand.zero(),
                            target_locked=False,
                            commands_sent=commands_sent,
                            last_update_ts=time.time(),
                            stop_reason=final_reason,
                        )
                        logger.write(stopped_state, telemetry)
                        with self._lock:
                            if self._stop_event is stop_event:
                                self._state = stopped_state
                        break

                    next_state = GuidanceState(
                        active=True,
                        status="HOLD",
                        camera_mount=config.camera_mount,
                        command=VelocityCommand.zero(),
                        target_locked=False,
                        target_offset_x=None,
                        target_offset_y=None,
                        commands_sent=commands_sent,
                        last_update_ts=time.time(),
                        stop_reason=None,
                    )

                logger.write(next_state, telemetry)
                with self._lock:
                    if stop_event.is_set():
                        break
                    self._state = next_state

                spent = self._clock() - cycle_t0
                remaining = period_s - spent
                if remaining > 0.0:
                    stop_event.wait(timeout=remaining)
        except Exception as exc:  # pragma: no cover - defensive guard
            self._send_brake()
            final_reason = f"Güdüm döngüsü hatası: {exc}"
        finally:
            with self._lock:
                if self._logger is logger:
                    logger.close()
                    self._logger = None
                else:
                    logger.close()
                if self._stop_event is stop_event:
                    self._state.active = False
                    if final_reason is not None:
                        self._state.status = "STOPPED"
                        self._state.command = VelocityCommand.zero()
                        self._state.target_locked = False
                        self._state.stop_reason = final_reason
