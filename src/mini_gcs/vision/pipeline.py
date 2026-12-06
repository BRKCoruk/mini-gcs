"""Thread-safe OpenCV video pipeline, overlay renderer, and CSV logger."""

from __future__ import annotations

import csv
import threading
import time
from collections.abc import Callable
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from mini_gcs.core.models import CommandResult
from mini_gcs.vision.detector import ColorTargetDetector, TargetDetector
from mini_gcs.vision.models import VisionState


def parse_video_source(source: str) -> int | str:
    """Parse camera index ('0') into int or return file/URL path string."""
    cleaned = source.strip()
    if not cleaned:
        raise ValueError("Kamera veya video kaynağı boş olamaz")
    if cleaned.isascii() and cleaned.isdigit():
        return int(cleaned)
    return cleaned


def _is_valid_bgr_frame(frame: Any) -> bool:
    return (
        isinstance(frame, np.ndarray)
        and frame.ndim == 3
        and frame.shape[0] > 0
        and frame.shape[1] > 0
        and frame.shape[2] == 3
        and frame.dtype == np.uint8
    )


def draw_overlay(frame: np.ndarray, state: VisionState) -> np.ndarray:
    """Draw center crosshair, target bounding boxes, offset vector, and HUD onto a copy."""
    canvas = frame.copy()
    height, width = canvas.shape[:2]
    center_x = width // 2
    center_y = height // 2

    # Center crosshair (subtle tactical cyan)
    cross_color = (220, 195, 70)
    cv2.line(canvas, (center_x - 16, center_y), (center_x + 16, center_y), cross_color, 1)
    cv2.line(canvas, (center_x, center_y - 16), (center_x, center_y + 16), cross_color, 1)

    for idx, det in enumerate(state.detections):
        box = det.bbox
        is_primary = idx == 0
        box_color = (85, 225, 110) if is_primary else (60, 180, 240)
        thickness = 2 if is_primary else 1
        cv2.rectangle(canvas, (box.x, box.y), (box.x + box.width, box.y + box.height), box_color, thickness)

        cx_i = int(round(box.x + box.width / 2.0))
        cy_i = int(round(box.y + box.height / 2.0))
        cv2.circle(canvas, (cx_i, cy_i), 4 if is_primary else 3, box_color, -1)

        if is_primary:
            cv2.line(canvas, (center_x, center_y), (cx_i, cy_i), (70, 210, 250), 1)
            label = f"{det.label.upper()} dx={det.offset_x:+.2f} dy={det.offset_y:+.2f}"
            label_y = max(18, box.y - 8)
            cv2.putText(canvas, label, (box.x, label_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, box_color, 1, cv2.LINE_AA)

    status_text = "KILITLI" if state.target_locked else "TARANIYOR"
    hud_color = (85, 225, 110) if state.target_locked else (160, 185, 215)
    hud = f"{status_text} | {state.target_color.upper()} | {state.latency_ms:.1f}ms | {state.fps:.1f}fps"
    cv2.rectangle(canvas, (8, 8), (min(width - 8, 390), 34), (16, 22, 30), -1)
    cv2.putText(canvas, hud, (14, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.5, hud_color, 1, cv2.LINE_AA)
    return canvas


class VisionLogger:
    """Logs frame-level vision detections and latency metrics to CSV."""

    HEADER = [
        "timestamp",
        "frame_count",
        "target_color",
        "target_locked",
        "offset_x",
        "offset_y",
        "area_ratio",
        "latency_ms",
        "fps",
    ]

    def __init__(self, logs_dir: Path) -> None:
        self._logs_dir = logs_dir
        self._logs_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%f")
        self.path = self._logs_dir / f"vision_{stamp}.csv"
        self._file = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.HEADER)
        self._file.flush()
        self._closed = False

    def write(self, state: VisionState) -> None:
        if self._closed:
            return
        primary = state.detections[0] if state.detections else None
        self._writer.writerow(
            [
                datetime.now(timezone.utc).isoformat(),
                state.frame_count,
                state.target_color,
                int(state.target_locked),
                f"{primary.offset_x:.4f}" if primary else "",
                f"{primary.offset_y:.4f}" if primary else "",
                f"{primary.area_ratio:.5f}" if primary else "",
                f"{state.latency_ms:.2f}",
                f"{state.fps:.1f}",
            ]
        )
        self._file.flush()

    def close(self) -> None:
        if not self._closed:
            self._file.flush()
            self._file.close()
            self._closed = True


class VisionPipeline:
    """Manages background video capture, target detection, JPEG encoding, and fail-safe stop."""

    def __init__(
        self,
        *,
        logs_dir: Path | str = Path("logs"),
        stale_timeout_s: float = 2.0,
        jpeg_quality: int = 80,
        capture_factory: Callable[[int | str], Any] | None = None,
    ) -> None:
        self._logs_dir = Path(logs_dir)
        self._stale_timeout_s = stale_timeout_s
        self._jpeg_quality = jpeg_quality
        self._capture_factory = capture_factory or cv2.VideoCapture

        self._lifecycle_lock = threading.RLock()
        self._lock = threading.Lock()
        self._frame_cond = threading.Condition(self._lock)
        self._state = VisionState()
        self._latest_jpeg: bytes | None = None
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._cap: Any = None
        self._logger: VisionLogger | None = None

    def start(
        self,
        source: str,
        target_color: str = "red",
        *,
        loop_file: bool = True,
        pace_file: bool = True,
        detector: TargetDetector | None = None,
    ) -> CommandResult:
        """Start background video processing on a file path, camera index, or stream URL."""
        with self._lifecycle_lock:
            self.stop()

            try:
                parsed_source = parse_video_source(source)
                active_detector = detector or ColorTargetDetector(target_color=target_color)
            except ValueError as exc:
                self._set_failsafe_state(source=source, target_color=target_color, error=str(exc))
                return CommandResult(ok=False, command="VISION_START", message=str(exc))

            source_str = source.strip()
            resolved_color = getattr(active_detector, "target_color", target_color)

            if isinstance(parsed_source, str) and "://" not in parsed_source and not Path(parsed_source).exists():
                msg = f"Video kaynağı bulunamadı: {parsed_source}"
                self._set_failsafe_state(source=source_str, target_color=resolved_color, error=msg)
                return CommandResult(ok=False, command="VISION_START", message=msg)

            cap = self._capture_factory(parsed_source)
            if cap is None or not cap.isOpened():
                if cap is not None:
                    cap.release()
                msg = f"Kamera veya video akışı açılamadı: {source_str}"
                self._set_failsafe_state(source=source_str, target_color=resolved_color, error=msg)
                return CommandResult(ok=False, command="VISION_START", message=msg)

            is_local_file = isinstance(parsed_source, str) and Path(parsed_source).is_file()
            src_fps = float(cap.get(cv2.CAP_PROP_FPS) or 0.0)
            frame_interval = (1.0 / src_fps) if (pace_file and is_local_file and 1.0 <= src_fps <= 60.0) else (
                (1.0 / 30.0) if (pace_file and is_local_file) else 0.0
            )

            try:
                logger = VisionLogger(self._logs_dir)
            except OSError as exc:
                cap.release()
                msg = f"Görüş günlük dosyası açılamadı: {exc}"
                self._set_failsafe_state(source=source_str, target_color=resolved_color, error=msg)
                return CommandResult(ok=False, command="VISION_START", message=msg)

            run_stop_event = threading.Event()
            with self._frame_cond:
                self._stop_event = run_stop_event
                self._cap = cap
                self._logger = logger
                self._latest_jpeg = None
                self._state = VisionState(
                    active=True,
                    source=source_str,
                    target_color=resolved_color,
                )
                self._frame_cond.notify_all()

            thread = threading.Thread(
                target=self._run_loop,
                args=(
                    cap,
                    active_detector,
                    logger,
                    run_stop_event,
                    source_str,
                    resolved_color,
                    is_local_file,
                    loop_file,
                    frame_interval,
                ),
                daemon=True,
                name="mini-gcs-vision",
            )
            with self._lock:
                self._thread = thread
            thread.start()
            return CommandResult(
                ok=True,
                command="VISION_START",
                message=f"Görüş hattı başlatıldı ({source_str}, hedef: {resolved_color}).",
            )

    def stop(self) -> CommandResult:
        """Stop capture, release resources, and reset live detections safely."""
        with self._lifecycle_lock:
            with self._frame_cond:
                self._stop_event.set()
                thread = self._thread
                self._state.active = False
                self._state.target_locked = False
                self._state.detections = []
                self._state.fps = 0.0
                self._latest_jpeg = None
                self._frame_cond.notify_all()

            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=2.0)

            still_alive = thread is not None and thread.is_alive() and thread is not threading.current_thread()
            with self._frame_cond:
                if not still_alive:
                    self._release_resources_locked()
                else:
                    # Detach references so lingering blocked cap.read() cleans up itself on unwind
                    self._cap = None
                    self._logger = None
                self._thread = None
                self._latest_jpeg = None
                self._state.active = False
                self._state.target_locked = False
                self._state.detections = []
                self._state.fps = 0.0
                self._frame_cond.notify_all()

        return CommandResult(ok=True, command="VISION_STOP", message="Görüş hattı durduruldu.")

    def get_state(self) -> VisionState:
        """Return a thread-safe copy of the current vision pipeline state."""
        with self._lock:
            return VisionState(
                active=self._state.active,
                source=self._state.source,
                target_color=self._state.target_color,
                frame_count=self._state.frame_count,
                fps=self._state.fps,
                latency_ms=self._state.latency_ms,
                target_locked=self._state.target_locked,
                detections=list(self._state.detections),
                last_frame_ts=self._state.last_frame_ts,
                error=self._state.error,
            )

    def get_latest_jpeg(self) -> bytes | None:
        with self._lock:
            return self._latest_jpeg

    def wait_for_frame(self, last_frame_count: int, timeout_s: float = 0.5) -> tuple[int, bytes | None, bool]:
        """Block briefly until a newer encoded frame arrives or the pipeline stops."""
        with self._frame_cond:
            if (
                self._state.active
                and not self._stop_event.is_set()
                and (self._latest_jpeg is None or self._state.frame_count <= last_frame_count)
            ):
                self._frame_cond.wait(timeout=timeout_s)
            is_running = self._state.active and not self._stop_event.is_set()
            return self._state.frame_count, self._latest_jpeg, is_running

    def _set_failsafe_state(self, *, source: str, target_color: str, error: str | None) -> None:
        with self._frame_cond:
            self._state = VisionState(
                active=False,
                source=source,
                target_color=target_color,
                target_locked=False,
                detections=[],
                error=error,
            )
            self._latest_jpeg = None
            self._frame_cond.notify_all()

    def _release_resources_locked(self) -> None:
        if self._cap is not None:
            cap = self._cap
            self._cap = None
            try:
                cap.release()
            except Exception:
                pass
        if self._logger is not None:
            logger = self._logger
            self._logger = None
            try:
                logger.close()
            except Exception:
                pass

    def _run_loop(
        self,
        cap: Any,
        detector: TargetDetector,
        logger: VisionLogger,
        stop_event: threading.Event,
        source_str: str,
        target_color: str,
        is_local_file: bool,
        loop_file: bool,
        frame_interval: float,
    ) -> None:
        last_ok_mono = time.monotonic()
        fps_window_start = last_ok_mono
        fps_window_frames = 0
        current_fps = 0.0
        frame_count = 0
        final_error: str | None = None

        try:
            while not stop_event.is_set():
                loop_start = time.monotonic()
                ok, frame = cap.read()

                if not ok or not _is_valid_bgr_frame(frame):
                    if is_local_file and loop_file and frame_count > 0:
                        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                        ok, frame = cap.read()
                    elif is_local_file and not loop_file and frame_count > 0:
                        break

                if not ok or not _is_valid_bgr_frame(frame):
                    if is_local_file:
                        final_error = "Video dosyasından geçerli kare okunamadı."
                        break
                    with self._lock:
                        if not stop_event.is_set():
                            self._state.target_locked = False
                            self._state.detections = []
                    if (time.monotonic() - last_ok_mono) >= self._stale_timeout_s:
                        final_error = f"Kamera akışı zaman aşımı ({self._stale_timeout_s:.1f} sn veri yok)."
                        break
                    stop_event.wait(timeout=0.01)
                    continue

                last_ok_mono = time.monotonic()
                frame_count += 1
                fps_window_frames += 1

                detect_t0 = time.perf_counter()
                detections = detector.detect(frame)
                latency_ms = (time.perf_counter() - detect_t0) * 1000.0

                elapsed_fps = last_ok_mono - fps_window_start
                if elapsed_fps >= 0.5:
                    current_fps = fps_window_frames / elapsed_fps
                    fps_window_start = last_ok_mono
                    fps_window_frames = 0
                elif current_fps == 0.0:
                    current_fps = min(60.0, 1000.0 / max(1.0, latency_ms))

                next_state = VisionState(
                    active=True,
                    source=source_str,
                    target_color=target_color,
                    frame_count=frame_count,
                    fps=current_fps,
                    latency_ms=latency_ms,
                    target_locked=len(detections) > 0,
                    detections=detections,
                    last_frame_ts=time.time(),
                    error=None,
                )

                annotated = draw_overlay(frame, next_state)
                encoded_ok, buf = cv2.imencode(
                    ".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality]
                )
                jpeg_bytes = buf.tobytes() if encoded_ok else None

                logger.write(next_state)

                with self._frame_cond:
                    if stop_event.is_set():
                        break
                    self._state = next_state
                    if jpeg_bytes is not None:
                        self._latest_jpeg = jpeg_bytes
                    self._frame_cond.notify_all()

                if frame_interval > 0.0:
                    spent = time.monotonic() - loop_start
                    remaining = frame_interval - spent
                    if remaining > 0.0:
                        stop_event.wait(timeout=remaining)
        except Exception as exc:  # pragma: no cover - defensive guard
            final_error = f"Görüş hattı hatası: {exc}"
        finally:
            with self._frame_cond:
                if self._cap is cap:
                    self._release_resources_locked()
                else:
                    try:
                        cap.release()
                    finally:
                        logger.close()
                if self._stop_event is stop_event:
                    self._latest_jpeg = None
                    self._state.active = False
                    self._state.target_locked = False
                    self._state.detections = []
                    self._state.fps = 0.0
                    if final_error is not None:
                        self._state.error = final_error
                    self._frame_cond.notify_all()
