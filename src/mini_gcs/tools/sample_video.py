"""Generate a synthetic multi-target AVI test video for Mini GCS Phase 2."""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import cv2
import numpy as np


def generate_demo_video(
    output_path: Path | str = Path("samples/demo_targets.avi"),
    *,
    width: int = 640,
    height: int = 480,
    fps: float = 25.0,
    num_frames: int = 125,
) -> Path:
    """Create an MJPG AVI video with smoothly moving red and blue circular targets."""
    dest = Path(output_path)
    dest.parent.mkdir(parents=True, exist_ok=True)

    fourcc = cv2.VideoWriter_fourcc(*"MJPG")
    writer = cv2.VideoWriter(str(dest), fourcc, fps, (width, height))
    if not writer.isOpened():
        raise RuntimeError(f"VideoWriter açılamadı: {dest}")

    try:
        for idx in range(num_frames):
            frame = np.full((height, width, 3), (22, 28, 36), dtype=np.uint8)

            # Subtle tactical ground grid background
            for gx in range(0, width, 64):
                cv2.line(frame, (gx, 0), (gx, height), (32, 42, 54), 1)
            for gy in range(0, height, 64):
                cv2.line(frame, (0, gy), (width, gy), (32, 42, 54), 1)

            t = (idx / max(1, num_frames)) * 2.0 * math.pi
            # Primary red target sweeps across center so offset_x/offset_y change visibly
            red_x = int(width / 2 + math.sin(t) * (width * 0.28))
            red_y = int(height / 2 + math.sin(2.0 * t) * (height * 0.22))
            cv2.circle(frame, (red_x, red_y), 30, (24, 24, 232), -1)

            # Secondary blue target on opposite orbit
            blue_x = int(width / 2 - math.cos(t) * (width * 0.30))
            blue_y = int(height / 2 + math.cos(2.0 * t) * (height * 0.20))
            cv2.circle(frame, (blue_x, blue_y), 24, (232, 105, 24), -1)

            # Tiny red noise specks to verify morphological noise rejection
            cv2.circle(frame, (48, 48), 2, (20, 20, 230), -1)
            cv2.circle(frame, (width - 48, height - 48), 2, (20, 20, 230), -1)

            cv2.putText(
                frame,
                f"DEMO VIDEO FRAME {idx + 1:03d}/{num_frames}",
                (12, height - 14),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (140, 165, 195),
                1,
                cv2.LINE_AA,
            )
            writer.write(frame)
    finally:
        writer.release()

    return dest


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate demo target AVI clip for Mini GCS.")
    parser.add_argument("--output", default="samples/demo_targets.avi", help="Output AVI file path")
    parser.add_argument("--frames", type=int, default=125, help="Total frame count")
    args = parser.parse_args(argv)
    out = generate_demo_video(args.output, num_frames=args.frames)
    print(f"Oluşturuldu: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
