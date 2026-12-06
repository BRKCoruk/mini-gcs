from __future__ import annotations

import csv
from dataclasses import fields
from datetime import datetime, timezone
from pathlib import Path
from typing import TextIO

from mini_gcs.core.models import TelemetryState

_FIELDNAMES = [f.name for f in fields(TelemetryState)]


class FlightLogger:
    """Writes flight telemetry snapshots to timestamped CSV files."""

    def __init__(self, logs_dir: Path | str = Path("logs")) -> None:
        self._logs_dir = Path(logs_dir)
        self._file: TextIO | None = None
        self._writer: csv.DictWriter[str] | None = None
        self._current_path: Path | None = None

    @property
    def current_path(self) -> Path | None:
        """Return the path of the active log file, if any."""
        return self._current_path

    def start(self, prefix: str = "flight") -> Path:
        """Create a new CSV log file and write the telemetry header."""
        self.stop()
        self._logs_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%f")
        path = self._logs_dir / f"{prefix}_{stamp}.csv"

        handle = path.open("w", encoding="utf-8", newline="")
        writer: csv.DictWriter[str] = csv.DictWriter(handle, fieldnames=_FIELDNAMES)
        writer.writeheader()
        handle.flush()

        self._file = handle
        self._writer = writer
        self._current_path = path
        return path

    def log(self, state: TelemetryState) -> None:
        """Append a single TelemetryState snapshot if a log session is active."""
        if self._writer is None or self._file is None:
            return
        self._writer.writerow(state.to_dict())
        self._file.flush()

    def stop(self) -> None:
        """Close the active log file safely (idempotent)."""
        if self._file is not None:
            try:
                self._file.flush()
                self._file.close()
            finally:
                self._file = None
                self._writer = None
