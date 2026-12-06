import csv
from pathlib import Path

from mini_gcs.core.logger import FlightLogger
from mini_gcs.core.models import TelemetryState


def test_flight_logger_writes_valid_csv(tmp_path: Path) -> None:
    logger = FlightLogger(tmp_path)
    log_path = logger.start(prefix="test_flight")

    assert log_path.exists()
    assert logger.current_path == log_path

    logger.log(
        TelemetryState(
            connected=True,
            armed=True,
            mode="GUIDED",
            lat=40.1281,
            lon=32.9951,
            alt_rel_m=12.5,
            groundspeed_mps=4.2,
            heading_deg=90.0,
            battery_pct=95.5,
            voltage_v=16.5,
            gps_satellites=11,
        )
    )
    logger.stop()
    logger.stop()  # idempotent

    with log_path.open("r", encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))

    assert len(rows) == 1
    assert rows[0]["mode"] == "GUIDED"
    assert rows[0]["alt_rel_m"] == "12.5"
    assert rows[0]["gps_satellites"] == "11"
