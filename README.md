# Mini Ground Control Station (`mini-gcs`)

[![CI](https://github.com/BRKCoruk/mini-gcs/actions/workflows/ci.yml/badge.svg)](https://github.com/BRKCoruk/mini-gcs/actions/workflows/ci.yml)
[![Python 3.11+](https://img.shields.io/badge/Python-3.11%2B-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](./LICENSE)

> Türkçe dokümantasyon için: [README.tr.md](./README.tr.md)

A modular, browser-based **UAV Ground Control Station (GCS)** built with Python, FastAPI, `pymavlink`, OpenCV, and Leaflet. Designed for clean separation between flight control, computer vision, closed-loop visual guidance, and cockpit visualization—validated live against **ArduPilot Copter SITL**.

---

## Key Capabilities

- **MAVLink Flight & Mission Control (`pymavlink`):**
  - `ARM / DISARM`, `TAKEOFF`, `LAND`, `RTL`, flight mode switching (`STABILIZE`, `ALT_HOLD`, `LOITER`, `GUIDED`, `LAND`, `RTL`) with `COMMAND_ACK` verification.
  - Interactive map waypoint mission upload (`MISSION_COUNT` / `MISSION_REQUEST_INT` / `MISSION_ITEM_INT` / `MISSION_ACK`), configurable cruise speed (`MAV_CMD_DO_CHANGE_SPEED`), and optional RTL on mission completion.
- **Real-Time Vision Pipeline (`OpenCV`):**
  - Pluggable `TargetDetector` interface (`ColorTargetDetector` with dual-range HSV + morphological filtering), normalized target offset `(dx, dy)` in `[-1.0, +1.0]`, live MJPEG stream (`/api/vision/stream`), and fail-safe stall shutdown.
- **Closed-Loop Visual Servoing & Safety Interlocks:**
  - 10 Hz `GuidanceEngine` sending body-frame velocity/yaw-rate commands (`MAV_FRAME_BODY_OFFSET_NED`) for both **forward-facing** and **downward-facing** camera mounts.
  - Hard safety interlocks: pilot mode override (exiting `GUIDED`), altitude envelope (`2.0–50.0 m`), low-battery guard (`<= 20%`), target-loss (`3.0 s`) and stale-frame (`2.0 s`) timeouts, plus one-click emergency brake `(0, 0, 0, 0)`.
- **Cockpit UI v2 & Offline Readiness:**
  - Pure SVG **Primary Flight Display (PFD)** driven by live MAVLink `ATTITUDE` and `VFR_HUD` telemetry.
  - Full-screen **Map ↔ PiP Camera** swap, vendored Leaflet 1.9.4 assets, local disk tile cache proxy with tactical grid fallback, Pre-Flight Check bar, and secure **CSV Flight Replay** (locked while a live drone is connected).
- **Observability:** Automatic background CSV logging for telemetry (`logs/flight_*.csv`), vision detections (`logs/vision_*.csv`), and guidance commands (`logs/guidance_*.csv`).

---

## Architecture

```text
src/mini_gcs/
├── core/       # DroneAdapter interface, MavlinkDroneAdapter, MockDroneAdapter, telemetry models, FlightLogger
├── vision/     # VisionPipeline, TargetDetector / ColorTargetDetector, VisionLogger
├── guidance/   # 10 Hz GuidanceEngine, VisualServoController, safety interlocks, GuidanceLogger
├── server/     # FastAPI REST endpoints (/api/vision/*, /api/guidance/*, /api/logs*), 5 Hz WebSocket telemetry
├── web/        # Zero-build cockpit UI (SVG PFD, Leaflet map, PiP camera, 4-tab control panel, CSV replay)
└── tools/      # Local MAVLink v2 UDP simulator (mavlink_sim.py) & synthetic target video generator (sample_video.py)
```

---

## Quick Start

### 1. Install

**Windows (PowerShell):**
```powershell
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\pytest.exe -v
```

**Ubuntu / Linux:**
```bash
python3 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -e ".[dev]"
.venv/bin/pytest -v
```

### 2. Run the Ground Control Station

- **Windows:** `.\.venv\Scripts\python.exe -m mini_gcs`
- **Ubuntu / Linux:** `.venv/bin/python -m mini_gcs`

Open `http://127.0.0.1:8000` in your browser.

### 3. Connection Modes

- **Mock Simulator (zero setup):** Select `mock://local` in the UI to test cockpit controls, PFD, mission UI, and CSV replay immediately.
- **ArduPilot Copter SITL:** Connect via `MAVLink UDP/Serial` using `tcp:127.0.0.1:5760` or `udp:127.0.0.1:14550`.
- **Local MAVLink v2 UDP Test Sim (without SITL):**
  ```bash
  python -m mini_gcs.tools.mavlink_sim
  ```
  Then connect to `udp:127.0.0.1:14550` in the UI.
- **Synthetic Vision Test Video:**
  ```bash
  python -m mini_gcs.tools.sample_video
  ```
  Generates `samples/demo_targets.avi` for deterministic vision and guidance testing.

---

## Verification & Hardware Scope

- **Verified:** Automated test suite (**46 passing `pytest` tests** covering MAVLink parsing/encoding, vision record-replay, guidance interlocks, cockpit API security, and CSV replay) + live closed-loop flight validation against **ArduPilot Copter SITL** (`ARM -> TAKEOFF -> SET_SPEED -> AUTO MISSION -> Visual Servoing -> LOITER -> RTL`).
- **Pending Field Hardware:** Physical Pixhawk serial connection, live USB/RTSP camera feeds, and 3D optical closed-loop flight (Gazebo / outdoor range) are not yet field-tested.

---

## License

MIT License — see [LICENSE](./LICENSE).
