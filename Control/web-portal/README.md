# Armothy Web Portal (React + shadcn/ui + FastAPI)

Live LAN robot controller served directly from the Raspberry Pi 5 (and testable locally on macOS against the compiled C++ firmware + MuJoCo PTY simulator).

## Quick Start on macOS (Against Real C++ Firmware + MuJoCo Simulator)

1. **Terminal 1 — Start the real C++ firmware + MuJoCo PTY simulator:**
   ```bash
   .armothy-runtime/venv/bin/python Control/sim/run_sil.py --physics mujoco
   # Note the printed /dev/ttysXXX path
   ```
2. **Terminal 2 — Start the FastAPI backend (serves both API/WS and built React UI on `:8080`):**
   ```bash
   cd Control/web-portal/backend
   ARMOTHY_PORT=/dev/ttysXXX ARMOTHY_AUTOCONNECT=1 \
     /Users/ryanoboyle/armothy-v2/.armothy-runtime/venv/bin/uvicorn app:app --host 0.0.0.0 --port 8080
   ```
3. Open **http://localhost:8080** in your browser (or run `npm run dev` in `frontend/` for Vite HMR on `:5173`).

## Raspberry Pi 5 Production Deployment

1. Build the static frontend bundle once (`cd Control/web-portal/frontend && npm install && npm run build`).
2. Copy/sync `Control/web-portal/` to the Pi 5 and install `backend/requirements.txt`.
3. Install `deploy/armothy-portal.service` into `/etc/systemd/system/` and enable it:
   ```bash
   sudo cp Control/web-portal/deploy/armothy-portal.service /etc/systemd/system/
   sudo systemctl daemon-reload && sudo systemctl enable --now armothy-portal
   ```
4. Open `http://<pi-ip>:8080` (or `http://armothy.local:8080` with Avahi) from any device on your LAN.

## Environment Variables & Live ADXL345 Vibration Telemetry

| Variable | Default | Description |
| --- | --- | --- |
| `ARMOTHY_PORT` | `/dev/ttyUSB0` | ESP32 USB-Serial device or SIL PTY (`/dev/ttysXXX`) |
| `ARMOTHY_BAUD` | `460800` | UART baudrate (matches `Control/esp32/platformio.ini`) |
| `ARMOTHY_ADXL_ENABLED` | `0` (`1` in systemd unit) | Enable Pi 5 I2C polling for dual ADXL345s (`0x53` base, `0x1D` upper arm) |
| `ARMOTHY_I2C_BUS` | `1` | Linux I2C bus index (`/dev/i2c-1`) |
| `ARMOTHY_AUTOCONNECT` | `0` (`1` in systemd unit) | Auto-start controller lifecycle on module import |

- `/api/health` and `/api/state` report `connected`, `stale_telemetry` (tripped if no valid ESP32 packet arrives for `> 2.0 s`), `last_error`, and live per-sensor `adxl` status (`ready`, `fault`, `latest_m_s2`, `rms_g`, `peak_g`, `samples_total`).
- ADXL345 faults latch without fabricating zero samples; call `POST /api/adxl/reconfigure` (or click **Reconfigure I2C** in the Telemetry tab) to re-initialize after fixing wiring/bus issues.

