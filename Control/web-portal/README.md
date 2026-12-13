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
     ../../../.armothy-runtime/venv/bin/uvicorn app:app --host 0.0.0.0 --port 8080
   ```
3. Open **http://localhost:8080** in your browser (or run `npm run dev` in `frontend/` for Vite HMR on `:5173`).

## Raspberry Pi 5 Production Deployment

1. Build the static frontend bundle once (`cd Control/web-portal/frontend && npm install && npm run build`).
2. Deploy and bootstrap automatically onto the Pi 5 (mDNS default `ubuntu@armothy.local`):
   ```bash
   tools/deploy-pi.sh --apply --setup
   ```
   `tools/setup-pi5.sh` checks `/dev/i2c-1` and boot-overlay conflicts (`spi`, `w1-gpio`), installs `requirements.txt` + `requirements-pi5.txt` (`gpiozero`, `lgpio`, `gpiod` v2, `smbus2`, `numpy`), installs `deploy/99-armothy-pi5.rules` (stable `/dev/armothy_esp32` symlink + `/dev/gpiochip*` access for `dialout`), configures `StateDirectory=armothy` (`/var/lib/armothy`), creates the `i2c` group when needed, and restarts `armothy-portal.service`. It waits up to 30 seconds for `/api/health`; a failed application startup fails provisioning. The service runs from `/var/lib/armothy` so lgpio can create notification FIFOs, while Uvicorn loads code with `--app-dir /opt/armothy/Control/web-portal/backend`.
   If the Pi moved to a new IP but its SSH host key is already trusted under its old address, supply both explicitly:
   ```bash
   ARMOTHY_PI_HOST=ubuntu@192.168.1.114 \
   ARMOTHY_PI_HOST_KEY_ALIAS=192.168.1.120 \
     tools/deploy-pi.sh --apply --setup
   ```
   These addresses were verified on 2026-12-03; DHCP can change the current IP. This preserves strict checking against the existing trusted host key.

   On a Pi with an active UFW firewall, allow port 8080 from the actual LAN subnet. For the verified `192.168.1.0/24` network:
   ```bash
   sudo ufw allow in proto tcp from 192.168.1.0/24 to any port 8080 comment 'Armothy portal LAN'
   ```
   Provisioning and every portal service start check the active device tree and the I2C character device. Enable `dtparam=i2c_arm=on`, set `dtparam=spi=off`, remove any `w1-gpio` overlay using BCM 4, and reboot after editing the boot configuration. A failed check stops startup and reports the reason in the service journal.

   Enroll the controller once by storing one line of the form `ARMOTHY_ESP32_USB_ID=VID:PID:SERIAL` in `/etc/armothy/esp32-usb-id` (root-owned, mode 0644). Use the exact `ID_VENDOR_ID`, `ID_MODEL_ID`, and `ID_SERIAL_SHORT` values from its known USB inventory or from `udevadm info --query=property --name=/dev/<controller-tty>`. With the file in place, reconnect the controller or trigger a tty change event for its sysfs device. Only the enrolled identity receives `/dev/armothy_esp32`. The portal and boot preflight work before enrollment. A bridge without a USB serial number, or two bridges with identical USB identities, cannot be uniquely identified by this rule.
3. Open `http://<pi-ip>:8080` (or `http://armothy.local:8080` with Avahi) from any device on your LAN.

## Environment Variables & Live ADXL345 / Pi 5 Telemetry

| Variable | Default | Description |
| --- | --- | --- |
| `ARMOTHY_PORT` | `/dev/armothy_esp32` | ESP32 USB-Serial symlink (`99-armothy-pi5.rules`) or SIL PTY (`/dev/ttysXXX`) |
| `ARMOTHY_BAUD` | `460800` | UART baudrate (matches `Control/esp32/platformio.ini`) |
| `ARMOTHY_DATA_DIR` | `backend/data` (`/var/lib/armothy` in systemd) | Writable state directory for `sequences.json`, recordings, and black-box fault dumps |
| `ARMOTHY_PI5_GPIO` | `0` (`1` in systemd unit) | Enable Pi 5 40-pin GPIO driver (J3–J6 encoders/homes, BCM 21 E-Stop, ULN2003 gripper) |
| `ARMOTHY_PI5_REQUIRE_HARDWARE` | `0` (`1` in systemd unit) | Fail loudly if real Pi 5 GPIO hardware is unavailable (prevents silent mock fallback) |
| `ARMOTHY_EXT_ESTOP_NC` | `0` | Set `1` for Normally-Closed (NC) fail-safe External E-Stop wiring on `J36` / `BCM 21` |
| `ARMOTHY_ADXL_ENABLED` | `0` (`1` in systemd unit) | Enable dedicated-thread Pi 5 I2C polling for dual ADXL345s (`0x53` base, `0x1D` upper arm) |
| `ARMOTHY_I2C_BUS` | `1` | Linux I2C bus index (`/dev/i2c-1`) |
| `ARMOTHY_IMPACT_G_LIMIT` | `0.0` (disabled) | Optional peak-g collision threshold (e.g. `3.5`) triggering gravity-safe `FAULT_HOLD` |
| `ARMOTHY_VIBRATION_RMS_G_LIMIT` | `0.0` (disabled) | Optional AC RMS vibration threshold in g (e.g. `0.5`) triggering gravity-safe `FAULT_HOLD` |
| `ARMOTHY_TILT_DEG_LIMIT` | `0.0` (disabled) | Optional stationary tilt threshold in degrees (e.g. `25.0`) triggering gravity-safe `FAULT_HOLD` |
| `ARMOTHY_CAMERA_INDEX` | unset (disabled) | Optional USB/CSI camera index for `/api/camera/snapshot.jpg` and `/api/camera/mjpeg` |
| `ARMOTHY_API_TOKEN` | unset | Optional shared operator token required via `X-Armothy-Token` on motion & `estop-drop` endpoints |
| `ARMOTHY_CORS_ORIGINS` | local/LAN origins | Comma-separated allowed CORS origins |
| `ARMOTHY_REQUIRE_CLIENT_ID` | `0` | Set `1` to reject motion requests missing `X-Client-Id` |
| `ARMOTHY_AUTOCONNECT` | `0` (`1` in systemd unit) | Auto-start controller lifecycle on module import |

- `/api/health` and `/api/state` report `connected`, `stale_telemetry` (tripped if no valid ESP32 packet arrives for `> 2.0 s`), `last_error`, and live per-sensor `adxl` status (`ready`, `fault`, `latest_m_s2`, `rms_g`, `peak_g`, `samples_total`).
- ADXL345 faults latch without fabricating zero samples; call `POST /api/adxl/reconfigure` (or click **Reconfigure I2C** in the Telemetry tab) to re-initialize after fixing wiring/bus issues.


### Verified Pi installation — 2026-12-03

The Pi 5 (`pibot`, Wi-Fi `192.168.1.114`) runs the deployed portal from
`/opt/armothy`, with a separate `.venv` and state in `/var/lib/armothy`. WSS and
the Klipper/Moonraker/Mainsail/KIAUH installation and printer data were removed.
The portal, built assets and REST endpoints respond over the LAN; the systemd
service is enabled. SPI is disabled in `/boot/firmware/config.txt` and the Pi was
rebooted to release the home-switch pins.

Hardware acceptance remains open: no ESP32 USB device is enumerated; ADXL345
addresses `0x53` and `0x1D` do not respond; encoder capture latched a fault during
startup. Real GPIO mode is enabled, with no mock fallback. No motion was commanded.
These observations establish software deployment, not a commissioned robot.
