"""Thread-safe controller service bridging FastAPI/WebSockets to ArmothyEsp32Bridge,
Pi 5 GPIO (J3-J6 encoders/homes, External E-Stop, ULN2003 gripper), dual ADXL345 I2C
accelerometers, Pi 5 system health telemetry, and optional USB/CSI camera.
"""
from __future__ import annotations

from collections import deque
import json
import logging
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
from typing import Any, Callable

REPO_ROOT = Path(__file__).resolve().parents[3]
FW_DIR = REPO_ROOT / "Control" / "firmware"
if str(FW_DIR) not in sys.path:
    sys.path.insert(0, str(FW_DIR))

from adxl345 import ADXL345, SensorFault  # noqa: E402
from camera_stream import CameraManager  # noqa: E402
from pi5_gpio import Pi5GpioController, Pi5TelemetrySnapshot  # noqa: E402
from esp32_bridge import (  # noqa: E402
    DEFAULT_BAUDRATE,
    ArmothyEsp32Bridge,
    Esp32Telemetry,
    LineTransport,
    SerialLineTransport,
)
from joints import ARMOTHY_GRIPPER, ARMOTHY_UR_7DOF_JOINTS  # noqa: E402
from kinematics import (  # noqa: E402
    FOREARM_LEN_M,
    SHOULDER_HEIGHT_M,
    UPPER_ARM_LEN_M,
    check_collision,
    fk_7dof,
    ik_7dof,
)
from supervisor import JointState  # noqa: E402

logger = logging.getLogger("armothy.portal")

G_STANDARD = 9.80665
STALE_TELEMETRY_TIMEOUT_S = 2.0
ALL_JOINTS = ("J1", "J2", "J3", "J4", "J5", "J6", "J7")
ESP32_HOMED_JOINTS = ("J1", "J2")
PI5_HOMED_JOINTS = ("J3", "J4", "J5", "J6", "J7")
RECONNECT_BACKOFF_STEPS_S = (1.0, 2.0, 5.0)
BLACKBOX_RING_MAXLEN = 1200  # 60 s @ 20 Hz
MAX_LOG_FILES = 50


class LeaseError(PermissionError):
    """Raised when a non-controlling client attempts a motion or state mutation."""


def _read_pi5_system_health(data_dir: Path) -> dict[str, Any]:
    """Read Pi 5 CPU temp, throttling flags, RAM usage, and NVMe/disk free space."""
    cpu_temp_c: float | None = None
    throttled_hex: str | None = None
    throttled_active = False
    ram_used_pct: float | None = None
    disk_free_gb: float | None = None

    thermal = Path("/sys/class/thermal/thermal_zone0/temp")
    if thermal.is_file():
        try:
            cpu_temp_c = round(int(thermal.read_text().strip()) / 1000.0, 1)
        except Exception:
            pass

    if sys.platform == "linux" and shutil.which("vcgencmd"):
        try:
            out = subprocess.check_output(["vcgencmd", "get_throttled"], text=True, timeout=1.0).strip()
            if "=" in out:
                throttled_hex = out.split("=", 1)[1].strip()
                throttled_active = int(throttled_hex, 16) != 0
        except Exception:
            pass

    meminfo = Path("/proc/meminfo")
    if meminfo.is_file():
        try:
            vals: dict[str, int] = {}
            for line in meminfo.read_text().splitlines():
                parts = line.split()
                if len(parts) >= 2:
                    vals[parts[0].rstrip(":")] = int(parts[1])
            total = vals.get("MemTotal", 0)
            avail = vals.get("MemAvailable", 0)
            if total > 0:
                ram_used_pct = round((1.0 - avail / total) * 100.0, 1)
        except Exception:
            pass

    try:
        usage = shutil.disk_usage(data_dir)
        disk_free_gb = round(usage.free / (1024 ** 3), 2)
    except Exception:
        pass

    return {
        "cpu_temp_c": cpu_temp_c,
        "throttled_hex": throttled_hex,
        "throttled_active": throttled_active,
        "ram_used_pct": ram_used_pct,
        "disk_free_gb": disk_free_gb,
    }


class AdxlMonitor:
    """Dedicated-thread dual ADXL345 accelerometer monitor (0x53 base, 0x1D upper arm).

    Runs on its own daemon thread so I2C bus hangs or clock-stretching never stall
    the ESP32 watchdog loop, J3-J6 homing, or /api/estop. Computes AC RMS, peak g,
    dominant FFT resonance frequency, stationary tilt angle, and optional impact triggers.
    """

    SENSORS = (("base", 0x53), ("upper_arm", 0x1D))

    def __init__(
        self,
        enabled: bool = False,
        i2c_bus_num: int = 1,
        bus: Any | None = None,
        impact_g_limit: float = 0.0,
        on_impact: Callable[[str, float], None] | None = None,
        vibration_rms_g_limit: float = 0.0,
        on_vibration: Callable[[str, float], None] | None = None,
        tilt_deg_limit: float = 0.0,
        on_tilt: Callable[[str, float], None] | None = None,
    ):
        self.enabled = enabled or (bus is not None)
        self.i2c_bus_num = i2c_bus_num
        self._injected_bus = bus
        self._bus: Any | None = bus
        self._drivers: dict[str, ADXL345] = {}
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self._poll_count = 0
        self._impact_g_limit = max(0.0, float(impact_g_limit))
        self._on_impact = on_impact
        self._vibration_rms_g_limit = max(0.0, float(vibration_rms_g_limit))
        self._on_vibration = on_vibration
        self._tilt_deg_limit = max(0.0, float(tilt_deg_limit))
        self._on_tilt = on_tilt
        self._fft_windows: dict[str, deque[float]] = {
            name: deque(maxlen=128) for name, _ in self.SENSORS
        }
        self._retry_counts: dict[str, int] = {name: 0 for name, _ in self.SENSORS}
        self._state: dict[str, dict[str, Any]] = {
            name: self._empty_sensor_state(addr, self.enabled)
            for name, addr in self.SENSORS
        }

    @staticmethod
    def _empty_sensor_state(addr: int, enabled: bool) -> dict[str, Any]:
        return {
            "enabled": enabled,
            "address": f"0x{addr:02X}",
            "ready": False,
            "fault": None if enabled else "disabled",
            "fault_count": 0,
            "samples_total": 0,
            "last_batch_count": 0,
            "latest_m_s2": None,
            "rms_g": None,
            "peak_g": None,
            "dominant_hz": None,
            "tilt_deg": None,
            "last_read_ts": None,
        }

    def start(self) -> None:
        if not self.enabled:
            return
        with self._lock:
            if self._bus is None:
                try:
                    from smbus2 import SMBus  # type: ignore
                    self._bus = SMBus(self.i2c_bus_num)
                except Exception as exc:
                    logger.warning("ADXL345 I2C bus %d unavailable: %s", self.i2c_bus_num, exc)
                    for name, addr in self.SENSORS:
                        self._state[name] = self._empty_sensor_state(addr, True)
                        self._state[name]["fault"] = f"i2c bus unavailable: {exc}"
                    return
        self.reconfigure()
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run_loop, name="adxl-i2c-poll", daemon=True)
        self._thread.start()

    def _run_loop(self) -> None:
        while not self._stop_evt.is_set():
            self.poll()
            time.sleep(0.05)

    def reconfigure(self) -> dict[str, dict[str, Any]]:
        """Explicitly (re)configure both ADXL345 sensors; clears latched faults on success."""
        with self._lock:
            if not self.enabled or self._bus is None:
                return {name: dict(st) for name, st in self._state.items()}
            for name, addr in self.SENSORS:
                drv = self._drivers.get(name) or ADXL345(self._bus, address=addr)
                self._drivers[name] = drv
                st = self._state[name]
                try:
                    drv.configure()
                    st["ready"] = True
                    st["fault"] = None
                    self._retry_counts[name] = 0
                except Exception as exc:
                    st["ready"] = False
                    st["fault"] = str(exc)
                    st["fault_count"] = int(st.get("fault_count", 0)) + 1
                    logger.warning("ADXL345 %s (0x%02X) configure failed: %s", name, addr, exc)
            return {name: dict(st) for name, st in self._state.items()}

    def _compute_fft_hz(self, window: deque[float], fs_hz: float = 100.0) -> float | None:
        if len(window) < 32:
            return None
        try:
            import numpy as np  # type: ignore

            arr = np.asarray(window, dtype=np.float64)
            arr = arr - np.mean(arr)
            if float(np.std(arr)) < 1e-4:
                return 0.0
            spec = np.abs(np.fft.rfft(arr))
            freqs = np.fft.rfftfreq(len(arr), d=1.0 / fs_hz)
            if len(spec) <= 1:
                return 0.0
            idx = int(np.argmax(spec[1:]) + 1)
            return round(float(freqs[idx]), 2)
        except Exception:
            return None

    def poll(self) -> None:
        """Drain stream FIFOs for ready sensors and compute RMS/peak/FFT/tilt."""
        if not self.enabled:
            return
        self._poll_count += 1
        verify_now = (self._poll_count % 20) == 1
        impact_events: list[tuple[str, float]] = []
        vibration_events: list[tuple[str, float]] = []
        tilt_events: list[tuple[str, float]] = []

        with self._lock:
            if not self._drivers:
                return
            now = time.time()
            for name, drv in self._drivers.items():
                st = self._state[name]
                if not drv.ready:
                    st["ready"] = False
                    continue
                try:
                    batch = drv.read_batch(verify_config=verify_now)
                except SensorFault as exc:
                    st["fault_count"] = int(st.get("fault_count", 0)) + 1
                    if "FIFO" in str(exc) and self._retry_counts[name] < 3:
                        self._retry_counts[name] += 1
                        try:
                            drv.configure()
                            st["ready"] = True
                            st["fault"] = f"transient FIFO overrun recovered ({self._retry_counts[name]}/3)"
                            continue
                        except Exception:
                            pass
                    st["ready"] = False
                    st["fault"] = str(exc)
                    logger.warning("ADXL345 %s fault: %s", name, exc)
                    continue
                except Exception as exc:
                    st["ready"] = False
                    st["fault"] = f"unexpected read error: {exc}"
                    st["fault_count"] = int(st.get("fault_count", 0)) + 1
                    logger.warning("ADXL345 %s unexpected error: %s", name, exc)
                    continue

                self._retry_counts[name] = 0
                st["ready"] = True
                st["fault"] = None
                st["last_read_ts"] = now
                n = len(batch.acceleration_m_s2)
                st["last_batch_count"] = n
                if n == 0:
                    continue
                st["samples_total"] += n
                last_xyz = batch.acceleration_m_s2[-1]
                st["latest_m_s2"] = [round(v, 3) for v in last_xyz]

                mags_g = [
                    math.sqrt(x * x + y * y + z * z) / G_STANDARD
                    for (x, y, z) in batch.acceleration_m_s2
                ]
                mean_g = sum(mags_g) / n
                ac_rms = math.sqrt(sum((m - mean_g) ** 2 for m in mags_g) / n)
                peak_g = max(mags_g)
                st["rms_g"] = round(ac_rms, 4)
                st["peak_g"] = round(peak_g, 4)

                # Stationary tilt angle relative to +Z gravity vector
                lx, ly, lz = last_xyz
                norm = math.sqrt(lx * lx + ly * ly + lz * lz)
                if norm > 1e-3:
                    st["tilt_deg"] = round(math.degrees(math.acos(max(-1.0, min(1.0, lz / norm)))), 2)

                win = self._fft_windows[name]
                win.extend(mags_g)
                st["dominant_hz"] = self._compute_fft_hz(win, fs_hz=float(batch.output_rate_hz))

                if self._impact_g_limit > 0.0 and peak_g >= self._impact_g_limit:
                    impact_events.append((name, peak_g))
                if self._vibration_rms_g_limit > 0.0 and ac_rms >= self._vibration_rms_g_limit:
                    vibration_events.append((name, ac_rms))
                if (
                    self._tilt_deg_limit > 0.0
                    and st["tilt_deg"] is not None
                    and st["tilt_deg"] >= self._tilt_deg_limit
                ):
                    tilt_events.append((name, float(st["tilt_deg"])))

        if self._on_impact is not None:
            for sensor_name, peak_g in impact_events:
                self._on_impact(sensor_name, peak_g)
        if self._on_vibration is not None:
            for sensor_name, rms_g in vibration_events:
                self._on_vibration(sensor_name, rms_g)
        if self._on_tilt is not None:
            for sensor_name, tilt_deg in tilt_events:
                self._on_tilt(sensor_name, tilt_deg)

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        with self._lock:
            for name, drv in self._drivers.items():
                try:
                    if drv.ready:
                        drv.standby()
                except Exception as exc:
                    logger.warning("ADXL345 %s standby failed: %s", name, exc)
                self._state[name]["ready"] = False
            if self._bus is not None and self._injected_bus is None:
                try:
                    self._bus.close()
                except Exception:
                    pass
                self._bus = None

    def snapshot(self) -> dict[str, dict[str, Any]]:
        with self._lock:
            return {name: dict(st) for name, st in self._state.items()}


class ArmothyPortalController:
    def __init__(
        self,
        port: str | None = None,
        baudrate: int = DEFAULT_BAUDRATE,
        transport: LineTransport | None = None,
        data_dir: Path | None = None,
        adxl_enabled: bool = False,
        i2c_bus_num: int = 1,
        adxl_bus: Any | None = None,
        pi5_gpio_enabled: bool | None = None,
        pi5_gpio: Pi5GpioController | None = None,
        pi5_require_hardware: bool | None = None,
        camera_index: int | None = None,
    ):
        self.port = port or ""
        self.baudrate = baudrate
        self._transport: LineTransport | None = transport
        self._injected_transport = transport is not None
        self._bridge: ArmothyEsp32Bridge | None = (
            ArmothyEsp32Bridge(transport, ARMOTHY_UR_7DOF_JOINTS) if transport is not None else None
        )
        impact_limit = float(os.environ.get("ARMOTHY_IMPACT_G_LIMIT", "0.0") or "0.0")
        vibration_limit = float(os.environ.get("ARMOTHY_VIBRATION_RMS_G_LIMIT", "0.0") or "0.0")
        tilt_limit = float(os.environ.get("ARMOTHY_TILT_DEG_LIMIT", "0.0") or "0.0")
        self._adxl = AdxlMonitor(
            enabled=adxl_enabled,
            i2c_bus_num=i2c_bus_num,
            bus=adxl_bus,
            impact_g_limit=impact_limit,
            on_impact=self._on_adxl_impact,
            vibration_rms_g_limit=vibration_limit,
            on_vibration=self._on_adxl_vibration,
            tilt_deg_limit=tilt_limit,
            on_tilt=self._on_adxl_tilt,
        )
        gpio_hardware_requested = os.environ.get("ARMOTHY_PI5_GPIO", "0") == "1"
        use_pi5 = (
            pi5_gpio_enabled
            if pi5_gpio_enabled is not None
            else gpio_hardware_requested
        )
        req_hw = gpio_hardware_requested or (
            pi5_require_hardware
            if pi5_require_hardware is not None
            else (os.environ.get("ARMOTHY_PI5_REQUIRE_HARDWARE", "0") == "1")
        )
        self._pi5_gpio: Pi5GpioController | None = (
            pi5_gpio
            if pi5_gpio is not None
            else (Pi5GpioController(require_hardware=req_hw) if use_pi5 else None)
        )
        cam_env = os.environ.get("ARMOTHY_CAMERA_INDEX")
        resolved_cam = camera_index if camera_index is not None else (int(cam_env) if cam_env else None)
        self._camera = CameraManager(device_index=resolved_cam)

        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._home_edge_evt = threading.Event()
        self._estop_dispatch_lock = threading.Lock()
        self._thread: threading.Thread | None = None

        self._last_telem: Esp32Telemetry | None = None
        self._last_telem_monotonic: float | None = None
        self._consecutive_serial_errors = 0
        self._serial_reconnects = 0
        self._reconnect_attempt = 0
        self._next_reconnect_t = 0.0
        self._last_error: str | None = None
        self._pi5_following_error_enabled = True
        self._pi5_fault_reason: str | None = None
        self._pi5_homing: dict[str, dict[str, Any]] = {}
        self._operator_id: str | None = None

        env_data = os.environ.get("ARMOTHY_DATA_DIR")
        self._data_dir = data_dir or (Path(env_data) if env_data else (Path(__file__).resolve().parent / "data"))
        self._data_dir.mkdir(parents=True, exist_ok=True)
        self._seq_file = self._data_dir / "sequences.json"

        self._rec_file = None
        self._rec_path: Path | None = None
        self._rec_count = 0
        self._blackbox_ring: deque[dict[str, Any]] = deque(maxlen=BLACKBOX_RING_MAXLEN)
        self._last_sys_health_t = 0.0
        self._sys_health_cache: dict[str, Any] = _read_pi5_system_health(self._data_dir)
        self._last_snapshot: dict[str, Any] = self._empty_snapshot()
        self._pi5_inputs: dict[str, Any] | None = None
        self._pi5_input_error: str | None = None

        if self._pi5_gpio is not None:
            self._pi5_gpio.set_ext_estop_callback(self._on_external_estop)
            self._pi5_gpio.set_home_edge_callback(self._on_pi5_home_edge)

    def _pi5_hw_info(self) -> tuple[bool, str]:
        if self._pi5_gpio is None:
            return False, "disabled"
        return self._pi5_gpio.hardware_mode, self._pi5_gpio.backend_name

    def _empty_snapshot(self) -> dict[str, Any]:
        zero_pose = fk_7dof([0.0] * 7)
        hw_mode, backend_name = self._pi5_hw_info()
        return {
            "ts": time.time(),
            "ms": 0,
            "connected": self._bridge is not None,
            "stale_telemetry": False,
            "last_error": self._last_error,
            "port": self.port,
            "fault_hold": False,
            "fault": "",
            "en_grav": False,
            "en_other": False,
            "homed": [False] * 6,
            "mode": [0] * 6,
            "ext_estop_asserted": False,
            "pi5_gpio_hardware_mode": hw_mode,
            "pi5_gpio_backend": backend_name,
            "operator_id": None,
            "recording": False,
            "joints": {name: self._empty_joint() for name in ALL_JOINTS},
            "fk": {"x": round(zero_pose.x, 5), "y": round(zero_pose.y, 5), "z": round(zero_pose.z, 5)},
            "gripper": {
                "opening_mm": ARMOTHY_GRIPPER.max_opening_mm,
                "steps": ARMOTHY_GRIPPER.opening_mm_to_steps(ARMOTHY_GRIPPER.max_opening_mm),
                "transport": "pi5_gpio" if hw_mode else ("pi5_gpio_mock" if self._pi5_gpio else "esp32_pty"),
            },
            "joints_6dof_deg": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "joints_7dof_deg": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "adxl": self._adxl.snapshot(),
            "system": dict(self._sys_health_cache, serial_reconnects=self._serial_reconnects),
            "camera": self._camera.status(),
        }

    @staticmethod
    def _empty_joint() -> dict[str, Any]:
        return {
            "angle_deg": 0.0,
            "angle_rad": 0.0,
            "steps": 0,
            "speed_hz": 0.0,
            "speed_deg_s": 0.0,
            "enc_counts": 0,
            "enc_deg": 0.0,
            "following_error_deg": 0.0,
            "enc_ab": None,
            "enc_fault": False,
            "home_switch": False,
        }

    def _try_open_serial_locked(self) -> bool:
        if self._injected_transport or not self.port:
            return self._bridge is not None
        try:
            self._transport = SerialLineTransport(
                port=self.port, baudrate=self.baudrate, timeout_s=0.005
            )
            self._bridge = ArmothyEsp32Bridge(self._transport, ARMOTHY_UR_7DOF_JOINTS)
            self._bridge.configure_safety_limits()
            self._last_error = None
            self._consecutive_serial_errors = 0
            self._reconnect_attempt = 0
            return True
        except Exception as exc:
            self._last_error = f"serial open failed: {exc}"
            logger.warning("Failed to open serial port %s: %s", self.port, exc)
            self._transport = None
            self._bridge = None
            delay = RECONNECT_BACKOFF_STEPS_S[min(self._reconnect_attempt, len(RECONNECT_BACKOFF_STEPS_S) - 1)]
            self._reconnect_attempt += 1
            self._next_reconnect_t = time.monotonic() + delay
            return False

    def start(self) -> None:
        self._adxl.start()
        self._camera.start()
        with self._lock:
            self._last_snapshot["adxl"] = self._adxl.snapshot()
            self._last_snapshot["camera"] = self._camera.status()
            if self._bridge is None and self.port:
                self._try_open_serial_locked()
            self._last_snapshot["connected"] = self._bridge is not None
            self._last_snapshot["last_error"] = self._last_error
        self._stop.clear()
        self._thread = threading.Thread(target=self._poll_loop, name="armothy-portal-poll", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._adxl.stop()
        self._camera.stop()
        with self._lock:
            self.stop_recording()
            if self._pi5_gpio is not None:
                try:
                    self._pi5_gpio.close()
                except Exception as exc:
                    logger.warning("Error closing Pi 5 GPIO controller: %s", exc)
            if self._transport is not None and hasattr(self._transport, "close"):
                try:
                    self._transport.close()  # type: ignore[attr-defined]
                except Exception as exc:
                    logger.warning("Error closing serial transport: %s", exc)
            self._transport = None
            self._bridge = None
            self._last_snapshot["connected"] = False
            self._pi5_inputs = None
            self._last_snapshot["adxl"] = self._adxl.snapshot()

    def _rotate_jsonl_logs(self) -> None:
        try:
            files = sorted(self._data_dir.glob("*.jsonl"), key=lambda p: p.stat().st_mtime, reverse=True)
            for old in files[MAX_LOG_FILES:]:
                old.unlink(missing_ok=True)
        except OSError:
            pass

    def _flush_blackbox_locked(self, reason: str) -> None:
        if not self._blackbox_ring:
            return
        try:
            safe = "".join(c for c in reason if c.isalnum() or c in ("-", "_"))[:32] or "fault"
            stamp = time.strftime("%Y%m%d-%H%M%S")
            out = self._data_dir / f"blackbox-{safe}-{stamp}.jsonl"
            with out.open("w", encoding="utf-8") as fh:
                for entry in self._blackbox_ring:
                    fh.write(json.dumps(entry) + "\n")
            self._rotate_jsonl_logs()
        except OSError as exc:
            logger.warning("Failed to flush black-box ring buffer: %s", exc)

    def _trigger_pi5_fault(self, reason: str, *, notified_bridge=None) -> None:
        """Latch gravity-safe FAULT_HOLD (keeps EN_GRAVITY ON for J2/J3/J4) and stop ULN2003 gripper."""
        self._pi5_homing.clear()
        self._pi5_fault_reason = reason
        if self._pi5_gpio is not None:
            try:
                self._pi5_gpio.emergency_stop()
            except Exception as exc:
                logger.error("Pi 5 gripper shutdown failed during %s: %s", reason, exc)
        logger.warning("Pi 5 supervisor fault -> gravity-safe FAULT_HOLD: %s", reason)
        if self._bridge is not None:
            if self._bridge is not notified_bridge:
                try:
                    self._bridge.estop(drop_torque=False)
                except Exception as exc:
                    logger.error("Failed to transmit ESTOP on Pi 5 fault (%s): %s", reason, exc)
            for sup in self._bridge.supervisors.values():
                sup.e_stop(reason=reason, drop_torque=False)
        self._last_snapshot["fault_hold"] = True
        self._last_snapshot["fault"] = reason
        self._flush_blackbox_locked(reason)

    def _on_adxl_impact(self, sensor_name: str, peak_g: float) -> None:
        with self._lock:
            if self._pi5_fault_reason is None:
                self._trigger_pi5_fault(f"adxl_impact_{sensor_name}_{peak_g:.2f}g")

    def _on_adxl_vibration(self, sensor_name: str, rms_g: float) -> None:
        with self._lock:
            if self._pi5_fault_reason is None:
                self._trigger_pi5_fault(f"adxl_vibration_{sensor_name}_{rms_g:.3f}g")

    def _on_adxl_tilt(self, sensor_name: str, tilt_deg: float) -> None:
        with self._lock:
            if self._pi5_fault_reason is None:
                self._trigger_pi5_fault(f"adxl_tilt_{sensor_name}_{tilt_deg:.1f}deg")

    def _on_external_estop(self) -> None:
        """Non-blocking edge callback when J36 / BCM 21 E-Stop asserts."""
        # Pi5GpioController already de-energized ULN2003 coils before calling us.
        if not self._estop_dispatch_lock.acquire(blocking=False):
            return

        def dispatch():
            try:
                bridge = self._bridge
                if bridge is not None:
                    try:
                        bridge.transport.write_line("ESTOP")
                    except Exception:
                        logger.exception("Emergency serial write failed")
                        bridge = None
                with self._lock:
                    self._trigger_pi5_fault("external_estop_bcm21", notified_bridge=bridge)
            finally:
                self._estop_dispatch_lock.release()

        threading.Thread(target=dispatch, name="armothy-ext-estop", daemon=True).start()

    def _on_pi5_home_edge(self, axis: str, _triggered: bool) -> None:
        """Hardware edge wakeup for J3..J6 home switches.

        Never takes self._lock or performs serial I/O on the GPIO callback thread (which
        would delay the BCM 21 E-Stop callback); it only wakes the poll loop immediately.
        """
        if axis in self._pi5_homing:
            self._home_edge_evt.set()

    @staticmethod
    def _home_stage_deadline(start_ns: int, travel_steps: int, rate_hz: float) -> int:
        # Allow for the speed ramp, timer quantization and switch debounce.
        budget_s = 1.0 + 1.25 * travel_steps / rate_hz
        return start_ns + math.ceil(budget_s * 1e9)

    def service_pi5_homing(self, now_ns: int | None = None) -> None:
        """Advance Pi 5-coordinated 2-stage debounced homing for J3..J6."""
        with self._lock:
            if self._pi5_gpio is None or self._bridge is None or not self._pi5_homing:
                return
            if self._pi5_fault_reason is not None or (
                self._last_telem is not None and self._last_telem.fault_hold
            ):
                self._pi5_homing.clear()
                return
            ts_ns = time.monotonic_ns() if now_ns is None else now_ns
            homes = self._pi5_gpio.read_home_switches()
            pi5_snap = self._pi5_gpio.snapshot()
            for j_name, hstate in list(self._pi5_homing.items()):
                idx = self._bridge.AXIS_INDEX[j_name]
                if ts_ns >= hstate["deadline_ns"]:
                    self._trigger_pi5_fault(f"{j_name.lower()}_home_{hstate['stage']}_timeout")
                    return
                sup = self._bridge.supervisors[j_name]
                sw = bool(homes[j_name])
                ab = pi5_snap.encoder_ab.get(j_name, 0)
                a, b = (ab >> 1) & 1, ab & 1
                if hstate["stage"] == "approach":
                    sup.update_homing(sw, a, b, ts_ns, motor_stopped=False)
                    if sup.state in (JointState.FAULT_HOLD, JointState.FAULT_DISABLED):
                        self._trigger_pi5_fault(sup.status().fault_reason or f"{j_name.lower()}_home_fault")
                        return
                    if sup.state == JointState.HOMING_BACKOFF:
                        self._bridge.stop_axis(j_name)
                        hstate["stage"] = "backoff"
                        hstate["deadline_ns"] = self._home_stage_deadline(
                            ts_ns, hstate["max_backoff_steps"], hstate["backoff_hz"]
                        )
                        self._bridge.home_jog(
                            j_name,
                            direction=hstate["direction"],
                            speed_hz=hstate["backoff_hz"],
                            max_steps=hstate["max_backoff_steps"],
                            stage=1,
                        )
                elif hstate["stage"] == "backoff":
                    sup.update_homing(sw, a, b, ts_ns, motor_stopped=False)
                    if sup.state in (JointState.FAULT_HOLD, JointState.FAULT_DISABLED):
                        self._trigger_pi5_fault(sup.status().fault_reason or f"{j_name.lower()}_home_fault")
                        return
                    if sup.debouncer.state is False:
                        self._bridge.stop_axis(j_name)
                        hstate["stage"] = "wait_stop"
                        hstate["stop_sample"] = self._last_telem
                        hstate["deadline_ns"] = ts_ns + int(STALE_TELEMETRY_TIMEOUT_S * 1e9)
                elif hstate["stage"] == "wait_stop":
                    if (
                        self._last_telem is not None
                        and self._last_telem is not hstate["stop_sample"]
                        and idx < len(self._last_telem.mode)
                        and self._last_telem.mode[idx] == 0
                    ):
                        sup.update_homing(sw, a, b, ts_ns, motor_stopped=True)
                        if sup.state == JointState.READY:
                            self._bridge.zero_axis(j_name)
                            self._pi5_gpio.reset_encoder(j_name)
                            self._pi5_homing.pop(j_name, None)

    def _sample_pi5_inputs(self) -> Pi5TelemetrySnapshot | None:
        if self._pi5_gpio is None:
            return None
        sample = self._pi5_gpio.snapshot()
        self._pi5_inputs = {
            "sampled_at": time.time(),
            "encoders": sample.encoders,
            "encoder_ab": sample.encoder_ab,
            "encoder_faults": sample.encoder_faults,
            "home_switches": sample.home_switches,
            "ext_estop_asserted": sample.ext_estop_asserted,
        }
        self._pi5_input_error = None
        return sample

    def _poll_loop(self) -> None:
        while not self._stop.is_set():
            fast_poll = False
            with self._lock:
                # Refresh cached ADXL & Pi 5 system health without touching I2C under self._lock
                self._last_snapshot["adxl"] = self._adxl.snapshot()
                self._last_snapshot["camera"] = self._camera.status()
                now_mono = time.monotonic()
                if now_mono - self._last_sys_health_t >= 5.0:
                    self._last_sys_health_t = now_mono
                    self._sys_health_cache = _read_pi5_system_health(self._data_dir)
                self._last_snapshot["system"] = dict(
                    self._sys_health_cache, serial_reconnects=self._serial_reconnects
                )

                try:
                    self.service_pi5_homing()
                except Exception as exc:
                    logger.error("Pi 5 homing service error: %s", exc)
                    self._trigger_pi5_fault(f"pi5_homing_error: {exc}")

                fast_poll = bool(self._pi5_homing)

                pi5_sample = None
                try:
                    pi5_sample = self._sample_pi5_inputs()
                except Exception as exc:
                    self._pi5_inputs = None
                    self._pi5_input_error = str(exc)
                    if self._pi5_fault_reason is None:
                        self._trigger_pi5_fault(f"pi5_gpio_read_error: {exc}")

                # Exponential-backoff serial auto-reconnect when disconnected
                if self._bridge is None and self.port and not self._injected_transport:
                    if now_mono >= self._next_reconnect_t:
                        if self._try_open_serial_locked():
                            self._serial_reconnects += 1
                            self._last_snapshot["connected"] = True
                            self._last_snapshot["last_error"] = None
                            logger.info("Reconnected to ESP32 serial port %s", self.port)

                if self._bridge is not None:
                    try:
                        self._bridge.ping()
                        latest = self._bridge.poll_telemetry()
                        for reply in self._bridge.drain_replies():
                            if reply["type"] == "err":
                                logger.warning("ESP32 rejected command: %s", reply.get("msg"))
                            else:
                                logger.debug("ESP32 reply: %s", reply)
                        if latest is not None:
                            self._consecutive_serial_errors = 0
                            self._last_error = None
                            self._last_telem_monotonic = time.monotonic()
                            self._ingest_telemetry(latest, pi5_sample)
                        else:
                            self._update_staleness()
                    except OSError as exc:
                        self._consecutive_serial_errors += 1
                        self._last_error = f"serial link error: {exc}"
                        logger.warning(
                            "Serial link error (%d consecutive): %s",
                            self._consecutive_serial_errors,
                            exc,
                        )
                        self._last_snapshot["last_error"] = self._last_error
                        if self._consecutive_serial_errors >= 3:
                            self._last_snapshot["connected"] = False
                            self._last_snapshot["stale_telemetry"] = True
                            if not self._injected_transport:
                                try:
                                    if self._transport is not None and hasattr(self._transport, "close"):
                                        self._transport.close()  # type: ignore[attr-defined]
                                except Exception:
                                    pass
                                self._transport = None
                                self._bridge = None
                                self._pi5_homing.clear()
                                self._next_reconnect_t = time.monotonic() + RECONNECT_BACKOFF_STEPS_S[0]
                    except Exception as exc:
                        self._consecutive_serial_errors += 1
                        self._last_error = f"poll error: {exc}"
                        logger.warning("Telemetry poll error: %s", exc)
                        self._last_snapshot["last_error"] = self._last_error
            # 100 Hz while Pi 5 homing, 20 Hz steady-state; home-switch edges wake immediately.
            self._home_edge_evt.wait(0.01 if fast_poll else 0.05)
            self._home_edge_evt.clear()

    def _update_staleness(self) -> None:
        if self._last_telem_monotonic is None:
            return
        age = time.monotonic() - self._last_telem_monotonic
        stale = age > STALE_TELEMETRY_TIMEOUT_S
        self._last_snapshot["stale_telemetry"] = stale
        if stale and not self._last_error:
            self._last_snapshot["last_error"] = f"no telemetry for {age:.1f}s"

    def _ingest_telemetry(self, t: Esp32Telemetry, pi5_snap: Pi5TelemetrySnapshot | None) -> None:
        self._last_telem = t
        assert self._bridge is not None

        homed_7 = [bool(t.homed[i]) if i < len(t.homed) else False for i in range(7)]
        mode_7 = [int(t.mode[i]) if i < len(t.mode) else 0 for i in range(7)]
        steps_7 = [int(t.steps[i]) if i < len(t.steps) else 0 for i in range(7)]
        speed_7 = [float(t.speed_hz[i]) if i < len(t.speed_hz) else 0.0 for i in range(7)]

        for name, idx in self._bridge.AXIS_INDEX.items():
            sup = self._bridge.supervisors.get(name)
            if sup is None:
                continue
            if (
                not t.fault_hold
                and homed_7[idx]
                and not sup.homed
                and sup.state.value not in ("fault_hold", "fault_disabled")
            ):
                sup.sync_external_homed(commanded_steps=steps_7[idx])

        q_all_rad = [
            ARMOTHY_UR_7DOF_JOINTS[f"J{k + 1}"].steps_to_angle(steps_7[k])
            for k in range(7)
        ]
        pose = fk_7dof(q_all_rad)

        joints_dict: dict[str, Any] = {}
        for idx, name in enumerate(ALL_JOINTS):
            cfg = ARMOTHY_UR_7DOF_JOINTS[name]
            q_rad = q_all_rad[idx]
            deg = math.degrees(q_rad)
            spd_hz = speed_7[idx]
            spd_deg = spd_hz * (360.0 / cfg.steps_per_output_rev)
            if idx < 2:
                enc_c = t.enc[idx]
                enc_deg = enc_c * (360.0 / cfg.encoder_counts_per_rev)
                enc_ab = t.enc_ab[idx]
                enc_fault = bool(t.enc_fault[idx])
                home_sw = (
                    bool(pi5_snap.home_switches.get(name, False))
                    if (pi5_snap is not None and self._pi5_gpio is not None and self._pi5_gpio.hardware_mode)
                    else bool(t.home[idx])
                )
            elif pi5_snap is not None:
                if (homed_7[idx] and idx < min(len(t.mode), len(t.steps))
                        and name in pi5_snap.encoders and not t.fault_hold):
                    self._bridge.supervisors[name].observe_controller_motion(
                        t.steps[idx], t.mode[idx] == 0, pi5_snap.encoders[name]
                    )
                enc_c = pi5_snap.encoders.get(name, 0)
                enc_deg = enc_c * (360.0 / cfg.encoder_counts_per_rev)
                enc_ab = pi5_snap.encoder_ab.get(name)
                enc_fault = bool(pi5_snap.encoder_faults.get(name, 0) > 0)
                home_sw = bool(pi5_snap.home_switches.get(name, False))
            else:
                enc_c = 0
                enc_deg = 0.0
                enc_ab = None
                enc_fault = False
                home_sw = False

            joints_dict[name] = {
                "angle_deg": round(deg, 3),
                "angle_rad": round(q_rad, 6),
                "steps": steps_7[idx],
                "speed_hz": round(spd_hz, 2),
                "speed_deg_s": round(spd_deg, 2),
                "enc_counts": enc_c,
                "enc_deg": round(enc_deg, 3),
                "following_error_deg": round(abs(deg - enc_deg), 3),
                "enc_ab": enc_ab,
                "enc_fault": enc_fault,
                "home_switch": home_sw,
            }

        # Active Pi 5 closed-loop supervisor checks: External E-Stop + J3..J7 encoder fault & following error
        if pi5_snap is not None and not t.fault_hold and self._pi5_fault_reason is None:
            if pi5_snap.ext_estop_asserted:
                self._trigger_pi5_fault("external_estop_bcm21")
            else:
                for j_idx, j_name in ((2, "J3"), (3, "J4"), (4, "J5"), (5, "J6"), (6, "J7")):
                    cfg7 = ARMOTHY_UR_7DOF_JOINTS[j_name]
                    if pi5_snap.encoder_faults.get(j_name, 0) > 0:
                        self._trigger_pi5_fault(f"{j_name.lower()}_encoder_fault")
                        break
                    if (
                        self._pi5_following_error_enabled
                        and homed_7[j_idx]
                        and j_name not in self._pi5_homing
                    ):
                        enc_rad = pi5_snap.encoders.get(j_name, 0) * (math.tau / cfg7.encoder_counts_per_rev)
                        if abs(q_all_rad[j_idx] - enc_rad) > cfg7.following_error_limit_rad:
                            self._trigger_pi5_fault(f"{j_name.lower()}_following_error")
                            break

        fault_hold_effective = bool(t.fault_hold or self._pi5_fault_reason is not None)
        if self._pi5_fault_reason is not None and t.fault in ("", "host_estop_hold"):
            fault_str = self._pi5_fault_reason
        else:
            fault_str = t.fault

        hw_mode, backend_name = self._pi5_hw_info()
        if pi5_snap is not None:
            grip_mm_val = pi5_snap.gripper_opening_mm
            grip_steps_val = pi5_snap.gripper_steps
            grip_transport = "pi5_gpio" if pi5_snap.hardware_mode else "pi5_gpio_mock"
        else:
            grip_mm_val = round(t.grip_mm, 1) if t.grip_mm is not None else None
            grip_steps_val = t.grip_steps
            grip_transport = "pi5_gpio_unavailable" if t.grip_owned_by_pi5 else "esp32_pty"

        snap = {
            "ts": time.time(),
            "ms": t.ms,
            "connected": True,
            "stale_telemetry": False,
            "last_error": None,
            "port": self.port,
            "fault_hold": fault_hold_effective,
            "fault": fault_str,
            "en_grav": t.en_grav,
            "en_other": t.en_other,
            "homed": homed_7,
            "mode": mode_7,
            "ext_estop_asserted": bool(pi5_snap.ext_estop_asserted) if pi5_snap is not None else False,
            "pi5_gpio_hardware_mode": hw_mode,
            "pi5_gpio_backend": backend_name,
            "operator_id": self._operator_id,
            "recording": self._rec_file is not None,
            "joints": joints_dict,
            "fk": {"x": round(pose.x, 5), "y": round(pose.y, 5), "z": round(pose.z, 5)},
            "gripper": {
                "opening_mm": grip_mm_val,
                "steps": grip_steps_val,
                "transport": grip_transport,
                "homing": bool(pi5_snap.gripper_homing) if pi5_snap is not None else False,
                "homed": bool(pi5_snap.gripper_homed) if pi5_snap is not None else False,
                "home_fault": pi5_snap.gripper_home_fault if pi5_snap is not None else None,
            },
            "joints_6dof_deg": [round(math.degrees(q), 2) for q in q_all_rad],
            "joints_7dof_deg": [round(math.degrees(q), 2) for q in q_all_rad],
            "adxl": self._adxl.snapshot(),
            "system": dict(self._sys_health_cache, serial_reconnects=self._serial_reconnects),
            "camera": self._camera.status(),
        }
        self._last_snapshot = snap
        self._blackbox_ring.append(snap)

        if self._rec_file is not None:
            self._rec_file.write(json.dumps(snap) + "\n")
            self._rec_count += 1

    # --- ADXL345 Control ---
    def reconfigure_adxl(self) -> dict[str, Any]:
        status = self._adxl.reconfigure()
        with self._lock:
            self._last_snapshot["adxl"] = status
        return {"ok": True, "adxl": status}

    # --- Camera ---
    def camera_status(self) -> dict[str, Any]:
        return self._camera.status()

    def camera_snapshot_jpeg(self) -> bytes | None:
        return self._camera.latest_jpeg()

    def camera_mjpeg_stream(self):
        return self._camera.mjpeg_frames()

    # --- Operator Lease ---
    def acquire_lease(self, client_id: str, force: bool = False) -> dict[str, Any]:
        with self._lock:
            if self._operator_id is None or self._operator_id == client_id or force:
                self._operator_id = client_id
                self._last_snapshot["operator_id"] = self._operator_id
                logger.info("AUDIT lease_acquire client=%s force=%s granted=True", client_id, force)
                return {"operator_id": self._operator_id, "granted": True}
            return {"operator_id": self._operator_id, "granted": False}

    def release_lease(self, client_id: str) -> dict[str, Any]:
        with self._lock:
            if self._operator_id == client_id:
                self._operator_id = None
                self._last_snapshot["operator_id"] = None
                logger.info("AUDIT lease_release client=%s", client_id)
            return {"operator_id": self._operator_id}

    def on_ws_disconnect(self, client_id: str) -> None:
        with self._lock:
            if self._operator_id != client_id:
                return
            moving = (
                self._last_telem is not None and any(m != 0 for m in self._last_telem.mode)
            ) or bool(self._pi5_homing)
            self._operator_id = None
            self._last_snapshot["operator_id"] = None
            if moving:
                self._trigger_pi5_fault("operator_disconnected_during_motion")
            elif self._pi5_gpio is not None:
                # The Pi gripper can be active while all six ESP32 axes are idle.
                self._pi5_gpio.emergency_stop()

    def _require_operator(self, client_id: str | None) -> ArmothyEsp32Bridge:
        if self._bridge is None:
            raise RuntimeError("Not connected to ESP32 / simulator serial port")
        if not client_id or not client_id.strip():
            raise LeaseError("Missing X-Client-Id header")
        if self._operator_id is None:
            raise LeaseError("No active operator lease; call POST /api/lease/acquire first")
        if client_id != self._operator_id:
            raise LeaseError(f"Control lease is currently held by {self._operator_id}")
        return self._bridge

    def _require_no_fault_or_estop(self) -> None:
        if self._pi5_fault_reason is not None:
            raise RuntimeError(f"Motion blocked while Pi 5 fault is latched: {self._pi5_fault_reason}")
        if self._last_telem is not None and self._last_telem.fault_hold:
            raise RuntimeError(f"Motion blocked while ESP32 FAULT_HOLD is active: {self._last_telem.fault}")
        self._require_estop_released()

    def _require_estop_released(self) -> None:
        if self._estop_dispatch_lock.locked():
            raise RuntimeError("Motion blocked while External E-Stop is being dispatched")
        if self._pi5_gpio is not None and self._pi5_gpio.read_ext_estop():
            raise RuntimeError("Motion blocked while External E-Stop (BCM 21) is asserted")

    # --- Queries ---
    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            result = dict(self._last_snapshot, pi5_homing_axes=list(self._pi5_homing), pi5_inputs=self._pi5_inputs,
                          pi5_input_error=self._pi5_input_error)
            if self._pi5_gpio is not None:
                result["ext_estop_asserted"] = (
                    self._pi5_inputs["ext_estop_asserted"] if self._pi5_inputs is not None else None
                )
            return result

    def config_summary(self) -> dict[str, Any]:
        joints = {}
        for name, cfg in ARMOTHY_UR_7DOF_JOINTS.items():
            joints[name] = {
                "gear_ratio": cfg.gear_ratio,
                "microsteps_per_rev": cfg.steps_per_output_rev,
                "encoder_cpr": cfg.encoder_slots * 4,
                "min_deg": round(math.degrees(cfg.min_angle_rad), 2),
                "max_deg": round(math.degrees(cfg.max_angle_rad), 2),
                "max_speed_deg_s": round(math.degrees(cfg.max_speed_rad_s), 2),
                "max_accel_deg_s2": round(math.degrees(cfg.max_accel_rad_s2), 2),
                "following_error_limit_deg": round(math.degrees(cfg.following_error_limit_rad), 2),
                "gravity_loaded": cfg.gravity_loaded,
            }
        return {
            "shoulder_height_m": SHOULDER_HEIGHT_M,
            "upper_arm_len_m": UPPER_ARM_LEN_M,
            "forearm_len_m": FOREARM_LEN_M,
            "baudrate": self.baudrate,
            "joints": joints,
        }

    def _current_q6_rad(self) -> list[float]:
        joints = self._last_snapshot.get("joints", {})
        return [float(joints.get(name, {}).get("angle_rad", 0.0)) for name in ALL_JOINTS]

    def _solve_ik_6dof_branches(
        self, x: float, y: float, z: float, rpy_rad: list[float] | None = None
    ) -> list[list[float]]:
        yaw_primary = math.atan2(y, x) if math.hypot(x, y) > 1e-6 else 0.0
        yaw_flipped = math.atan2(-y, -x) if math.hypot(x, y) > 1e-6 else 0.0
        seeds = [
            [yaw_primary, 0.35, 0.0, 0.65, 0.3, 0.0, 0.0],
            [yaw_flipped, -0.35, 0.0, -0.65, -0.3, 0.0, 0.0],
        ]
        sols: list[list[float]] = []
        last_err: Exception | None = None
        for seed in seeds:
            try:
                q = ik_7dof(x, y, z, seed_rad=seed, rpy_rad=rpy_rad)
            except ValueError as exc:
                last_err = exc
                continue
            if not any(
                all(abs(a - b) < math.radians(5.0) for a, b in zip(q, existing))
                for existing in sols
            ):
                sols.append(q)
        if not sols:
            raise last_err or ValueError(f"ik_7dof did not converge to ({x:.3f}, {y:.3f}, {z:.3f})")
        return sols

    def solve_ik(
        self, x: float, y: float, z: float, rpy_deg: list[float] | None = None
    ) -> list[dict[str, Any]]:
        rpy_rad = [math.radians(v) for v in rpy_deg] if rpy_deg is not None else None
        sols = self._solve_ik_6dof_branches(x, y, z, rpy_rad=rpy_rad)
        return [
            {
                "branch": idx,
                "joints_rad": [round(v, 6) for v in q],
                "joints_deg": [round(math.degrees(v), 3) for v in q],
                "collision_violations": check_collision(q),
                "j1_rad": round(q[0], 6),
                "j2_rad": round(q[1], 6),
                "j1_deg": round(math.degrees(q[0]), 3),
                "j2_deg": round(math.degrees(q[1]), 3),
                "j3_deg": round(math.degrees(q[2]), 3),
                "j4_deg": round(math.degrees(q[3]), 3),
                "j5_deg": round(math.degrees(q[4]), 3),
                "j6_deg": round(math.degrees(q[5]), 3),
            }
            for idx, q in enumerate(sols)
        ]

    # --- Commands ---
    def configure_limits(self, client_id: str | None) -> dict[str, Any]:
        with self._lock:
            bridge = self._require_operator(client_id)
            bridge.configure_safety_limits()
            return {"ok": True}

    def set_enables(self, client_id: str | None, gravity_enabled: bool, other_enabled: bool) -> dict[str, Any]:
        with self._lock:
            bridge = self._require_operator(client_id)
            bridge.set_enables(gravity_enabled=gravity_enabled, other_enabled=other_enabled)
            logger.info("AUDIT enables client=%s grav=%s other=%s", client_id, gravity_enabled, other_enabled)
            return {"ok": True, "gravity_enabled": gravity_enabled, "other_enabled": other_enabled}

    def home(self, client_id: str | None, joint: str = "ALL", direction: int = -1) -> dict[str, Any]:
        with self._lock:
            bridge = self._require_operator(client_id)
            self._require_no_fault_or_estop()
            if self._pi5_homing and (joint == "ALL" or joint in self._pi5_homing):
                raise RuntimeError("Homing already active for requested joint")
            self._pi5_following_error_enabled = True
            bridge.configure_safety_limits()
            bridge.set_enables(gravity_enabled=True, other_enabled=True)
            if joint == "ALL":
                targets = list(ALL_JOINTS) if self._pi5_gpio is not None else list(ESP32_HOMED_JOINTS)
            else:
                if joint not in ALL_JOINTS:
                    raise ValueError(f"Unknown joint: {joint}")
                targets = [joint]

            for j in targets:
                if j in ESP32_HOMED_JOINTS and not (self._pi5_gpio is not None and self._pi5_gpio.hardware_mode):
                    bridge.start_homing(j, direction=direction)
                else:
                    if self._pi5_gpio is None:
                        raise RuntimeError(
                            f"Pi 5 GPIO driver is required to home {j} "
                            "(enable ARMOTHY_PI5_GPIO=1 or use bench_zero)"
                        )
                    cfg = ARMOTHY_UR_7DOF_JOINTS[j]
                    bridge.supervisors[j].start_homing()
                    app_hz = cfg.step_rate_hz(math.radians(10.0))
                    back_hz = cfg.step_rate_hz(math.radians(3.0))
                    lo = cfg.angle_to_steps(cfg.min_angle_rad)
                    hi = cfg.angle_to_steps(cfg.max_angle_rad)
                    max_app = int(math.ceil(max(1, abs(hi - lo)) * 1.1))
                    max_back = max(100, abs(cfg.angle_to_steps(math.radians(15.0))))
                    self._pi5_homing[j] = {
                        "stage": "approach",
                        "deadline_ns": self._home_stage_deadline(time.monotonic_ns(), max_app, app_hz),
                        "direction": 1 if direction >= 0 else -1,
                        "backoff_hz": back_hz,
                        "max_backoff_steps": max_back,
                    }
                    bridge.home_jog(j, direction=direction, speed_hz=app_hz, max_steps=max_app, stage=0)
            logger.info("AUDIT home client=%s targets=%s dir=%d", client_id, targets, direction)
            return {"ok": True, "homing": targets}

    def bench_zero(
        self,
        client_id: str | None,
        joint: str = "ALL",
        open_loop_bench: bool = True,
    ) -> dict[str, Any]:
        """Zero axes in place for bare-board bench testing without switches/encoders."""
        with self._lock:
            bridge = self._require_operator(client_id)
            self._require_estop_released()
            self._pi5_homing.clear()
            self._pi5_fault_reason = None
            self._pi5_following_error_enabled = not open_loop_bench
            if self._pi5_gpio is not None:
                self._pi5_gpio.clear_encoder_faults()
            bridge.clear_fault_and_rehome()
            bridge.configure_safety_limits()
            if open_loop_bench:
                bridge.set_following_error_enabled(False)
            bridge.set_enables(gravity_enabled=True, other_enabled=True)
            targets = list(ALL_JOINTS) if joint == "ALL" else [joint]
            for j in targets:
                if j not in ALL_JOINTS:
                    raise ValueError(f"Unknown joint: {j}")
                bridge.zero_axis(j)
                bridge.supervisors[j].sync_external_homed(commanded_steps=0)
                if self._pi5_gpio is not None:
                    self._pi5_gpio.reset_encoder(j)
            return {"ok": True, "zeroed": targets, "open_loop_bench": open_loop_bench}

    def move_joint(
        self,
        client_id: str | None,
        joint: str,
        deg: float,
        speed_deg_s: float | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            bridge = self._require_operator(client_id)
            self._require_no_fault_or_estop()
            spd = math.radians(speed_deg_s) if speed_deg_s is not None else None
            steps = bridge.move_joint(joint, math.radians(deg), speed_rad_s=spd)
            return {"ok": True, "joint": joint, "target_deg": deg, "target_steps": steps}

    def move_sync(
        self,
        client_id: str | None,
        j1_deg: float,
        j2_deg: float,
        speed_scale: float = 0.6,
    ) -> dict[str, Any]:
        with self._lock:
            bridge = self._require_operator(client_id)
            self._require_no_fault_or_estop()
            cur_j1 = self._last_snapshot["joints"]["J1"]["angle_rad"]
            cur_j2 = self._last_snapshot["joints"]["J2"]["angle_rad"]
            traj = bridge.move_synchronized(
                {"J1": cur_j1, "J2": cur_j2},
                {"J1": math.radians(j1_deg), "J2": math.radians(j2_deg)},
                speed_scale=speed_scale,
            )
            return {
                "ok": True,
                "j1_deg": j1_deg,
                "j2_deg": j2_deg,
                "duration_s": round(traj.duration_s, 3),
            }

    def move_xyz(
        self,
        client_id: str | None,
        x: float,
        y: float,
        z: float,
        branch: int | None = None,
        speed_scale: float = 0.6,
        rpy_deg: list[float] | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            bridge = self._require_operator(client_id)
            self._require_no_fault_or_estop()
            rpy_rad = [math.radians(v) for v in rpy_deg] if rpy_deg is not None else None
            sols = self._solve_ik_6dof_branches(x, y, z, rpy_rad=rpy_rad)
            cur_q6 = self._current_q6_rad()
            if branch is not None:
                if branch < 0 or branch >= len(sols):
                    raise ValueError(f"branch {branch} out of range (0..{len(sols) - 1})")
                target_q6 = sols[branch]
            else:
                target_q6 = min(
                    sols,
                    key=lambda q: sum(abs(a - b) for a, b in zip(q, cur_q6)),
                )
            violations = check_collision(target_q6)
            if violations:
                raise ValueError("Collision check rejected target pose: " + "; ".join(violations))
            for idx, rad in enumerate(target_q6):
                j_name = ALL_JOINTS[idx]
                sup = bridge.supervisors[j_name]
                if not sup.homed:
                    raise RuntimeError(f"{j_name}: cannot command motion in state {sup.state.value}")
                ARMOTHY_UR_7DOF_JOINTS[j_name].check_target(rad)
            steps = [
                ARMOTHY_UR_7DOF_JOINTS[ALL_JOINTS[idx]].angle_to_steps(target_q6[idx])
                for idx in range(7)
            ]
            scale = max(0.1, min(1.0, float(speed_scale)))
            max_dur_s = 0.5
            for idx in range(7):
                cfg = ARMOTHY_UR_7DOF_JOINTS[ALL_JOINTS[idx]]
                dist = abs(target_q6[idx] - cur_q6[idx])
                if dist > 0.0:
                    dur_i = dist / (0.8 * cfg.max_speed_rad_s * scale)
                    accel_dur = math.sqrt(dist / (0.16 * cfg.max_accel_rad_s2 * scale))
                    max_dur_s = max(max_dur_s, dur_i, accel_dur)
            duration_ms = max(200, math.ceil(max_dur_s * 1000.0))
            bridge.move_all(steps, duration_ms=duration_ms)
            degs = [round(math.degrees(q), 3) for q in target_q6]
            return {
                "ok": True,
                "joints_deg": degs,
                "j1_deg": degs[0],
                "j2_deg": degs[1],
                "duration_s": round(duration_ms / 1000.0, 3),
            }

    def move_all_deg(self, client_id: str | None, degs: list[float], duration_ms: int = 1500) -> dict[str, Any]:
        if len(degs) != 7:
            raise ValueError("degs must contain 7 joint angles (J1..J7)")
        with self._lock:
            bridge = self._require_operator(client_id)
            self._require_no_fault_or_estop()
            rads: list[float] = []
            for idx, d in enumerate(degs):
                j_name = ALL_JOINTS[idx]
                sup = bridge.supervisors[j_name]
                if not sup.homed:
                    raise RuntimeError(f"{j_name}: cannot command motion in state {sup.state.value}")
                rad = math.radians(d)
                ARMOTHY_UR_7DOF_JOINTS[j_name].check_target(rad)
                rads.append(rad)
            violations = check_collision(rads)
            if violations:
                raise ValueError("Collision check rejected target pose: " + "; ".join(violations))
            steps = [
                ARMOTHY_UR_7DOF_JOINTS[ALL_JOINTS[idx]].angle_to_steps(rads[idx])
                for idx in range(7)
            ]
            bridge.move_all(steps, duration_ms=duration_ms)
            return {"ok": True, "degs": degs, "steps": steps, "duration_ms": duration_ms}

    def set_gripper(self, client_id: str | None, opening_mm: float) -> dict[str, Any]:
        with self._lock:
            self._require_no_fault_or_estop()
            bridge = self._require_operator(client_id)
            if self._pi5_gpio is not None:
                clamped = self._pi5_gpio.set_gripper_mm(opening_mm)
                transport = "pi5_gpio" if self._pi5_gpio.hardware_mode else "pi5_gpio_mock"
                return {"ok": True, "opening_mm": clamped, "transport": transport}
            if self._last_telem is not None and self._last_telem.grip_owned_by_pi5:
                raise RuntimeError("Pi 5 GPIO is required to control this gripper")
            bridge.grip(opening_mm)
            return {"ok": True, "opening_mm": opening_mm, "transport": "esp32_pty"}

    def zero_gripper(self, client_id: str | None) -> dict[str, Any]:
        with self._lock:
            self._require_no_fault_or_estop()
            bridge = self._require_operator(client_id)
            if self._pi5_gpio is not None:
                self._pi5_gpio.zero_gripper()
                transport = "pi5_gpio" if self._pi5_gpio.hardware_mode else "pi5_gpio_mock"
                return {"ok": True, "transport": transport}
            if self._last_telem is not None and self._last_telem.grip_owned_by_pi5:
                raise RuntimeError("Pi 5 GPIO is required to control this gripper")
            bridge.grip_zero()
            return {"ok": True, "transport": "esp32_pty"}

    def home_gripper(self, client_id: str | None) -> dict[str, Any]:
        """Begin safe 2-stage debounced homing of the Pi 5 ULN2003 gripper against BCM 7."""
        with self._lock:
            self._require_no_fault_or_estop()
            self._require_operator(client_id)
            if self._pi5_gpio is None:
                raise RuntimeError("Pi 5 GPIO driver is required to home the ULN2003 gripper (ARMOTHY_PI5_GPIO=1)")
            self._pi5_gpio.home_gripper()
            transport = "pi5_gpio" if self._pi5_gpio.hardware_mode else "pi5_gpio_mock"
            logger.info("AUDIT home_gripper client=%s transport=%s", client_id, transport)
            return {"ok": True, "homing": True, "transport": transport}

    def estop(self, drop_torque: bool = False) -> dict[str, Any]:
        """Always allowed from ANY client (never gated by operator lease).

        Stops Pi 5 ULN2003 gripper immediately even when ESP32 serial is disconnected.
        """
        with self._lock:
            self._pi5_homing.clear()
            stopped_pi5 = False
            if self._pi5_gpio is not None:
                self._pi5_gpio.emergency_stop()
                stopped_pi5 = True
            if self._bridge is not None:
                self._bridge.estop(drop_torque=drop_torque)
            elif not stopped_pi5:
                raise RuntimeError("Not connected")
            self._flush_blackbox_locked("estop_drop" if drop_torque else "estop_hold")
            logger.warning("AUDIT estop drop_torque=%s pi5_stopped=%s esp32_connected=%s", drop_torque, stopped_pi5, self._bridge is not None)
            return {"ok": True, "drop_torque": drop_torque, "pi5_gripper_stopped": stopped_pi5}

    def clear_fault(self, client_id: str | None) -> dict[str, Any]:
        with self._lock:
            bridge = self._require_operator(client_id)
            self._require_estop_released()
            self._pi5_homing.clear()
            self._pi5_fault_reason = None
            self._pi5_following_error_enabled = True
            if self._pi5_gpio is not None:
                self._pi5_gpio.clear_encoder_faults()
            bridge.clear_fault_and_rehome()
            logger.info("AUDIT clear_fault client=%s", client_id)
            return {"ok": True}

    # --- Telemetry Recording ---
    def start_recording(self, label: str = "session") -> dict[str, Any]:
        with self._lock:
            self.stop_recording()
            self._rotate_jsonl_logs()
            safe = "".join(c for c in label if c.isalnum() or c in ("-", "_")) or "session"
            stamp = time.strftime("%Y%m%d-%H%M%S")
            self._rec_path = self._data_dir / f"{safe}-{stamp}.jsonl"
            self._rec_file = self._rec_path.open("w", encoding="utf-8")
            self._rec_count = 0
            self._last_snapshot["recording"] = True
            return {"ok": True, "path": str(self._rec_path)}

    def stop_recording(self) -> dict[str, Any]:
        with self._lock:
            path = str(self._rec_path) if self._rec_path else None
            count = self._rec_count
            if self._rec_file is not None:
                self._rec_file.close()
                self._rec_file = None
            self._last_snapshot["recording"] = False
            return {"ok": True, "path": path, "samples": count}

    # --- Saved Waypoint Sequences ---
    def list_sequences(self) -> dict[str, list[dict[str, Any]]]:
        with self._lock:
            if not self._seq_file.exists():
                return {}
            return json.loads(self._seq_file.read_text(encoding="utf-8"))

    def save_sequence(self, name: str, waypoints: list[dict[str, Any]]) -> dict[str, Any]:
        with self._lock:
            seqs = self.list_sequences()
            seqs[name] = waypoints
            self._seq_file.write_text(json.dumps(seqs, indent=2), encoding="utf-8")
            return {"ok": True, "name": name, "count": len(waypoints)}

    def delete_sequence(self, name: str) -> dict[str, Any]:
        with self._lock:
            seqs = self.list_sequences()
            existed = seqs.pop(name, None) is not None
            self._seq_file.write_text(json.dumps(seqs, indent=2), encoding="utf-8")
            return {"ok": True, "deleted": existed}
