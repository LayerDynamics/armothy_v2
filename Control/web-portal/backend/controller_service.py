"""Thread-safe controller service bridging FastAPI/WebSockets to ArmothyEsp32Bridge
and optional dual ADXL345 Pi 5 I2C accelerometers.

Owns:
  - Serial connection to ESP32 (/dev/ttyUSB0 on Pi 5) or SIL PTY (/dev/ttysXXX on Mac)
  - 20 Hz background polling + ESP32 host watchdog keepalive with explicit
    stale-telemetry and serial-disconnect detection (never silently swallowing errors)
  - Optional dual ADXL345 vibration monitor (0x53 base + 0x1D upper arm) using
    the verified Control/firmware/adxl345.py FIFO driver (never fabricating zeros)
  - Single-operator control lease (with universal unblocked E-STOP)
  - Automatic gravity-safe FAULT_HOLD if active operator disconnects mid-move
  - Live FK enrichment, JSONL telemetry recording, and waypoint sequence persistence
"""
from __future__ import annotations

import json
import logging
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[3]
FW_DIR = REPO_ROOT / "Control" / "firmware"
if str(FW_DIR) not in sys.path:
    sys.path.insert(0, str(FW_DIR))

from adxl345 import ADXL345, SensorFault  # noqa: E402
from pi5_gpio import Pi5GpioController  # noqa: E402
from esp32_bridge import (  # noqa: E402
    DEFAULT_BAUDRATE,
    ArmothyEsp32Bridge,
    Esp32Telemetry,
    LineTransport,
    SerialLineTransport,
)
from joints import ARMOTHY_JOINTS, ARMOTHY_UR_6DOF_JOINTS  # noqa: E402
from kinematics import SHOULDER_HEIGHT_M, UPPER_ARM_LEN_M, fk_j1_j2, ik_j1_j2  # noqa: E402

logger = logging.getLogger("armothy.portal")

G_STANDARD = 9.80665
STALE_TELEMETRY_TIMEOUT_S = 2.0


class LeaseError(PermissionError):
    """Raised when a non-controlling client attempts a motion or state mutation."""


class AdxlMonitor:
    """Polls dual ADXL345 accelerometers (0x53 base, 0x1D upper arm) over I2C.

    Uses the verified ADXL345 stream-FIFO reader. Never fabricates zero samples
    when disabled, unconfigured, or faulted; faults latch until explicit
    reconfigure().
    """

    SENSORS = (("base", 0x53), ("upper_arm", 0x1D))

    def __init__(
        self,
        enabled: bool = False,
        i2c_bus_num: int = 1,
        bus: Any | None = None,
    ):
        self.enabled = enabled or (bus is not None)
        self.i2c_bus_num = i2c_bus_num
        self._injected_bus = bus
        self._bus: Any | None = bus
        self._drivers: dict[str, ADXL345] = {}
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
            "samples_total": 0,
            "last_batch_count": 0,
            "latest_m_s2": None,
            "rms_g": None,
            "peak_g": None,
            "last_read_ts": None,
        }

    def start(self) -> None:
        if not self.enabled:
            return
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

    def reconfigure(self) -> dict[str, dict[str, Any]]:
        """Explicitly (re)configure both ADXL345 sensors; clears latched faults on success."""
        if not self.enabled or self._bus is None:
            return self.snapshot()
        for name, addr in self.SENSORS:
            drv = self._drivers.get(name) or ADXL345(self._bus, address=addr)
            self._drivers[name] = drv
            st = self._state[name]
            try:
                drv.configure()
                st["ready"] = True
                st["fault"] = None
            except Exception as exc:
                st["ready"] = False
                st["fault"] = str(exc)
                logger.warning("ADXL345 %s (0x%02X) configure failed: %s", name, addr, exc)
        return self.snapshot()

    def poll(self) -> None:
        """Drain stream FIFOs for ready sensors and compute RMS/peak vibration."""
        if not self.enabled or not self._drivers:
            return
        now = time.time()
        for name, drv in self._drivers.items():
            st = self._state[name]
            if not drv.ready:
                st["ready"] = False
                continue
            try:
                batch = drv.read_batch()
            except SensorFault as exc:
                st["ready"] = False
                st["fault"] = str(exc)
                logger.warning("ADXL345 %s fault: %s", name, exc)
                continue
            except Exception as exc:
                st["ready"] = False
                st["fault"] = f"unexpected read error: {exc}"
                logger.warning("ADXL345 %s unexpected error: %s", name, exc)
                continue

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
            st["rms_g"] = round(ac_rms, 4)
            st["peak_g"] = round(max(mags_g), 4)

    def stop(self) -> None:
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
    ):
        import os as _os
        self.port = port or ""
        self.baudrate = baudrate
        self._transport: LineTransport | None = transport
        self._bridge: ArmothyEsp32Bridge | None = (
            ArmothyEsp32Bridge(transport, ARMOTHY_JOINTS) if transport is not None else None
        )
        self._adxl = AdxlMonitor(enabled=adxl_enabled, i2c_bus_num=i2c_bus_num, bus=adxl_bus)
        use_pi5 = (
            pi5_gpio_enabled
            if pi5_gpio_enabled is not None
            else (_os.environ.get("ARMOTHY_PI5_GPIO", "0") == "1")
        )
        self._pi5_gpio: Pi5GpioController | None = pi5_gpio or (Pi5GpioController() if use_pi5 else None)
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

        self._last_telem: Esp32Telemetry | None = None
        self._last_telem_monotonic: float | None = None
        self._consecutive_serial_errors = 0
        self._last_error: str | None = None
        self._last_snapshot: dict[str, Any] = self._empty_snapshot()
        self._operator_id: str | None = None

        self._data_dir = data_dir or (Path(__file__).resolve().parent / "data")
        self._data_dir.mkdir(parents=True, exist_ok=True)
        self._seq_file = self._data_dir / "sequences.json"

        self._rec_file = None
        self._rec_path: Path | None = None
        self._rec_count = 0

    def _empty_snapshot(self) -> dict[str, Any]:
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
            "homed": [False, False],
            "mode": [0, 0],
            "operator_id": None,
            "recording": False,
            "joints": {
                "J1": self._empty_joint(),
                "J2": self._empty_joint(),
            },
            "fk": {"x": 0.0, "y": 0.0, "z": SHOULDER_HEIGHT_M + UPPER_ARM_LEN_M},
            "gripper": {"opening_mm": 40.0, "steps": 1738},
            "joints_6dof_deg": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "adxl": self._adxl.snapshot(),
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
            "enc_ab": 0,
            "enc_fault": False,
            "home_switch": False,
        }

    def start(self) -> None:
        with self._lock:
            self._adxl.start()
            self._last_snapshot["adxl"] = self._adxl.snapshot()
            if self._bridge is None and self.port:
                try:
                    self._transport = SerialLineTransport(
                        port=self.port, baudrate=self.baudrate, timeout_s=0.005
                    )
                    self._bridge = ArmothyEsp32Bridge(self._transport, ARMOTHY_JOINTS)
                    self._bridge.configure_safety_limits()
                    self._last_error = None
                except Exception as exc:
                    self._last_error = f"serial open failed: {exc}"
                    logger.warning("Failed to open serial port %s: %s", self.port, exc)
                    self._transport = None
                    self._bridge = None
            self._last_snapshot["connected"] = self._bridge is not None
            self._last_snapshot["last_error"] = self._last_error
        self._stop.clear()
        self._thread = threading.Thread(target=self._poll_loop, name="armothy-portal-poll", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        with self._lock:
            self.stop_recording()
            self._adxl.stop()
            if self._transport is not None and hasattr(self._transport, "close"):
                try:
                    self._transport.close()  # type: ignore[attr-defined]
                except Exception as exc:
                    logger.warning("Error closing serial transport: %s", exc)
            self._transport = None
            self._bridge = None
            self._last_snapshot["connected"] = False
            self._last_snapshot["adxl"] = self._adxl.snapshot()

    def _poll_loop(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                self._adxl.poll()
                self._last_snapshot["adxl"] = self._adxl.snapshot()
                if self._bridge is not None:
                    try:
                        self._bridge.ping()
                        latest: Esp32Telemetry | None = None
                        for _ in range(32):
                            t = self._bridge.poll_telemetry()
                            if t is None:
                                break
                            latest = t
                        if latest is not None:
                            self._consecutive_serial_errors = 0
                            self._last_error = None
                            self._last_telem_monotonic = time.monotonic()
                            self._ingest_telemetry(latest)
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
                    except Exception as exc:
                        self._consecutive_serial_errors += 1
                        self._last_error = f"poll error: {exc}"
                        logger.warning("Telemetry poll error: %s", exc)
                        self._last_snapshot["last_error"] = self._last_error
            time.sleep(0.05)  # 20 Hz

    def _update_staleness(self) -> None:
        if self._last_telem_monotonic is None:
            return
        age = time.monotonic() - self._last_telem_monotonic
        stale = age > STALE_TELEMETRY_TIMEOUT_S
        self._last_snapshot["stale_telemetry"] = stale
        if stale and not self._last_error:
            self._last_snapshot["last_error"] = f"no telemetry for {age:.1f}s"

    def _ingest_telemetry(self, t: Esp32Telemetry) -> None:
        self._last_telem = t
        assert self._bridge is not None
        for name, idx in self._bridge.AXIS_INDEX.items():
            sup = self._bridge.supervisors[name]
            if (
                not t.fault_hold
                and t.homed[idx]
                and not sup.homed
                and sup.state.value not in ("fault_hold", "fault_disabled")
            ):
                sup.sync_external_homed(commanded_steps=t.steps[idx])

        j1_cfg = ARMOTHY_JOINTS["J1"]
        j2_cfg = ARMOTHY_JOINTS["J2"]
        q1_rad = j1_cfg.steps_to_angle(t.steps[0])
        q2_rad = j2_cfg.steps_to_angle(t.steps[1])
        pose = fk_j1_j2(q1_rad, q2_rad)

        joints_dict: dict[str, Any] = {}
        for name, idx, cfg, q_rad in (("J1", 0, j1_cfg, q1_rad), ("J2", 1, j2_cfg, q2_rad)):
            deg = math.degrees(q_rad)
            enc_deg = t.enc[idx] * (360.0 / (cfg.encoder_slots * 4))
            spd_deg = t.speed_hz[idx] * (360.0 / cfg.steps_per_output_rev)
            joints_dict[name] = {
                "angle_deg": round(deg, 3),
                "angle_rad": round(q_rad, 6),
                "steps": t.steps[idx],
                "speed_hz": round(t.speed_hz[idx], 2),
                "speed_deg_s": round(spd_deg, 2),
                "enc_counts": t.enc[idx],
                "enc_deg": round(enc_deg, 3),
                "following_error_deg": round(abs(deg - enc_deg), 3),
                "enc_ab": t.enc_ab[idx],
                "enc_fault": t.enc_fault[idx],
                "home_switch": t.home[idx],
            }

        pi5_snap = self._pi5_gpio.snapshot() if self._pi5_gpio is not None else None
        if pi5_snap is not None:
            for j_idx, j_name in ((2, "J3"), (3, "J4"), (4, "J5"), (5, "J6")):
                cfg6 = ARMOTHY_UR_6DOF_JOINTS[j_name]
                step_val = t.steps[j_idx] if j_idx < len(t.steps) else 0
                q_r = cfg6.steps_to_angle(step_val)
                deg6 = math.degrees(q_r)
                enc_c = pi5_snap.encoders.get(j_name, 0)
                enc_d = enc_c * (360.0 / (cfg6.encoder_slots * 4))
                joints_dict[j_name] = {
                    "angle_deg": round(deg6, 3),
                    "angle_rad": round(q_r, 6),
                    "steps": step_val,
                    "speed_hz": 0.0,
                    "speed_deg_s": 0.0,
                    "enc_counts": enc_c,
                    "enc_deg": round(enc_d, 3),
                    "following_error_deg": round(abs(deg6 - enc_d), 3),
                    "enc_ab": 0,
                    "enc_fault": pi5_snap.encoder_faults.get(j_name, 0),
                    "home_switch": pi5_snap.home_switches.get(j_name, False),
                }

        grip_mm_val = pi5_snap.gripper_opening_mm if pi5_snap is not None else round(t.grip_mm, 1)
        grip_steps_val = pi5_snap.gripper_steps if pi5_snap is not None else t.grip_steps

        snap = {
            "ts": time.time(),
            "ms": t.ms,
            "connected": True,
            "stale_telemetry": False,
            "last_error": None,
            "port": self.port,
            "fault_hold": t.fault_hold,
            "fault": t.fault,
            "en_grav": t.en_grav,
            "en_other": t.en_other,
            "homed": [t.homed[0], t.homed[1]],
            "mode": [t.mode[0], t.mode[1]],
            "operator_id": self._operator_id,
            "recording": self._rec_file is not None,
            "joints": joints_dict,
            "fk": {"x": round(pose.x, 5), "y": round(pose.y, 5), "z": round(pose.z, 5)},
            "gripper": {
                "opening_mm": grip_mm_val,
                "steps": grip_steps_val,
                "transport": "pi5_gpio" if pi5_snap is not None else "esp32_pty",
            },
            "joints_6dof_deg": [round(math.degrees(ARMOTHY_UR_6DOF_JOINTS[f"J{k+1}"].steps_to_angle(t.steps[k] if k < len(t.steps) else 0)), 2) for k in range(6)],
            "adxl": self._adxl.snapshot(),
        }
        self._last_snapshot = snap

        if self._rec_file is not None:
            self._rec_file.write(json.dumps(snap) + "\n")
            self._rec_count += 1

    # --- ADXL345 Control ---
    def reconfigure_adxl(self) -> dict[str, Any]:
        with self._lock:
            status = self._adxl.reconfigure()
            self._last_snapshot["adxl"] = status
            return {"ok": True, "adxl": status}

    # --- Operator Lease ---
    def acquire_lease(self, client_id: str, force: bool = False) -> dict[str, Any]:
        with self._lock:
            if self._operator_id is None or self._operator_id == client_id or force:
                self._operator_id = client_id
                self._last_snapshot["operator_id"] = self._operator_id
                return {"operator_id": self._operator_id, "granted": True}
            return {"operator_id": self._operator_id, "granted": False}

    def release_lease(self, client_id: str) -> dict[str, Any]:
        with self._lock:
            if self._operator_id == client_id:
                self._operator_id = None
                self._last_snapshot["operator_id"] = None
            return {"operator_id": self._operator_id}

    def on_ws_disconnect(self, client_id: str) -> None:
        with self._lock:
            if self._operator_id != client_id:
                return
            moving = self._last_telem is not None and (
                self._last_telem.mode[0] != 0 or self._last_telem.mode[1] != 0
            )
            if moving and self._bridge is not None:
                self._bridge.estop(drop_torque=False)
            self._operator_id = None
            self._last_snapshot["operator_id"] = None

    def _require_operator(self, client_id: str | None) -> ArmothyEsp32Bridge:
        if self._bridge is None:
            raise RuntimeError("Not connected to ESP32 / simulator serial port")
        if self._operator_id is not None and client_id != self._operator_id:
            raise LeaseError(f"Control lease is currently held by {self._operator_id}")
        if self._operator_id is None and client_id:
            self._operator_id = client_id
            self._last_snapshot["operator_id"] = client_id
        return self._bridge

    # --- Queries ---
    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._last_snapshot)

    def config_summary(self) -> dict[str, Any]:
        joints = {}
        for name, cfg in ARMOTHY_JOINTS.items():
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
            "baudrate": self.baudrate,
            "joints": joints,
        }

    def solve_ik(self, x: float, y: float, z: float) -> list[dict[str, float]]:
        sols = ik_j1_j2(x, y, z)
        return [
            {
                "branch": idx,
                "j1_rad": round(q1, 6),
                "j2_rad": round(q2, 6),
                "j1_deg": round(math.degrees(q1), 3),
                "j2_deg": round(math.degrees(q2), 3),
            }
            for idx, (q1, q2) in enumerate(sols)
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
            return {"ok": True, "gravity_enabled": gravity_enabled, "other_enabled": other_enabled}

    def home(self, client_id: str | None, joint: str = "ALL", direction: int = -1) -> dict[str, Any]:
        with self._lock:
            bridge = self._require_operator(client_id)
            bridge.configure_safety_limits()
            bridge.set_enables(gravity_enabled=True, other_enabled=True)
            targets = ["J1", "J2"] if joint == "ALL" else [joint]
            for j in targets:
                bridge.start_homing(j, direction=direction)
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
            bridge.clear_fault_and_rehome()
            bridge.configure_safety_limits()
            if open_loop_bench:
                bridge.set_following_error_enabled(False)
            bridge.set_enables(gravity_enabled=True, other_enabled=True)
            targets = ["J1", "J2"] if joint == "ALL" else [joint]
            for j in targets:
                bridge.zero_axis(j)
                bridge.supervisors[j].sync_external_homed(commanded_steps=0)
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
    ) -> dict[str, Any]:
        with self._lock:
            bridge = self._require_operator(client_id)
            sols = ik_j1_j2(x, y, z)
            cur_j1 = self._last_snapshot["joints"]["J1"]["angle_rad"]
            cur_j2 = self._last_snapshot["joints"]["J2"]["angle_rad"]
            if branch is not None:
                if branch < 0 or branch >= len(sols):
                    raise ValueError(f"branch {branch} out of range (0..{len(sols) - 1})")
                q1, q2 = sols[branch]
            else:
                q1, q2 = min(sols, key=lambda q: abs(q[0] - cur_j1) + abs(q[1] - cur_j2))
            traj = bridge.move_synchronized(
                {"J1": cur_j1, "J2": cur_j2},
                {"J1": q1, "J2": q2},
                speed_scale=speed_scale,
            )
            return {
                "ok": True,
                "j1_deg": round(math.degrees(q1), 3),
                "j2_deg": round(math.degrees(q2), 3),
                "duration_s": round(traj.duration_s, 3),
            }

    def move_all_deg(self, client_id: str | None, degs: list[float], duration_ms: int = 1500) -> dict[str, Any]:
        if len(degs) != 6:
            raise ValueError("degs must contain 6 joint angles (J1..J6)")
        with self._lock:
            bridge = self._require_operator(client_id)
            steps = []
            for idx, d in enumerate(degs):
                cfg = ARMOTHY_UR_6DOF_JOINTS[f"J{idx+1}"]
                rad = math.radians(d)
                cfg.check_target(rad)
                steps.append(cfg.angle_to_steps(rad))
            bridge.move_all(steps, duration_ms=duration_ms)
            return {"ok": True, "degs": degs, "steps": steps, "duration_ms": duration_ms}

    def set_gripper(self, client_id: str | None, opening_mm: float) -> dict[str, Any]:
        with self._lock:
            bridge = self._require_operator(client_id)
            if self._pi5_gpio is not None:
                clamped = self._pi5_gpio.set_gripper_mm(opening_mm)
                return {"ok": True, "opening_mm": clamped, "transport": "pi5_gpio"}
            bridge.grip(opening_mm)
            return {"ok": True, "opening_mm": opening_mm, "transport": "esp32_pty"}

    def zero_gripper(self, client_id: str | None) -> dict[str, Any]:
        with self._lock:
            bridge = self._require_operator(client_id)
            if self._pi5_gpio is not None:
                self._pi5_gpio.zero_gripper()
                return {"ok": True, "transport": "pi5_gpio"}
            bridge.grip_zero()
            return {"ok": True, "transport": "esp32_pty"}

    def estop(self, drop_torque: bool = False) -> dict[str, Any]:
        """Always allowed from ANY client (never gated by operator lease)."""
        with self._lock:
            if self._bridge is None:
                raise RuntimeError("Not connected")
            self._bridge.estop(drop_torque=drop_torque)
            return {"ok": True, "drop_torque": drop_torque}

    def clear_fault(self, client_id: str | None) -> dict[str, Any]:
        with self._lock:
            bridge = self._require_operator(client_id)
            bridge.clear_fault_and_rehome()
            return {"ok": True}

    # --- Telemetry Recording ---
    def start_recording(self, label: str = "session") -> dict[str, Any]:
        with self._lock:
            self.stop_recording()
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
