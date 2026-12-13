"""Integration tests for Armothy Web Portal FastAPI + WebSocket backend
running against the REAL compiled C++ firmware + MuJoCo physics plant over a real PTY.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest

BACKEND_DIR = Path(__file__).resolve().parents[1]
SIM_DIR = BACKEND_DIR.parents[1] / "sim"
for p in (str(BACKEND_DIR), str(SIM_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from fastapi.testclient import TestClient  # noqa: E402
from app import create_app  # noqa: E402
from controller_service import ArmothyPortalController  # noqa: E402
from run_sil import ArmothySilRunner  # noqa: E402


class PortalBackendMuJoCoE2ETest(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.TemporaryDirectory()
        self.sim = ArmothySilRunner(
            physics="mujoco",
            init_q1_deg=4.0,
            init_q2_deg=4.0,
            home_band_deg=1.0,
            tick_hz=1000,
        )
        self.sim.start()
        self.ctrl = ArmothyPortalController(
            port=self.sim.pty_path,
            transport=None if self.sim.pty_path else self.sim.open_transport(timeout_s=0.005),
            data_dir=Path(self.tmpdir.name),
        )
        self.ctrl.start()
        self.client = TestClient(create_app(controller=self.ctrl))

    def tearDown(self):
        self.ctrl.stop()
        self.sim.stop()
        self.tmpdir.cleanup()

    def _wait_state(self, pred, timeout_s: float = 10.0):
        deadline = time.monotonic() + timeout_s
        last = None
        while time.monotonic() < deadline:
            last = self.client.get("/api/state").json()
            if pred(last):
                return last
            time.sleep(0.05)
        self.fail(f"Timed out waiting for state predicate; last={last}")

    def test_commission_home_j3_uses_portal_and_waits_for_zero(self):
        from io import BytesIO
        from unittest.mock import patch
        import commission
        from pi5_gpio import PI5_HOME_PINS, MockGpioBackend, Pi5GpioController

        gpio = MockGpioBackend()
        with self.ctrl._lock:
            self.ctrl._pi5_gpio = Pi5GpioController(backend=gpio, start_worker=False)
        stages = set()

        def portal_request(req, timeout):
            # Exercise the actual API routes and serial firmware with a simulated switch.
            if req.selector == "/api/state":
                with self.ctrl._lock:
                    stage = self.ctrl._pi5_homing.get("J3", {}).get("stage")
                if stage:
                    stages.add(stage)
                    gpio.inject_input(PI5_HOME_PINS["J3"], int(stage != "approach"))
            reply = self.client.request(req.get_method(), req.selector, content=req.data,
                                        headers=dict(req.header_items()))
            reply.raise_for_status()
            return BytesIO(reply.content)

        with patch.object(self.ctrl, "_pi5_hw_info", return_value=(True, "test-fixture")), \
                patch.object(commission, "urlopen", side_effect=portal_request):
            self._wait_state(lambda state: state["connected"] and state["pi5_gpio_hardware_mode"])
            self.assertEqual(commission.main(["home", "J3", "--timeout", "5"]), 0)
        self.assertTrue({"approach", "backoff"} <= stages)
        state = self.client.get("/api/state").json()
        self.assertTrue(state["homed"][2])
        self.assertEqual(state["joints"]["J3"]["steps"], 0)
        self.assertIsNone(state["operator_id"])

    def test_rest_ws_homing_sync_move_lease_and_universal_estop(self):
        # 1. Health & config & analytical IK
        r = self.client.get("/api/health")
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json()["connected"])

        ik = self.client.post("/api/ik", json={"x": 0.20, "y": 0.05, "z": 0.45})
        self.assertEqual(ik.status_code, 200)
        self.assertGreaterEqual(len(ik.json()["branches"]), 1)
        self.assertEqual(len(ik.json()["branches"][0]["joints_deg"]), 7)

        cfg = self.client.get("/api/config").json()
        self.assertEqual(set(cfg["joints"].keys()), {"J1", "J2", "J3", "J4", "J5", "J6", "J7"})
        self.assertIn("forearm_len_m", cfg)

        # 2. Acquire single-operator control lease
        lease = self.client.post("/api/lease/acquire", json={"client_id": "op-1"})
        self.assertTrue(lease.json()["granted"])

        # Observer cannot issue motion commands (403)
        denied = self.client.post(
            "/api/home",
            json={"joint": "ALL"},
            headers={"X-Client-Id": "observer-2"},
        )
        self.assertEqual(denied.status_code, 403)

        # 3. Home J1 + J2 through REST API
        h = self.client.post(
            "/api/home",
            json={"joint": "ALL", "direction": -1},
            headers={"X-Client-Id": "op-1"},
        )
        self.assertEqual(h.status_code, 200)
        homed = self._wait_state(
            lambda s: s["homed"][:2] == [True, True] and s["mode"][:2] == [0, 0],
            timeout_s=10.0,
        )
        self.assertEqual(len(homed["homed"]), 7)
        self.assertEqual(len(homed["mode"]), 7)
        self.assertFalse(homed["fault_hold"])

        # 4. Stream live telemetry over WebSocket
        with self.client.websocket_connect("/ws/telemetry?client_id=observer-2") as ws:
            pkt = ws.receive_json()
            self.assertEqual(pkt["homed"][:2], [True, True])
            self.assertIn("fk", pkt)

        # The legacy position servos can track this move at commissioning speed.
        # The higher-speed case below exercises the same following-error limits.
        mv = self.client.post(
            "/api/move-sync",
            json={"j1_deg": 30.0, "j2_deg": 20.0, "speed_scale": 0.12},
            headers={"X-Client-Id": "op-1"},
        )
        self.assertEqual(mv.status_code, 200)
        arrived = self._wait_state(
            lambda s: (
                s["mode"][:2] == [0, 0]
                and abs(s["joints"]["J1"]["angle_deg"] - 30.0) < 0.5
                and abs(s["joints"]["J2"]["angle_deg"] - 20.0) < 0.5
            ),
            timeout_s=10.0,
        )
        self.assertFalse(arrived["fault_hold"])

        # 6. Universal E-STOP works WITHOUT operator lease and keeps EN_GRAVITY ON
        es = self.client.post("/api/estop")
        self.assertEqual(es.status_code, 200)
        faulted = self._wait_state(lambda s: s["fault_hold"] is True, timeout_s=3.0)
        self.assertTrue(faulted["en_grav"])
        self.assertFalse(faulted["en_other"])

        # 7. Saved waypoint sequences CRUD
        s_save = self.client.post(
            "/api/sequences",
            json={"name": "demo", "waypoints": [{"j1_deg": 0, "j2_deg": 0}, {"j1_deg": 30, "j2_deg": 20}]},
        )
        self.assertEqual(s_save.status_code, 200)
        self.assertIn("demo", self.client.get("/api/sequences").json()["sequences"])

        # 8. ADXL345 status is present in snapshot (disabled by default in SIL)
        st = self.client.get("/api/state").json()
        self.assertIn("adxl", st)
        self.assertFalse(st["adxl"]["base"]["enabled"])
        self.assertEqual(st["adxl"]["base"]["address"], "0x53")
        self.assertEqual(st["adxl"]["upper_arm"]["address"], "0x1D")

    def test_fast_move_trips_following_error_at_model_time(self):
        headers = {"X-Client-Id": "operator"}
        self.assertTrue(self.client.post("/api/lease/acquire", json={"client_id": "operator"}).json()["granted"])
        self.assertEqual(self.client.post("/api/home", json={"joint": "ALL", "direction": -1},
                                          headers=headers).status_code, 200)
        self._wait_state(lambda s: s["homed"][:2] == [True, True] and s["mode"][:2] == [0, 0])
        # Jam J1 in the plant so following error exceeds the 6.0 deg (36-slot) threshold
        self.sim.plant.jammed[0] = True
        response = self.client.post("/api/move-sync", headers=headers,
                                    json={"j1_deg": 30.0, "j2_deg": 20.0, "speed_scale": 0.8})
        self.assertEqual(response.status_code, 200)
        state = self._wait_state(lambda s: s["fault_hold"])
        self.assertEqual(state["fault"], "j1_following_error")
        self.assertTrue(state["en_grav"])
        self.assertFalse(state["en_other"])


class PortalGpioStartupTest(unittest.TestCase):
    def test_hardware_mode_rejects_gpio_initialization_failure(self):
        from unittest.mock import patch

        with tempfile.TemporaryDirectory() as data_dir, patch.dict(
            "os.environ", {"ARMOTHY_PI5_GPIO": "1", "ARMOTHY_PI5_REQUIRE_HARDWARE": "0"}
        ), patch("pi5_gpio.GpioZeroBackend", side_effect=OSError("RP1 unavailable")):
            with self.assertRaisesRegex(RuntimeError, "RP1 unavailable"):
                controller = ArmothyPortalController(port="", data_dir=Path(data_dir))
                controller.stop()


class PortalAdxlMonitorTest(unittest.TestCase):
    def test_dual_adxl_live_polling_and_reconfigure(self):
        import struct

        class FakeI2CBus:
            def __init__(self):
                self.regs = {0x53: {0x00: 0xE5}, 0x1D: {0x00: 0xE5}}
                self.fail_arm = False

            def read_byte_data(self, addr, reg):
                if addr == 0x1D and self.fail_arm:
                    raise OSError("I2C NACK")
                if reg == 0x30:
                    return 0x00
                if reg == 0x39:
                    return 2
                return self.regs[addr].get(reg, 0)

            def write_byte_data(self, addr, reg, val):
                if addr == 0x1D and self.fail_arm:
                    raise OSError("I2C NACK")
                self.regs[addr][reg] = val

            def read_i2c_block_data(self, addr, reg, length):
                if addr == 0x1D and self.fail_arm:
                    raise OSError("I2C NACK")
                return list(struct.pack("<hhh", 12, -8, 256))

        bus = FakeI2CBus()
        tmpdir = tempfile.TemporaryDirectory()
        ctrl = ArmothyPortalController(port="", data_dir=Path(tmpdir.name), adxl_bus=bus)
        ctrl.start()
        try:
            client = TestClient(create_app(controller=ctrl))
            time.sleep(0.15)
            snap = client.get("/api/state").json()
            self.assertTrue(snap["adxl"]["base"]["ready"])
            self.assertTrue(snap["adxl"]["upper_arm"]["ready"])
            self.assertGreater(snap["adxl"]["base"]["samples_total"], 0)
            self.assertAlmostEqual(snap["adxl"]["base"]["peak_g"], 1.0, delta=0.1)

            bus.fail_arm = True
            time.sleep(0.15)
            snap_fault = client.get("/api/state").json()
            self.assertFalse(snap_fault["adxl"]["upper_arm"]["ready"])
            self.assertIsNotNone(snap_fault["adxl"]["upper_arm"]["fault"])

            bus.fail_arm = False
            rec = client.post("/api/adxl/reconfigure")
            self.assertEqual(rec.status_code, 200)
            self.assertTrue(rec.json()["adxl"]["upper_arm"]["ready"])
        finally:
            ctrl.stop()
            tmpdir.cleanup()

    def test_adxl_vibration_and_tilt_thresholds_trigger_fault_hold(self):
        import struct
        from unittest.mock import patch

        class VibratingTiltedBus:
            def __init__(self):
                self.regs = {0x53: {0x00: 0xE5}, 0x1D: {0x00: 0xE5}}
                self.samples = [(256, 0, 0), (0, 0, 256)]

            def read_byte_data(self, addr, reg):
                if reg == 0x30:
                    return 0x00
                if reg == 0x39:
                    return len(self.samples) if addr == 0x53 else 0
                return self.regs[addr].get(reg, 0)

            def write_byte_data(self, addr, reg, val):
                self.regs[addr][reg] = val

            def read_i2c_block_data(self, addr, reg, length):
                idx = getattr(self, "_i", 0)
                self._i = (idx + 1) % len(self.samples)
                return list(struct.pack("<hhh", *self.samples[idx]))

        # 1. Tilt threshold (base sample (256, 0, 0) -> 90 deg from +Z)
        with patch.dict("os.environ", {"ARMOTHY_TILT_DEG_LIMIT": "30.0"}):
            tmpdir = tempfile.TemporaryDirectory()
            bus = VibratingTiltedBus()
            bus.samples = [(256, 0, 0)]
            ctrl = ArmothyPortalController(port="", data_dir=Path(tmpdir.name), adxl_bus=bus)
            ctrl._adxl.reconfigure()
            ctrl._adxl.poll()
            try:
                snap = ctrl.snapshot()
                self.assertTrue(snap["fault_hold"])
                self.assertIn("adxl_tilt_base_", snap["fault"])
            finally:
                tmpdir.cleanup()

        # 2. Vibration RMS threshold (alternating 1g and 2g -> AC RMS ~0.5g)
        with patch.dict("os.environ", {"ARMOTHY_VIBRATION_RMS_G_LIMIT": "0.25"}):
            tmpdir = tempfile.TemporaryDirectory()
            bus = VibratingTiltedBus()
            bus.samples = [(0, 0, 256), (0, 0, 512)]
            ctrl = ArmothyPortalController(port="", data_dir=Path(tmpdir.name), adxl_bus=bus)
            ctrl._adxl.reconfigure()
            ctrl._adxl.poll()
            try:
                snap = ctrl.snapshot()
                self.assertTrue(snap["fault_hold"])
                self.assertIn("adxl_vibration_base_", snap["fault"])
            finally:
                tmpdir.cleanup()


class Portal6DofSafetyAndHomingTest(unittest.TestCase):
    """Deterministic unit tests for Pi 5 J3-J6 safety, homing, BCM 21 E-Stop, WS disconnect, and 6-DOF FK/IK."""

    def _make_stack(self):
        from esp32_bridge import Esp32Telemetry
        from pi5_gpio import MockGpioBackend, Pi5GpioController

        class FakeTransport:
            def __init__(self):
                self.tx: list[str] = []
                self.rx: list[str] = []

            def write_line(self, line: str) -> None:
                self.tx.append(line)

            def read_line(self) -> str | None:
                return self.rx.pop(0) if self.rx else None

        self.Esp32Telemetry = Esp32Telemetry
        tr = FakeTransport()
        gpio_backend = MockGpioBackend()
        pi5 = Pi5GpioController(backend=gpio_backend, start_worker=False)
        tmpdir = tempfile.TemporaryDirectory()
        ctrl = ArmothyPortalController(
            port="mock",
            transport=tr,
            data_dir=Path(tmpdir.name),
            pi5_gpio=pi5,
        )
        return ctrl, tr, gpio_backend, pi5, tmpdir

    def _telem(self, **overrides):
        defaults = dict(
            ms=100,
            fault_hold=False,
            fault="",
            en_grav=True,
            en_other=True,
            homed=(True, True, True, True, True, True, True),
            mode=(0, 0, 0, 0, 0, 0, 0),
            steps=(0, 0, 0, 0, 0, 0, 0),
            speed_hz=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            enc=(0, 0),
            enc_ab=(0, 0),
            enc_fault=(False, False),
            home=(False, False),
        )
        defaults.update(overrides)
        return self.Esp32Telemetry(**defaults)

    def test_j3_following_error_triggers_gravity_safe_estop(self):
        ctrl, tr, _gpio_b, pi5, tmpdir = self._make_stack()
        try:
            # J3 = 10 deg commanded (2133 steps at 76800/rev) while Pi 5 encoder is at 0 -> > 7.5 deg limit
            ctrl._ingest_telemetry(self._telem(steps=(0, 0, 2133, 0, 0, 0)), ctrl._sample_pi5_inputs())
            self.assertIn("ESTOP", tr.tx)
            self.assertNotIn("ESTOP_DROP", tr.tx)
            snap = ctrl.snapshot()
            self.assertTrue(snap["fault_hold"])
            self.assertEqual(snap["fault"], "j3_following_error")
        finally:
            pi5.close()
            tmpdir.cleanup()

    def test_state_reports_sampled_encoder_phases(self):
        from pi5_gpio import PI5_ENCODER_PINS

        ctrl, _, gpio, pi5, tmpdir = self._make_stack()
        self.addCleanup(tmpdir.cleanup)
        self.addCleanup(pi5.close)
        client = TestClient(create_app(controller=ctrl))
        telem = self._telem(enc_ab=(2, 3), homed=(False,) * 7)
        expected = dict.fromkeys(PI5_ENCODER_PINS, 0)
        for axis, (pin_a, pin_b) in PI5_ENCODER_PINS.items():
            for ab in (1, 3, 2, 0):
                gpio.inject_input(pin_a, ab >> 1)
                gpio.inject_input(pin_b, ab & 1)
                ctrl._ingest_telemetry(telem, ctrl._sample_pi5_inputs())
                expected[axis] = ab
                joints = client.get("/api/state").json()["joints"]
                self.assertEqual({j: joints[j]["enc_ab"] for j in expected}, expected)
                self.assertEqual((joints["J1"]["enc_ab"], joints["J2"]["enc_ab"]), (2, 3))
        ctrl._pi5_gpio = None
        ctrl._ingest_telemetry(telem, ctrl._sample_pi5_inputs())
        joints = client.get("/api/state").json()["joints"]
        self.assertTrue(all(joints[j]["enc_ab"] is None for j in expected))

    def test_pi_inputs_refresh_without_an_esp32(self):
        from unittest.mock import patch
        from pi5_gpio import MockGpioBackend, PI5_ENCODER_PINS, PI5_HOME_PINS, Pi5GpioController

        gpio = MockGpioBackend()
        pi5 = Pi5GpioController(backend=gpio, start_worker=False)
        with tempfile.TemporaryDirectory() as data_dir:
            ctrl = ArmothyPortalController(port="", data_dir=Path(data_dir), pi5_gpio=pi5)
            ctrl.start()
            try:
                with TestClient(create_app(controller=ctrl)) as client:
                    with client.websocket_connect("/ws/telemetry?client_id=observer") as ws:
                        for level in (1, 0):
                            gpio.inject_input(PI5_ENCODER_PINS["J3"][1], level)
                            gpio.inject_input(PI5_HOME_PINS["GRIPPER"], 1 - level)
                            for _ in range(20):
                                state = ws.receive_json()
                                sample = state.get("pi5_inputs")
                                if (sample and sample["encoder_ab"]["J3"] == level
                                        and sample["home_switches"]["GRIPPER"] == bool(level)):
                                    break
                            else:
                                self.fail(f"Missing Pi input transition to {level} in {state}")
                            self.assertFalse(state["connected"])
                            self.assertEqual(sample["encoders"]["J3"], level)
                            self.assertEqual(client.get("/api/state").json()["pi5_inputs"]["encoder_ab"]["J3"], level)
                            self.assertEqual(state["pi5_gpio_backend"], "mock")
                    client.post("/api/lease/acquire", json={"client_id": "operator"}).raise_for_status()
                    response = client.post("/api/gripper/home", headers={"X-Client-Id": "operator"})
                    self.assertEqual(response.status_code, 409)
                    self.assertFalse(pi5.snapshot().gripper_homing)
                    with client.websocket_connect("/ws/telemetry?client_id=observer") as ws:
                        with patch.object(gpio, "read", side_effect=OSError("GPIO input unavailable")):
                            for _ in range(20):
                                state = ws.receive_json()
                                if state["pi5_input_error"]:
                                    break
                            self.assertEqual(state["pi5_input_error"], "GPIO input unavailable")
                            self.assertIsNone(state["pi5_inputs"])
                            self.assertIsNone(state["ext_estop_asserted"])
                            self.assertTrue(state["fault_hold"])
                        for _ in range(20):
                            state = ws.receive_json()
                            if state["pi5_inputs"] is not None:
                                break
                        self.assertIsNone(state["pi5_input_error"])
                        self.assertEqual(state["pi5_inputs"]["encoder_ab"]["J3"], 0)
                        self.assertTrue(state["fault_hold"])
            finally:
                ctrl.stop()

    def test_gripper_home_route_finishes_after_switch_release(self):
        from pi5_gpio import PI5_HOME_PINS

        ctrl, _, gpio, pi5, tmpdir = self._make_stack()
        self.addCleanup(tmpdir.cleanup)
        self.addCleanup(pi5.close)
        client = TestClient(create_app(controller=ctrl))
        client.post("/api/lease/acquire", json={"client_id": "operator"}).raise_for_status()
        response = client.post("/api/gripper/home", headers={"X-Client-Id": "operator"})
        response.raise_for_status()
        self.assertTrue(response.json()["homing"])
        now = time.monotonic()
        for level in (1, 0, 1):
            gpio.inject_input(PI5_HOME_PINS["GRIPPER"], level)
            for _ in range(4):
                now += 0.01
                pi5.step_once(now)
            ctrl._ingest_telemetry(self._telem(), ctrl._sample_pi5_inputs())
            gripper = client.get("/api/state").json()["gripper"]
            if level == 0:
                self.assertTrue(gripper["homing"])
                self.assertFalse(gripper["homed"])
        self.assertTrue(gripper["homed"])
        self.assertFalse(gripper["homing"])
        self.assertEqual(gripper["steps"], 0)
        self.assertIsNone(gripper["home_fault"])
        self.assertFalse(pi5.snapshot().gripper_coils_energized)

    def test_j4_encoder_fault_triggers_gravity_safe_estop(self):
        ctrl, tr, _gpio_b, pi5, tmpdir = self._make_stack()
        try:
            # Inject illegal 2-bit quadrature jump on J4
            pi5.feed_encoder_ab("J4", 1, 1)
            ctrl._ingest_telemetry(self._telem(), ctrl._sample_pi5_inputs())
            self.assertIn("ESTOP", tr.tx)
            self.assertNotIn("ESTOP_DROP", tr.tx)
            snap = ctrl.snapshot()
            self.assertTrue(snap["fault_hold"])
            self.assertEqual(snap["fault"], "j4_encoder_fault")
            self.assertTrue(snap["joints"]["J4"]["enc_fault"])
        finally:
            pi5.close()
            tmpdir.cleanup()

    def test_pi5_missing_switch_latches_hold(self):
        ctrl, tr, _, pi5, tmpdir = self._make_stack()
        try:
            ctrl.acquire_lease("op-1")
            ctrl.home("op-1", joint="J3")
            ctrl.service_pi5_homing(now_ns=time.monotonic_ns() + 60_000_000_000)
            self.assertTrue(ctrl.snapshot()["fault_hold"])
            self.assertIn("j3_home_approach_timeout", ctrl.snapshot()["fault"])
            self.assertIn("ESTOP", tr.tx)
            self.assertNotIn("ESTOP_DROP", tr.tx)
            self.assertNotIn("ZERO 2", tr.tx)
            self.assertFalse(ctrl._pi5_homing)
            with self.assertRaises(RuntimeError):
                ctrl.home("op-1", joint="J3")
        finally:
            pi5.close()
            tmpdir.cleanup()

    def test_pi5_homing_times_out_on_stuck_switch_or_missing_stop_feedback(self):
        from pi5_gpio import PI5_HOME_PINS

        for stage in ("backoff", "wait_stop"):
            with self.subTest(stage=stage):
                ctrl, tr, gpio_b, pi5, tmpdir = self._make_stack()
                try:
                    ctrl.acquire_lease("op-1")
                    ctrl.home("op-1", joint="J3")
                    start = time.monotonic_ns()
                    gpio_b.inject_input(PI5_HOME_PINS["J3"], 0)
                    ctrl.service_pi5_homing(now_ns=start)
                    ctrl.service_pi5_homing(now_ns=start + 15_000_000)
                    if stage == "wait_stop":
                        gpio_b.inject_input(PI5_HOME_PINS["J3"], 1)
                        ctrl.service_pi5_homing(now_ns=start + 30_000_000)
                        ctrl.service_pi5_homing(now_ns=start + 45_000_000)
                    ctrl.service_pi5_homing(now_ns=start + 60_000_000_000)
                    self.assertEqual(ctrl.snapshot()["fault"], f"j3_home_{stage}_timeout")
                    self.assertIn("ESTOP", tr.tx)
                    self.assertNotIn("ZERO 2", tr.tx)
                finally:
                    pi5.close()
                    tmpdir.cleanup()

    def test_pi5_coordinated_j3_homing_and_interlock(self):
        from pi5_gpio import PI5_HOME_PINS

        ctrl, tr, gpio_b, pi5, tmpdir = self._make_stack()
        try:
            ctrl.acquire_lease("op-1")
            # Unhomed J3 must be rejected before homing
            with self.assertRaises(RuntimeError):
                ctrl.move_joint("op-1", "J3", 15.0)
            with self.assertRaises(RuntimeError):
                ctrl.move_all_deg("op-1", [0.0, 0.0, 15.0, 0.0, 0.0, 0.0, 0.0])

            # Start Pi 5-coordinated homing on J3
            res = ctrl.home("op-1", joint="J3", direction=-1)
            self.assertEqual(res["homing"], ["J3"])
            self.assertTrue(any(cmd.startswith("HOME_JOG 2 -1 ") and cmd.endswith(" 0") for cmd in tr.tx))

            # Assert J3 home switch (BCM 4, active-LOW) for > 10 ms -> STOP 2 + backoff HOME_JOG 2 -1 ... 2
            gpio_b.inject_input(PI5_HOME_PINS["J3"], 0)
            ctrl.service_pi5_homing(now_ns=0)
            ctrl.service_pi5_homing(now_ns=15_000_000)
            self.assertIn("STOP 2", tr.tx)
            self.assertTrue(any(cmd.startswith("HOME_JOG 2 -1 ") and cmd.endswith(" 2") for cmd in tr.tx))

            # Release J3 home switch (HIGH) for > 10 ms -> ZERO 2 + homed
            gpio_b.inject_input(PI5_HOME_PINS["J3"], 1)
            ctrl.service_pi5_homing(now_ns=30_000_000)
            ctrl.service_pi5_homing(now_ns=45_000_000)
            self.assertNotIn("ZERO 2", tr.tx)
            ctrl._ingest_telemetry(self._telem(homed=(False,)*7), ctrl._sample_pi5_inputs())
            ctrl.service_pi5_homing(now_ns=55_000_000)
            self.assertIn("ZERO 2", tr.tx)
            self.assertTrue(ctrl._bridge.supervisors["J3"].homed)

            # Now J3 move is permitted
            mv = ctrl.move_joint("op-1", "J3", 15.0)
            self.assertTrue(mv["ok"])
            self.assertTrue(any(cmd.startswith("MOVE 2 ") for cmd in tr.tx))
        finally:
            pi5.close()
            tmpdir.cleanup()

    def test_ws_disconnect_estop_covers_j3_to_j6(self):
        ctrl, tr, _gpio_b, pi5, tmpdir = self._make_stack()
        try:
            ctrl.acquire_lease("op-1")
            # Only J4 is moving (mode[3] == 1), J1/J2 are idle
            ctrl._ingest_telemetry(self._telem(mode=(0, 0, 0, 1, 0, 0)), ctrl._sample_pi5_inputs())
            tr.tx.clear()
            ctrl.on_ws_disconnect("op-1")
            self.assertIn("ESTOP", tr.tx)
            self.assertIsNone(ctrl.snapshot()["operator_id"])
        finally:
            pi5.close()
            tmpdir.cleanup()

    def test_disconnect_stops_gripper_only_motion_and_survives_serial_error(self):
        from unittest.mock import patch

        ctrl, tr, _, pi5, tmpdir = self._make_stack()
        try:
            ctrl.acquire_lease("op-1")
            pi5.zero_gripper()
            pi5.set_gripper_mm(10)
            pi5.step_once(time.monotonic() + 0.1)
            self.assertTrue(pi5.snapshot().gripper_coils_energized)
            ctrl.on_ws_disconnect("observer")
            self.assertTrue(pi5.snapshot().gripper_coils_energized)
            ctrl.on_ws_disconnect("op-1")
            self.assertFalse(pi5.snapshot().gripper_coils_energized)

            ctrl.acquire_lease("op-2")
            ctrl._ingest_telemetry(self._telem(mode=(1, 0, 0, 0, 0, 0)), ctrl._sample_pi5_inputs())
            with patch.object(tr, "write_line", side_effect=OSError("unplugged")) as send:
                ctrl.on_ws_disconnect("op-2")
                send.assert_called_once_with("ESTOP")
            self.assertIsNone(ctrl.snapshot()["operator_id"])
        finally:
            pi5.close()
            tmpdir.cleanup()

    def test_external_estop_transmits_while_portal_lock_is_held(self):
        from pi5_gpio import PI5_EXT_ESTOP_PIN

        ctrl, tr, gpio_b, pi5, tmpdir = self._make_stack()
        sent = threading.Event()
        write = tr.write_line

        def observe(line):
            write(line)
            if line == "ESTOP":
                sent.set()

        tr.write_line = observe
        try:
            with ctrl._lock:
                edge = threading.Thread(target=gpio_b.inject_input, args=(PI5_EXT_ESTOP_PIN, 0))
                edge.start()
                edge.join(0.5)
                self.assertFalse(edge.is_alive())
                self.assertTrue(sent.wait(0.5))
                self.assertNotIn("ESTOP_DROP", tr.tx)
        finally:
            pi5.close()
            tmpdir.cleanup()

    def test_external_estop_bcm21_triggers_gravity_safe_estop(self):
        from pi5_gpio import PI5_EXT_ESTOP_PIN

        ctrl, tr, gpio_b, pi5, tmpdir = self._make_stack()
        try:
            ctrl.acquire_lease("op-1")
            # Pulling BCM 21 LOW immediately triggers gravity-safe ESTOP via edge callback
            gpio_b.inject_input(PI5_EXT_ESTOP_PIN, 0)
            self.assertTrue(ctrl._estop_dispatch_lock.acquire(timeout=1))
            ctrl._estop_dispatch_lock.release()
            self.assertIn("ESTOP", tr.tx)
            self.assertNotIn("ESTOP_DROP", tr.tx)
            snap = ctrl.snapshot()
            self.assertTrue(snap["fault_hold"])
            self.assertEqual(snap["fault"], "external_estop_bcm21")
            tr.tx.clear()
            for action in (ctrl.clear_fault, ctrl.home, ctrl.bench_zero):
                with self.subTest(action=action.__name__), self.assertRaises(RuntimeError):
                    action("op-1")
            self.assertEqual(tr.tx, [])
            gpio_b.inject_input(PI5_EXT_ESTOP_PIN, 1)
            self.assertTrue(ctrl.clear_fault("op-1")["ok"])
            self.assertIn("CLEAR_FAULT", tr.tx)
        finally:
            pi5.close()
            tmpdir.cleanup()

    def test_estop_stops_pi5_gripper_even_without_esp32(self):
        from pi5_gpio import MockGpioBackend, Pi5GpioController, GRIP_STEP_INTERVAL_S

        now = [1.0]
        pi5 = Pi5GpioController(backend=MockGpioBackend(), start_worker=False, clock=lambda: now[0])
        tmpdir = tempfile.TemporaryDirectory()
        try:
            ctrl = ArmothyPortalController(port="", data_dir=Path(tmpdir.name), pi5_gpio=pi5)
            pi5.zero_gripper()
            pi5.set_gripper_mm(10.0)
            now[0] += GRIP_STEP_INTERVAL_S + 0.001
            pi5.step_once(now[0])
            self.assertTrue(pi5.snapshot().gripper_coils_energized)
            res = ctrl.estop()
            self.assertTrue(res["pi5_gripper_stopped"])
            self.assertFalse(pi5.snapshot().gripper_coils_energized)
        finally:
            pi5.close()
            tmpdir.cleanup()

    def test_gripper_blocked_during_fault_and_estop(self):
        from pi5_gpio import PI5_EXT_ESTOP_PIN

        ctrl, tr, gpio_b, pi5, tmpdir = self._make_stack()
        try:
            ctrl._trigger_pi5_fault("test_fault")
            with self.assertRaises(RuntimeError):
                ctrl.set_gripper("op-1", 20.0)
            with self.assertRaises(RuntimeError):
                ctrl.home_gripper("op-1")
            ctrl._pi5_fault_reason = None
            gpio_b.inject_input(PI5_EXT_ESTOP_PIN, 0)
            ctrl._pi5_fault_reason = None
            with self.assertRaises(RuntimeError):
                ctrl.set_gripper("op-1", 20.0)
        finally:
            pi5.close()
            tmpdir.cleanup()

    def test_stop_closes_pi5_gpio_and_writes_blackbox(self):
        ctrl, tr, _gpio_b, pi5, tmpdir = self._make_stack()
        try:
            ctrl._ingest_telemetry(self._telem(), ctrl._sample_pi5_inputs())
            ctrl._trigger_pi5_fault("unit_test_fault")
            dumps = list(Path(tmpdir.name).glob("blackbox-*.jsonl"))
            self.assertEqual(len(dumps), 1)
            ctrl.stop()
            self.assertTrue(pi5._stop_evt.is_set())
            self.assertEqual(pi5.snapshot().gripper_coil_mask, 0)
        finally:
            tmpdir.cleanup()

    def test_homing_exception_latches_fault_instead_of_killing_loop(self):
        ctrl, tr, _gpio_b, pi5, tmpdir = self._make_stack()
        try:
            ctrl.acquire_lease("op-1")
            ctrl.home("op-1", joint="J3", direction=-1)

            def boom():
                raise OSError("simulated gpio read failure")

            pi5.read_home_switches = boom  # type: ignore[assignment]
            ctrl.start()
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and ctrl._pi5_fault_reason is None:
                time.sleep(0.02)
            self.assertIsNotNone(ctrl._pi5_fault_reason)
            self.assertIn("pi5_homing_error", ctrl._pi5_fault_reason)
            self.assertTrue(ctrl._thread is not None and ctrl._thread.is_alive())
            ctrl.stop()
        finally:
            tmpdir.cleanup()

    def test_6dof_fk_ik_and_move_xyz(self):
        from kinematics import fk_6dof

        ctrl, tr, _gpio_b, pi5, tmpdir = self._make_stack()
        try:
            ctrl.acquire_lease("op-1")
            # Bench-zero all 6 axes so supervisors are homed
            ctrl.bench_zero("op-1", joint="ALL", open_loop_bench=True)
            for ax in range(7):
                self.assertIn(f"ZERO {ax}", tr.tx)

            # Verify FK reflects J3 elbow motion (proves fk_6dof, not fk_j1_j2)
            j4_30_steps = int(round(30.0 / 360.0 * 76800))
            packet = self._telem(steps=(0, 0, 0, j4_30_steps, 0, 0, 0))
            tr.rx.append(json.dumps({"type": "telem", **vars(packet)}))
            ctrl._ingest_telemetry(ctrl._bridge.poll_telemetry(), ctrl._sample_pi5_inputs())
            expected = fk_6dof([0.0, 0.0, 0.0, math.radians(30.0), 0.0, 0.0, 0.0])
            fk_snap = ctrl.snapshot()["fk"]
            self.assertAlmostEqual(fk_snap["x"], expected.x, places=3)
            self.assertAlmostEqual(fk_snap["y"], expected.y, places=3)
            self.assertAlmostEqual(fk_snap["z"], expected.z, places=3)

            # Solve 6-DOF IK and execute move_xyz -> emits MOVE_ALL
            tr.tx.clear()
            res = ctrl.move_xyz("op-1", 0.25, 0.05, 0.40, speed_scale=0.6)
            self.assertTrue(res["ok"])
            self.assertEqual(len(res["joints_deg"]), 7)
            self.assertTrue(any(cmd.startswith("MOVE_ALL ") for cmd in tr.tx))
        finally:
            pi5.close()
            tmpdir.cleanup()


if __name__ == "__main__":
    unittest.main()
