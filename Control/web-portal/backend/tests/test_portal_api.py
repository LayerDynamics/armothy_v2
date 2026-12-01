"""Integration tests for Armothy Web Portal FastAPI + WebSocket backend
running against the REAL compiled C++ firmware + MuJoCo physics plant over a real PTY.
"""
from __future__ import annotations

from pathlib import Path
import sys
import tempfile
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

    def test_rest_ws_homing_sync_move_lease_and_universal_estop(self):
        # 1. Health & config & analytical IK
        r = self.client.get("/api/health")
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.json()["connected"])

        ik = self.client.post("/api/ik", json={"x": 0.18, "y": 0.0, "z": 0.216})
        self.assertEqual(ik.status_code, 200)
        self.assertEqual(len(ik.json()["branches"]), 2)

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
            lambda s: s["homed"] == [True, True] and s["mode"] == [0, 0],
            timeout_s=10.0,
        )
        self.assertFalse(homed["fault_hold"])

        # 4. Stream live telemetry over WebSocket
        with self.client.websocket_connect("/ws/telemetry?client_id=observer-2") as ws:
            pkt = ws.receive_json()
            self.assertEqual(pkt["homed"], [True, True])
            self.assertIn("fk", pkt)

        # 5. Synchronized move under MuJoCo gravity
        mv = self.client.post(
            "/api/move-sync",
            json={"j1_deg": 30.0, "j2_deg": 20.0, "speed_scale": 0.8},
            headers={"X-Client-Id": "op-1"},
        )
        self.assertEqual(mv.status_code, 200)
        arrived = self._wait_state(
            lambda s: (
                s["mode"] == [0, 0]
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


if __name__ == "__main__":
    unittest.main()
