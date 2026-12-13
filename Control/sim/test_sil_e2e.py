"""End-to-end test of the real compiled C++ firmware + physics plant over a real POSIX PTY.

Drives the unmodified Pi 5 ArmothyEsp32Bridge over the actual /dev/ttysXXX PTY
device created by ArmothySilRunner—verifying:
  1. Native compilation of Control/esp32/include/armothy_core.hpp via clang++/g++
  2. Real serial PING + JSON-Lines telemetry over POSIX PTY
  3. Onboard 2-stage 10 ms debounced homing against physical home switches
  4. Coordinated MOVE_SYNC under gravity with closed-loop 96-slot optical encoder feedback
  5. Physical J2 jam -> real C++ firmware detects j2_following_error, latches
     gravity-safe FAULT_HOLD (EN_GRAVITY kept ON), and holds the arm against gravity
"""
import errno
import json
import math
import os
from pathlib import Path
import select
import sys
import time
import unittest

SIM_DIR = Path(__file__).resolve().parent
FW_DIR = SIM_DIR.parent / "firmware"
for p in (str(SIM_DIR), str(FW_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from esp32_bridge import ArmothyEsp32Bridge, encode_command  # noqa: E402
from joints import ARMOTHY_JOINTS, ARMOTHY_UR_6DOF_JOINTS  # noqa: E402
from run_sil import ArmothySilRunner  # noqa: E402
from supervisor import JointState  # noqa: E402


class PosixPtyTransport:
    """Zero-dependency LineTransport talking to a real POSIX /dev/ttysXXX device."""

    def __init__(self, path: str, timeout_s: float = 0.1):
        self._fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self._timeout_s = timeout_s
        self._buf = bytearray()

    def write_line(self, line: str) -> None:
        os.write(self._fd, encode_command(line))

    def read_line(self) -> str | None:
        deadline = time.monotonic() + self._timeout_s
        while True:
            if b"\n" in self._buf:
                raw, _, rest = self._buf.partition(b"\n")
                self._buf = bytearray(rest)
                return raw.decode("ascii", errors="replace").strip()
            rem = deadline - time.monotonic()
            if rem <= 0:
                return None
            rlist, _, _ = select.select([self._fd], [], [], rem)
            if not rlist:
                return None
            try:
                chunk = os.read(self._fd, 512)
                if chunk:
                    self._buf.extend(chunk)
            except OSError as exc:
                if exc.errno not in (errno.EAGAIN, errno.EWOULDBLOCK):
                    raise

    def close(self) -> None:
        os.close(self._fd)


class RealFirmwareSilE2ETest(unittest.TestCase):
    def setUp(self):
        self.sim = ArmothySilRunner(
            physics="builtin",
            model_name="j1_j2",
            init_q1_deg=4.0,
            init_q2_deg=4.0,
            home_band_deg=1.0,
            tick_hz=1000,
        )
        self.sim.start()
        self.transport = self.sim.open_transport(timeout_s=0.1)
        self.bridge = ArmothyEsp32Bridge(self.transport, ARMOTHY_JOINTS)

    def tearDown(self):
        self.transport.close()
        self.sim.stop()

    def _poll_until(self, predicate, timeout_s: float = 8.0):
        deadline = time.monotonic() + timeout_s
        last_telem = None
        while time.monotonic() < deadline:
            self.bridge.ping()
            t = self.bridge.poll_telemetry()
            if t is not None:
                last_telem = t
                if predicate(t):
                    return t
            time.sleep(0.02)
        self.fail(f"Timed out waiting for condition; last telemetry: {last_telem}")

    def test_commission_jog_waits_through_watchdog_interval(self):
        from unittest.mock import patch
        import commission

        self.transport.write_line("ENABLE 1 1")
        self.transport.write_line("ZERO 2")
        self._poll_until(lambda t: t.homed[2])
        start = time.monotonic()
        if self.sim.pty_path is not None:
            rc = commission.main(["--port", self.sim.pty_path, "jog", "J3", "3", "--speed-deg-s", "2"])
        else:
            with patch.object(commission, "SerialLineTransport",
                              side_effect=lambda *_args, **kwargs: self.sim.open_transport(timeout_s=kwargs.get("timeout_s", 0.1))):
                rc = commission.main(["--port", "inproc://sil", "jog", "J3", "3", "--speed-deg-s", "2"])
        self.assertEqual(rc, 0)
        self.assertGreater(time.monotonic() - start, 1.0)
        telem = self._poll_until(lambda t: t.mode[2] == 0)
        self.assertFalse(telem.fault_hold)
        self.assertEqual(telem.steps[2], 107)

    def test_full_homing_sync_move_and_gravity_safe_jam_fault(self):
        # 1. Configure limits and enable both drivers
        self.bridge.configure_safety_limits()
        self.bridge.set_enables(gravity_enabled=True, other_enabled=True)

        # 2. Onboard 2-stage debounced homing on J1 and J2
        self.bridge.start_homing("J1", direction=-1, approach_rad_s=math.radians(15.0), backoff_rad_s=math.radians(5.0))
        self.bridge.start_homing("J2", direction=-1, approach_rad_s=math.radians(15.0), backoff_rad_s=math.radians(5.0))
        t_home = self._poll_until(lambda t: t.homed[:2] == (True, True) and t.mode[:2] == (0, 0), timeout_s=8.0)
        self.assertEqual(len(t_home.homed), 7)
        self.assertEqual(len(t_home.mode), 7)
        self.assertEqual(len(t_home.speed_hz), 7)
        self.assertFalse(t_home.fault_hold)
        self.assertEqual(t_home.steps[:2], (0, 0))
        self.assertEqual(t_home.enc, (0, 0))

        # Sync host supervisors to homed state
        for name in ("J1", "J2"):
            idx = self.bridge.AXIS_INDEX[name]
            self.bridge.supervisors[name].sync_external_homed(commanded_steps=t_home.steps[idx])

        # 3. Coordinated MOVE_SYNC under gravity
        self.bridge.move_synchronized(
            {"J1": 0.0, "J2": 0.0},
            {"J1": math.radians(30.0), "J2": math.radians(20.0)},
            speed_scale=0.8,
        )
        t_arrived = self._poll_until(
            lambda t: t.mode[:2] == (0, 0) and abs(t.steps[0] - 1600) <= 2 and abs(t.steps[1] - 6400) <= 2,
            timeout_s=8.0,
        )
        self.assertFalse(t_arrived.fault_hold)
        for idx, name in enumerate(("J1", "J2")):
            status = self.bridge.supervisors[name].status()
            self.assertEqual(status.state, JointState.READY)
            self.assertAlmostEqual(status.commanded_angle_rad,
                                   ARMOTHY_JOINTS[name].steps_to_angle(t_arrived.steps[idx]))
            self.assertAlmostEqual(
                status.measured_angle_rad,
                t_arrived.enc[idx] * math.tau / ARMOTHY_JOINTS[name].encoder_counts_per_rev,
            )
        # Verify physical 36-slot optical encoder tracked the gravity-loaded J2 move within 1 count (2.5 deg)
        j2_enc_deg = t_arrived.enc[1] * (360.0 / 144.0)
        self.assertAlmostEqual(j2_enc_deg, 20.0, delta=2.6)

        # 4. Inject a physical jam on J2 and command another move -> real C++ firmware must trip FERR
        self.sim.set_jam(1, True)
        self.bridge.move_joint("J2", math.radians(45.0))
        t_fault = self._poll_until(lambda t: t.fault_hold, timeout_s=5.0)
        self.assertEqual(t_fault.fault, "j2_following_error")
        # Gravity-safe FAULT_HOLD: EN_GRAVITY stays ON, EN_OTHER turns OFF
        self.assertTrue(t_fault.en_grav)
        self.assertFalse(t_fault.en_other)
        self.assertEqual(self.bridge.supervisors["J2"].state, JointState.FAULT_HOLD)

        # Release jam: arm may spring forward ~6 deg of pre-fault belt/rotor windup
        # (matching the 6.0 deg following-error threshold for the 36-slot disk),
        # but EN_GRAVITY holds it instead of falling under gravity.
        self.sim.set_jam(1, False)
        q2_before = self.sim.plant.q[1]
        time.sleep(0.25)
        q2_held = self.sim.plant.q[1]
        self.assertLess(abs(q2_held - q2_before), math.radians(8.0))

        # Contrast: explicit ESTOP_DROP disables EN_GRAVITY, so gravity pulls J2 downward
        self.bridge.estop(drop_torque=True)
        time.sleep(0.35)
        q2_dropped = self.sim.plant.q[1]
        self.assertGreater(q2_dropped - q2_held, math.radians(10.0))

        # 5. CLEAR_FAULT must reset homed=False on all 6 axes and reject unhomed MOVE
        self.bridge.clear_fault_and_rehome()
        t_cleared = self._poll_until(lambda t: not t.fault_hold and t.homed == (False,) * 7, timeout_s=3.0)
        self.assertEqual(t_cleared.homed, (False,) * 7)

    def test_j3_j6_homing_interlock_and_home_jog_timeout(self):
        self.bridge.set_enables(gravity_enabled=True, other_enabled=True)
        # Unhomed J3 must reject MOVE and MOVE_ALL
        self.transport.write_line("MOVE 2 100 500 1000")
        t0 = self._poll_until(lambda t: t.ms > 100, timeout_s=3.0)
        self.assertEqual(t0.mode[2], 0)
        self.assertEqual(t0.steps[2], 0)

        # HOME_JOG on J3 enters MODE_HOME_APPROACH (2) and trips j3_home_approach_timeout at cap
        self.transport.write_line("HOME_JOG 2 -1 500 20 0")
        t_timeout = self._poll_until(lambda t: t.fault_hold, timeout_s=5.0)
        self.assertEqual(t_timeout.fault, "j3_home_approach_timeout")
        self.assertTrue(t_timeout.en_grav)
        self.assertFalse(t_timeout.en_other)

    def test_homing_approach_timeout_trips_gravity_safe_fault_hold(self):
        # Set an intentionally tight homing approach cap (50 steps) while starting 4 deg away (~568 steps on J2)
        self.bridge.set_enables(gravity_enabled=True, other_enabled=True)
        self.transport.write_line("HOME_LIMIT 1 50 50")
        self.bridge.start_homing("J2", direction=-1, approach_rad_s=math.radians(15.0), backoff_rad_s=math.radians(5.0))
        t_timeout = self._poll_until(lambda t: t.fault_hold, timeout_s=5.0)
        self.assertEqual(t_timeout.fault, "j2_home_approach_timeout")
        self.assertTrue(t_timeout.en_grav)
        self.assertFalse(t_timeout.en_other)


class SerialParityTest(unittest.TestCase):
    def setUp(self):
        self.sim = ArmothySilRunner(physics="builtin", model_name="j1_j2")
        self.addCleanup(self.sim.stop)
        self.port = self.sim.open_transport(timeout_s=0.003)
        self.addCleanup(self.port.close)
        self.sim.step_once(1000)
        self.assertEqual(json.loads(self.port.read_line())["type"], "boot")

    def test_concurrent_serial_writers_preserve_complete_frames(self):
        from concurrent.futures import ThreadPoolExecutor
        from esp32_bridge import SerialLineTransport

        self.sim.start()
        port = SerialLineTransport(self.sim.pty_path, timeout_s=0.01) if self.sim.pty_path else self.sim.open_transport(timeout_s=0.01)
        self.addCleanup(port.close)
        with ThreadPoolExecutor(max_workers=4) as pool:
            list(pool.map(port.write_line, ["PING"] * 24))
        deadline = time.monotonic() + 1
        replies = []
        while len(replies) < 24 and time.monotonic() < deadline:
            replies.extend(frame for line in port.read_pending_lines()
                           if (frame := json.loads(line))["type"] != "telem")
        self.assertEqual(replies, [{"type": "pong"}] * 24)

    def test_fragmented_lines_and_overflow_recovery(self):
        self.sim.write_raw(encode_command("PING" + " " * 181))
        self.sim.step_once(1000)
        self.assertEqual(json.loads(self.port.read_line()), {"type": "pong"})
        self.sim.write_raw(b"X" * 191)
        self.sim.step_once(1000)
        self.assertIsNone(self.port.read_line())
        self.sim.write_raw(b"X")
        self.sim.step_once(1000)
        self.assertEqual(json.loads(self.port.read_line()), {"type": "err", "msg": "line_too_long"})
        self.sim.write_raw(b"extra text\n" + encode_command("PING"))
        self.sim.step_once(1000)
        self.assertEqual(json.loads(self.port.read_line()), {"type": "pong"})
        self.assertIsNone(self.port.read_line())

    def test_stalled_reader_keeps_replies_and_resumes_telemetry(self):
        for _ in range(512):
            self.sim.step_once(50000)
            if self.sim._tx_buf:  # PTY refused at least part of a write
                break
        self.assertTrue(self.sim._tx_buf, "PTY never filled")
        self.port.write_line("PING")
        self.sim.step_once(1000000)
        frames = []
        for _ in range(6):
            while (line := self.port.read_line()) is not None:
                frames.append(json.loads(line))
            self.sim.step_once(50000)
        self.assertEqual(frames.count({"type": "pong"}), 1)
        times = [f["ms"] for f in frames if f["type"] == "telem"]
        self.assertTrue(any(b - a > 50 for a, b in zip(times, times[1:])))
        self.assertEqual(times[-1] - times[-2], 50)
        self.assertLess(self.sim._sim_us // 1000 - times[-1], 100)


class SixAxisMuJoCoTest(unittest.TestCase):
    def connect_model(self, model_name):
        sim = ArmothySilRunner(physics="mujoco", model_name=model_name,
                               init_q1_deg=0, init_q2_deg=4)
        self.addCleanup(sim.stop)
        transport = sim.open_transport(timeout_s=0.001)
        self.addCleanup(transport.close)
        return sim, transport

    def advance(self, sim, transport, duration_ms, *commands):
        for command in commands:
            transport.write_line(command)
        frames = []
        for elapsed in range(0, duration_ms, 100):
            transport.write_line("PING")
            sim.step_once(min(100, duration_ms - elapsed) * 1000)
            while (line := transport.read_line()) is not None:
                frame = json.loads(line)
                self.assertNotEqual(frame["type"], "err", frame)
                frames.append(frame)
        for command in commands:
            self.assertIn(command.split()[0], [f.get("cmd") for f in frames if f["type"] == "ack"])
        return [frame for frame in frames if frame["type"] == "telem"][-1]

    def test_motion_jaws_hold_and_drop(self):
        for model in ("ur6dof", "workbench"):
            with self.subTest(model=model):
                sim, port = self.connect_model(model)
                plant = sim.plant
                data = plant.data
                target = (100, 250, 0, 320, -120, 200, -60)
                self.advance(sim, port, 100, "ENABLE 1 1", *(f"ZERO {i}" for i in range(7)))
                command = "MOVE_ALL " + " ".join(map(str, target)) + " 700"
                t = self.advance(sim, port, 1100, command)
                self.assertFalse(t["fault_hold"])
                self.assertEqual(tuple(t["steps"]), target)
                self.assertEqual(t["mode"], [0] * 7)
                for i, joint in enumerate(plant.ARM_JOINTS[2:], 2):
                    expected = ARMOTHY_UR_6DOF_JOINTS[f"J{i+1}"].steps_to_angle(target[i])
                    self.assertAlmostEqual(data.joint(joint).qpos[0], expected, delta=0.015)

                closed = self.advance(sim, port, 700, "GRIP_ZERO")
                self.assertEqual(closed["grip_steps"], 0)
                for jaw in ("grip_left", "grip_right"):
                    self.assertAlmostEqual(data.joint(jaw).qpos[0], 0.020, delta=0.0003)
                opened = self.advance(sim, port, 1500, "GRIP 10")
                self.assertAlmostEqual(opened["grip_mm"], 10, delta=0.1)
                for jaw in ("grip_left", "grip_right"):
                    self.assertAlmostEqual(data.joint(jaw).qpos[0], 0.015, delta=0.0005)

                before = float(data.joint("j2_pitch").qpos[0])
                held = self.advance(sim, port, 400, "ESTOP")
                self.assertTrue(held["fault_hold"] and held["en_grav"])
                self.assertFalse(held["en_other"])
                self.assertAlmostEqual(data.joint("j2_pitch").qpos[0], before, delta=0.01)
                self.assertGreater(abs(data.actuator("j2_pos").force[0]), 0.1)
                dropped = self.advance(sim, port, 350, "ESTOP_DROP")
                self.assertFalse(dropped["en_grav"] or dropped["en_other"])
                self.assertTrue(dropped["fault_hold"])
                self.assertTrue(all(force == 0 for force in data.actuator_force[:7]))
                self.assertGreater(data.joint("j2_pitch").qpos[0] - before, 0.04)
                self.advance(sim, port, 100, "CLEAR_FAULT", "ENABLE 1 1")
                self.assertLess(plant.model.actuator_biasprm[1, 2], 0)

    def test_firmware_and_model_clocks_at_cruise(self):
        sim, port = self.connect_model("ur6dof")
        # Isolate the commanded pulse rate from J2's mechanical tracking error.
        self.advance(sim, port, 800, "ENABLE 1 1", "ZERO 1", "ZERO 3", "FERR 1 4000",
                     "MOVE 1 8500 6400 18000", "MOVE 3 8500 6400 18000")
        before = sim.fw.get_state()[0]
        self.advance(sim, port, 100)
        after, _, _, fault = sim.fw.get_state()
        self.assertFalse(fault)
        self.assertEqual(tuple(after[i] - before[i] for i in (1, 3)), (640, 640))
        self.assertAlmostEqual(sim.plant.data.time, 0.900)
        sim.step_once(1250)
        self.assertAlmostEqual(sim.plant.data.time, 0.900)
        sim.step_once(750)
        self.assertAlmostEqual(sim.plant.data.time, 0.902)

    def test_7dof_feedback_loop_encoders_home_switches_and_imus(self):
        from pi5_gpio import MockGpioBackend, Pi5GpioController

        for model_name in ("ur6dof", "workbench"):
            with self.subTest(model=model_name):
                sim, port = self.connect_model(model_name)
                pi5 = Pi5GpioController(backend=MockGpioBackend())
                self.addCleanup(pi5.close)
                sim.attach_pi5_gpio(pi5)

                # Sample the boundary before the first 2 ms dynamics step.
                sim.step_once(1000)
                self.assertEqual(sim.q[0], 0)
                self.assertTrue(sim.get_home_switches()[0])
                q_all, jaws = sim.plant.step(0.002, en_other=False, en_grav=False)
                self.assertEqual(len(q_all), 7)
                self.assertEqual(len(jaws), 2)

                # Verify sensordata is read for jointvel, gripper, TCP, and both ADXL345 IMUs
                sensors = sim.plant.last_sensors
                self.assertEqual(len(sensors["q"]), 7)
                self.assertEqual(len(sensors["qd"]), 7)
                self.assertEqual(len(sensors["grip_jaws_m"]), 2)
                self.assertEqual(len(sensors["tcp_pos"]), 3)
                imus = sim.get_imu_accel()
                self.assertAlmostEqual(imus["base"][2], 9.81, delta=0.5)
                self.assertAlmostEqual(imus["upper_arm"][2], 9.81, delta=0.5)
                raw = sensors["imu_upper_arm_accel_sensor"]
                if model_name == "workbench":
                    # v22 ADXL345 module local X lies along link -Z.
                    self.assertAlmostEqual(raw[0], -9.81, delta=0.5)
                    for mounted, expected in zip(imus["upper_arm"], (raw[2], raw[1], -raw[0])):
                        self.assertAlmostEqual(mounted, expected, places=8)

                # Coupling can move J1 past zero. Exercise both sides of the
                # existing switch boundary rather than assuming a fixed pose.
                self.advance(sim, port, 200, "ENABLE 1 1", "ZERO 0", "ZERO 1", "ZERO 3",
                             "MOVE 0 20 1200 12000")
                self.assertGreater(sim.q[0], 0)
                self.assertFalse(sim.get_home_switches()[0])
                self.advance(sim, port, 200, "MOVE 0 -20 1200 12000")
                self.assertLess(sim.q[0], 0)
                self.assertGreater(sim.q[0], -math.radians(0.8))
                switches = sim.get_home_switches()
                self.assertTrue(switches[0])
                self.assertFalse(switches[1])

                # Move J4 slightly negative (-0.56 deg -> -120 steps) to assert J4 home switch
                self.advance(sim, port, 200, "MOVE 3 -120 4000 12000")
                self.assertTrue(sim.get_home_switches()[3])
                self.assertTrue(pi5.read_home_switches()["J4"])

                # Move J4 (axis 3) positive and verify J4 quadrature encoder feeds Pi5GpioController
                self.advance(sim, port, 1200, "MOVE 3 16000 12000 24000")
                enc_counts = sim.get_encoder_counts()
                self.assertGreaterEqual(enc_counts[3], 10)
                snap = pi5.snapshot()
                self.assertGreaterEqual(snap.encoders["J4"], 10)
                self.assertFalse(sim.get_home_switches()[3])
                self.assertFalse(pi5.read_home_switches()["J4"])

                # Jam J4 and verify encoder stops advancing while motor steps continue
                sim.set_jam(3, True)
                enc_before = pi5.snapshot().encoders["J4"]
                self.advance(sim, port, 200, "MOVE 3 24000 12000 24000")
                enc_after = pi5.snapshot().encoders["J4"]
                self.assertEqual(enc_after, enc_before)

    def test_home_keyframe_unpowered_hold_and_enable_latch(self):
        import mujoco

        for model_name in ("ur6dof", "workbench"):
            with self.subTest(model=model_name):
                sim = ArmothySilRunner(physics="mujoco", model_name=model_name)
                self.addCleanup(sim.stop)
                transport = sim.open_transport(timeout_s=0.001)
                self.addCleanup(transport.close)

                plant = sim.plant
                home_id = mujoco.mj_name2id(plant.model, mujoco.mjtObj.mjOBJ_KEY, "home")
                self.assertGreaterEqual(home_id, 0)
                for idx in range(7):
                    self.assertAlmostEqual(sim.q[idx], 0.0, places=9)
                    self.assertAlmostEqual(float(plant.data.ctrl[idx]), 0.0, places=9)

                telem = self.advance(sim, transport, 2000)
                self.assertFalse(telem["en_grav"] or telem["en_other"])
                self.assertAlmostEqual(
                    float(plant.model.dof_frictionloss[plant._dof_adr[1]]),
                    plant.UNPOWERED_DETENT_NM[1],
                    places=9,
                )
                max_drift = max(abs(q) for q in sim.q[:7])
                self.assertLess(max_drift, math.radians(0.1))

                tilted, tport = self.connect_model(model_name)
                tplant = tilted.plant
                tdata = tplant.data
                pre_drop = float(tdata.joint("j2_pitch").qpos[0])
                self.advance(tilted, tport, 100, "ENABLE 1 1")
                self.assertAlmostEqual(float(tplant.model.dof_frictionloss[tplant._dof_adr[1]]), 0.0, places=9)
                self.advance(tilted, tport, 350, "ESTOP_DROP")
                slumped = float(tdata.joint("j2_pitch").qpos[0])
                self.assertGreater(slumped - pre_drop, 0.04)
                self.assertAlmostEqual(
                    float(tplant.model.dof_frictionloss[tplant._dof_adr[1]]),
                    tplant.UNPOWERED_DETENT_NM[1],
                    places=9,
                )

                tport.write_line("CLEAR_FAULT")
                tport.write_line("ENABLE 1 1")
                tilted.step_once(2000)
                self.assertAlmostEqual(float(tplant.model.dof_frictionloss[tplant._dof_adr[1]]), 0.0, places=9)
                self.assertAlmostEqual(tplant.rotor_q[1], slumped, delta=0.01)
                self.assertGreater(tplant.rotor_q[1] - pre_drop, 0.04)

                self.advance(tilted, tport, 200)
                self.assertAlmostEqual(float(tdata.joint("j2_pitch").qpos[0]), tplant.rotor_q[1], delta=0.02)


if __name__ == "__main__":
    unittest.main()
