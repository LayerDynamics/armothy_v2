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

from esp32_bridge import ArmothyEsp32Bridge  # noqa: E402
from joints import ARMOTHY_JOINTS  # noqa: E402
from run_sil import ArmothySilRunner  # noqa: E402
from supervisor import JointState  # noqa: E402


class PosixPtyTransport:
    """Zero-dependency LineTransport talking to a real POSIX /dev/ttysXXX device."""

    def __init__(self, path: str, timeout_s: float = 0.1):
        self._fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self._timeout_s = timeout_s
        self._buf = bytearray()

    def write_line(self, line: str) -> None:
        os.write(self._fd, (line.rstrip("\r\n") + "\n").encode("ascii"))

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
            init_q1_deg=4.0,
            init_q2_deg=4.0,
            home_band_deg=1.0,
            tick_hz=1000,
        )
        self.sim.start()
        self.transport = PosixPtyTransport(self.sim.pty_path, timeout_s=0.1)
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

    def test_full_homing_sync_move_and_gravity_safe_jam_fault(self):
        # 1. Configure limits and enable both drivers
        self.bridge.configure_safety_limits()
        self.bridge.set_enables(gravity_enabled=True, other_enabled=True)

        # 2. Onboard 2-stage debounced homing on J1 and J2
        self.bridge.start_homing("J1", direction=-1, approach_rad_s=math.radians(15.0), backoff_rad_s=math.radians(5.0))
        self.bridge.start_homing("J2", direction=-1, approach_rad_s=math.radians(15.0), backoff_rad_s=math.radians(5.0))
        t_home = self._poll_until(lambda t: t.homed == (True, True) and t.mode == (0, 0), timeout_s=8.0)
        self.assertFalse(t_home.fault_hold)
        self.assertEqual(t_home.steps[:2], (0, 0))
        self.assertEqual(t_home.enc, (0, 0))

        # Sync host supervisors to homed state
        for name, idx in self.bridge.AXIS_INDEX.items():
            self.bridge.supervisors[name].sync_external_homed(commanded_steps=t_home.steps[idx])

        # 3. Coordinated MOVE_SYNC under gravity
        self.bridge.move_synchronized(
            {"J1": 0.0, "J2": 0.0},
            {"J1": math.radians(30.0), "J2": math.radians(20.0)},
            speed_scale=0.8,
        )
        t_arrived = self._poll_until(
            lambda t: t.mode == (0, 0) and abs(t.steps[0] - 1600) <= 2 and abs(t.steps[1] - 2844) <= 2,
            timeout_s=8.0,
        )
        self.assertFalse(t_arrived.fault_hold)
        # Verify physical optical encoder tracked the gravity-loaded J2 move within 2 deg
        j2_enc_deg = t_arrived.enc[1] * (360.0 / 384.0)
        self.assertAlmostEqual(j2_enc_deg, 20.0, delta=2.0)

        # 4. Inject a physical jam on J2 and command another move -> real C++ firmware must trip FERR
        self.sim.set_jam(1, True)
        self.bridge.move_joint("J2", math.radians(45.0))
        t_fault = self._poll_until(lambda t: t.fault_hold, timeout_s=5.0)
        self.assertEqual(t_fault.fault, "j2_following_error")
        # Gravity-safe FAULT_HOLD: EN_GRAVITY stays ON, EN_OTHER turns OFF
        self.assertTrue(t_fault.en_grav)
        self.assertFalse(t_fault.en_other)
        self.assertEqual(self.bridge.supervisors["J2"].state, JointState.FAULT_HOLD)

        # Release jam: arm may spring forward ~3 deg of pre-fault belt/rotor windup,
        # but EN_GRAVITY holds it near ~24 deg instead of falling under gravity.
        self.sim.set_jam(1, False)
        q2_before = self.sim.plant.q[1]
        time.sleep(0.25)
        q2_held = self.sim.plant.q[1]
        self.assertLess(abs(q2_held - q2_before), math.radians(5.0))

        # Contrast: explicit ESTOP_DROP disables EN_GRAVITY, so gravity pulls J2 downward
        self.bridge.estop(drop_torque=True)
        time.sleep(0.35)
        q2_dropped = self.sim.plant.q[1]
        self.assertGreater(q2_dropped - q2_held, math.radians(10.0))

        # 5. CLEAR_FAULT must reset homed=False on MCU and reject unhomed MOVE
        self.bridge.clear_fault_and_rehome()
        t_cleared = self._poll_until(lambda t: not t.fault_hold and t.homed == (False, False), timeout_s=3.0)
        self.assertEqual(t_cleared.homed, (False, False))

    def test_homing_approach_timeout_trips_gravity_safe_fault_hold(self):
        # Set an intentionally tight homing approach cap (50 steps) while starting 4 deg away (~568 steps on J2)
        self.bridge.set_enables(gravity_enabled=True, other_enabled=True)
        self.transport.write_line("HOME_LIMIT 1 50 50")
        self.bridge.start_homing("J2", direction=-1, approach_rad_s=math.radians(15.0), backoff_rad_s=math.radians(5.0))
        t_timeout = self._poll_until(lambda t: t.fault_hold, timeout_s=5.0)
        self.assertEqual(t_timeout.fault, "j2_home_approach_timeout")
        self.assertTrue(t_timeout.en_grav)
        self.assertFalse(t_timeout.en_other)


if __name__ == "__main__":
    unittest.main()
