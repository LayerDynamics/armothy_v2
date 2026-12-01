#!/usr/bin/env python3
"""True-to-device Armothy Firmware + Physics Simulator behind a real POSIX PTY.

Compiles and runs the EXACT C++17 firmware core (Control/esp32/include/armothy_core.hpp)
coupled to a real rigid-body physics plant (MuJoCo when installed, or built-in
2-DOF Lagrangian gravity/inertia dynamics) and exposes a real OS serial device
(/dev/ttysXXX on macOS, /dev/pts/X on Linux).

Supports:
  --model j1_j2      : Legacy 2-DOF J1/J2 plant (default for existing E2E tests)
  --model ur6dof     : Full 6-DOF UR Coaxial + 24BYJ-48 parallel jaw gripper
  --model workbench  : Full 6-DOF UR Coaxial + workbench vials + wrist/overhead cameras
"""
import argparse
import ctypes
import errno
import math
import os
from pathlib import Path
import platform
import pty
import subprocess
import sys
import termios
import threading
import time
import tty

SIM_DIR = Path(__file__).resolve().parent
REPO_ROOT = SIM_DIR.parents[1]
CORE_HPP = REPO_ROOT / "Control" / "esp32" / "include" / "armothy_core.hpp"
BRIDGE_CPP = SIM_DIR / "armothy_sim_bridge.cpp"
SIM_XML_DIR = REPO_ROOT / "Control" / "ros2" / "armothy_bringup" / "sim"
MJCF_XML = SIM_XML_DIR / "armothy_j1_j2.xml"
MJCF_MODELS = {
    "j1_j2": SIM_XML_DIR / "armothy_j1_j2.xml",
    "ur6dof": SIM_XML_DIR / "armothy_ur_coaxial_6dof.xml",
    "workbench": SIM_XML_DIR / "armothy_workbench.xml",
}

LIB_EXT = ".dylib" if platform.system() == "Darwin" else ".so"
LIB_PATH = SIM_DIR / f"libarmothy_fw{LIB_EXT}"

GRAY_AB = ((0, 0), (0, 1), (1, 1), (1, 0))

STEPS_PER_RAD = (
    19200.0 / (2.0 * math.pi),   # J1:  6:1
    51200.0 / (2.0 * math.pi),   # J2: 16:1
    38400.0 / (2.0 * math.pi),   # J3: 12:1
    12800.0 / (2.0 * math.pi),   # J4:  4:1
    12800.0 / (2.0 * math.pi),   # J5:  4:1
     3200.0 / (2.0 * math.pi),   # J6:  1:1
)
GRIP_HALF_STEPS_PER_MM = 43.46012
ENC_COUNTS_PER_RAD = 384.0 / (2.0 * math.pi)  # 96-slot optical disk, x4 decoding


def ensure_firmware_lib() -> Path:
    """Compile armothy_core.hpp + armothy_sim_bridge.cpp into a native shared lib."""
    needs_build = not LIB_PATH.exists()
    if not needs_build:
        lib_mtime = LIB_PATH.stat().st_mtime
        needs_build = (
            CORE_HPP.stat().st_mtime > lib_mtime
            or BRIDGE_CPP.stat().st_mtime > lib_mtime
        )
    if needs_build:
        compiler = "clang++" if platform.system() == "Darwin" else "g++"
        cmd = [
            compiler,
            "-std=c++17",
            "-O2",
            "-shared",
            "-fPIC",
            str(BRIDGE_CPP),
            "-o",
            str(LIB_PATH),
        ]
        subprocess.run(cmd, check=True)
    return LIB_PATH


class NativeFirmware:
    """ctypes binding to the compiled C++17 ArmothyCore shared library."""

    def __init__(self, init_ms: int = 0, j1_ab: int = 0, j2_ab: int = 0):
        lib_path = ensure_firmware_lib()
        self._lib = ctypes.CDLL(str(lib_path))
        c_void_p = ctypes.c_void_p
        c_uint32 = ctypes.c_uint32
        c_uint8 = ctypes.c_uint8
        c_int32 = ctypes.c_int32
        c_char_p = ctypes.c_char_p

        self._lib.armothy_create.argtypes = [c_uint32, c_uint8, c_uint8]
        self._lib.armothy_create.restype = c_void_p
        self._lib.armothy_destroy.argtypes = [c_void_p]
        self._lib.armothy_rx_line.argtypes = [c_void_p, c_char_p, c_uint32, c_uint32]
        self._lib.armothy_pop_tx_line.argtypes = [c_void_p, c_char_p, c_int32]
        self._lib.armothy_pop_tx_line.restype = c_int32
        self._lib.armothy_set_encoder_pins.argtypes = [c_void_p, c_uint8, c_uint8, c_uint8, c_uint32]
        self._lib.armothy_set_home_switch.argtypes = [c_void_p, c_uint8, c_uint8]
        self._lib.armothy_tick.argtypes = [c_void_p, c_uint32, c_uint32]
        self._lib.armothy_consume_step_deltas.argtypes = [c_void_p, ctypes.POINTER(c_int32)]
        self._lib.armothy_get_state.argtypes = [
            c_void_p,
            ctypes.POINTER(c_int32),
            ctypes.POINTER(c_uint8),
            ctypes.POINTER(c_uint8),
            ctypes.POINTER(c_uint8),
        ]
        self._lib.armothy_get_gripper_state.argtypes = [
            c_void_p,
            ctypes.POINTER(c_int32),
            ctypes.POINTER(c_uint8),
        ]

        self._ctx = self._lib.armothy_create(init_ms, j1_ab, j2_ab)
        self._buf = ctypes.create_string_buffer(512)
        self._deltas = (c_int32 * 6)()
        self._steps = (c_int32 * 6)()

    def rx_line(self, line: str, now_ms: int, now_us: int) -> None:
        self._lib.armothy_rx_line(self._ctx, line.encode("ascii"), now_ms, now_us)

    def pop_tx_line(self) -> str | None:
        n = self._lib.armothy_pop_tx_line(self._ctx, self._buf, len(self._buf))
        if n <= 0:
            return None
        return self._buf.value.decode("ascii", errors="replace")

    def set_encoder_pins(self, axis: int, a: int, b: int, now_us: int) -> None:
        self._lib.armothy_set_encoder_pins(self._ctx, axis, a, b, now_us)

    def set_home_switch(self, axis: int, asserted: bool) -> None:
        self._lib.armothy_set_home_switch(self._ctx, axis, 1 if asserted else 0)

    def tick(self, now_ms: int, now_us: int) -> None:
        self._lib.armothy_tick(self._ctx, now_ms, now_us)

    def consume_step_deltas(self) -> tuple[int, ...]:
        self._lib.armothy_consume_step_deltas(self._ctx, self._deltas)
        return tuple(int(self._deltas[i]) for i in range(6))

    def get_gripper_mm(self) -> float:
        gs = ctypes.c_int32()
        mask = ctypes.c_uint8()
        self._lib.armothy_get_gripper_state(self._ctx, ctypes.byref(gs), ctypes.byref(mask))
        return max(0.0, min(40.0, float(gs.value) / GRIP_HALF_STEPS_PER_MM))

    def get_state(self) -> tuple[tuple[int, ...], bool, bool, bool]:
        en_g = ctypes.c_uint8()
        en_o = ctypes.c_uint8()
        fh = ctypes.c_uint8()
        self._lib.armothy_get_state(
            self._ctx, self._steps, ctypes.byref(en_g), ctypes.byref(en_o), ctypes.byref(fh)
        )
        return (tuple(int(self._steps[i]) for i in range(6)), bool(en_g.value), bool(en_o.value), bool(fh.value))

    def close(self) -> None:
        if getattr(self, "_ctx", None):
            self._lib.armothy_destroy(self._ctx)
            self._ctx = None


class BuiltinRigidBodyPlant:
    """2-DOF rigid-body dynamics for Armothy J1 (yaw) and J2 (gravity-loaded pitch)."""

    def __init__(self, init_q1_rad: float = 0.08, init_q2_rad: float = 0.08):
        self.q = [init_q1_rad, init_q2_rad]
        self.qd = [0.0, 0.0]
        self.rotor_q = [init_q1_rad, init_q2_rad]
        self.jammed = [False, False]

    def apply_step_deltas(self, *deltas: int) -> None:
        self.rotor_q[0] += deltas[0] / STEPS_PER_RAD[0]
        self.rotor_q[1] += deltas[1] / STEPS_PER_RAD[1]

    def set_gripper_mm(self, _opening_mm: float) -> None:
        pass

    def step(self, dt_s: float, en_other: bool, en_grav: bool) -> tuple[float, float]:
        if self.jammed[0]:
            self.qd[0] = 0.0
        else:
            tau1 = 0.0
            if en_other:
                tau1 = max(-2.2, min(2.2, 45.0 * (self.rotor_q[0] - self.q[0]) - 1.2 * self.qd[0]))
            qdd1 = (tau1 - 0.08 * self.qd[0]) / 0.008
            self.qd[0] += qdd1 * dt_s
            self.q[0] += self.qd[0] * dt_s
            hard1 = math.radians(185.0)
            self.q[0] = max(-hard1, min(hard1, self.q[0]))

        if self.jammed[1]:
            self.qd[1] = 0.0
        else:
            tau_grav = 0.45 * 9.81 * 0.09 * math.sin(self.q[1])
            tau2 = 0.0
            if en_grav:
                tau2 = max(-5.5, min(5.5, 90.0 * (self.rotor_q[1] - self.q[1]) - 2.4 * self.qd[1]))
            qdd2 = (tau2 + tau_grav - 0.14 * self.qd[1]) / 0.012
            self.qd[1] += qdd2 * dt_s
            self.q[1] += self.qd[1] * dt_s
            hard2 = math.radians(95.0)
            self.q[1] = max(-hard2, min(hard2, self.q[1]))

        return (self.q[0], self.q[1])


class MuJoCoPlant:
    """MuJoCo physics backend supporting 2-DOF (j1_j2), 6-DOF (ur6dof), and workbench scenes."""

    ARM_JOINTS = ("j1_yaw", "j2_pitch", "j3_pitch", "j4_pitch", "j5_yaw", "j6_roll")
    GRAV_FLAGS = (False, True, True, True, False, False)

    def __init__(
        self,
        init_q1_rad: float = 0.08,
        init_q2_rad: float = 0.08,
        viewer: bool = False,
        model_name: str = "j1_j2",
    ):
        import mujoco  # type: ignore

        self._mj = mujoco
        xml_path = MJCF_MODELS.get(model_name, MJCF_XML)
        self.model = mujoco.MjModel.from_xml_path(str(xml_path))
        self.data = mujoco.MjData(self.model)

        self._qpos_adr = []
        self._dof_adr = []
        self._act_ids = []
        for idx, jname in enumerate(self.ARM_JOINTS):
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, jname)
            if jid >= 0:
                self._qpos_adr.append(int(self.model.jnt_qposadr[jid]))
                self._dof_adr.append(int(self.model.jnt_dofadr[jid]))
                self._act_ids.append(idx)

        self.num_arm_dof = len(self._qpos_adr)
        self._grip_l_act = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "grip_l_pos")
        self._grip_r_act = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "grip_r_pos")
        self._grip_opening_mm = 40.0

        self.rotor_q = [0.0] * 6
        self.rotor_q[0] = init_q1_rad
        self.rotor_q[1] = init_q2_rad
        self.data.qpos[self._qpos_adr[0]] = init_q1_rad
        self.data.qpos[self._qpos_adr[1]] = init_q2_rad
        mujoco.mj_forward(self.model, self.data)

        self.jammed = [False] * 6
        self._saved_gain = [float(self.model.actuator_gainprm[i, 0]) for i in range(self.num_arm_dof)]
        self._saved_bias = [float(self.model.actuator_biasprm[i, 1]) for i in range(self.num_arm_dof)]
        self._viewer = None
        if viewer:
            import mujoco.viewer  # type: ignore
            self._viewer = mujoco.viewer.launch_passive(self.model, self.data)

    def apply_step_deltas(self, *deltas: int) -> None:
        for i in range(min(len(deltas), self.num_arm_dof)):
            self.rotor_q[i] += deltas[i] / STEPS_PER_RAD[i]

    def set_gripper_mm(self, opening_mm: float) -> None:
        self._grip_opening_mm = max(0.0, min(40.0, opening_mm))

    def step(self, dt_s: float, en_other: bool, en_grav: bool) -> tuple[float, float]:
        for idx in range(self.num_arm_dof):
            en = en_grav if self.GRAV_FLAGS[idx] else en_other
            self.model.actuator_gainprm[idx, 0] = self._saved_gain[idx] if en else 0.0
            self.model.actuator_biasprm[idx, 1] = self._saved_bias[idx] if en else 0.0
            self.data.ctrl[idx] = self.rotor_q[idx]

        # Map 1..40 mm opening -> 0.0195..0.000 m symmetric inward slide per jaw
        slide_m = max(0.0, min(0.0195, (40.0 - self._grip_opening_mm) * 0.0005))
        if self._grip_l_act >= 0:
            self.data.ctrl[self._grip_l_act] = slide_m
        if self._grip_r_act >= 0:
            self.data.ctrl[self._grip_r_act] = slide_m

        saved_q = [float(self.data.qpos[a]) for a in self._qpos_adr]
        steps = max(1, int(round(dt_s / self.model.opt.timestep)))
        for _ in range(steps):
            self._mj.mj_step(self.model, self.data)
            for idx in range(self.num_arm_dof):
                if self.jammed[idx]:
                    self.data.qpos[self._qpos_adr[idx]] = saved_q[idx]
                    self.data.qvel[self._dof_adr[idx]] = 0.0
        if self._viewer is not None and self._viewer.is_running():
            self._viewer.sync()
        return (float(self.data.qpos[self._qpos_adr[0]]), float(self.data.qpos[self._qpos_adr[1]]))

    def close(self) -> None:
        if self._viewer is not None:
            self._viewer.close()


class ArmothySilRunner:
    """Runs the compiled C++ firmware + physics plant behind a real POSIX PTY."""

    def __init__(
        self,
        physics: str = "auto",
        viewer: bool = False,
        model_name: str = "j1_j2",
        init_q1_deg: float = 5.0,
        init_q2_deg: float = 5.0,
        home_band_deg: float = 0.8,
        tick_hz: int = 1000,
    ):
        init_q1 = math.radians(init_q1_deg)
        init_q2 = math.radians(init_q2_deg)
        self.home_band_rad = math.radians(home_band_deg)
        self.tick_hz = tick_hz
        self.model_name = model_name

        if physics == "auto":
            try:
                import mujoco  # noqa: F401
                physics = "mujoco"
            except ImportError:
                physics = "builtin"

        self.physics_name = physics
        if physics == "mujoco":
            self.plant = MuJoCoPlant(init_q1, init_q2, viewer=viewer, model_name=model_name)
        else:
            self.plant = BuiltinRigidBodyPlant(init_q1, init_q2)

        self._enc_idx = [
            int(round(init_q1 * ENC_COUNTS_PER_RAD)),
            int(round(init_q2 * ENC_COUNTS_PER_RAD)),
        ]
        ab0 = GRAY_AB[self._enc_idx[0] & 3]
        ab1 = GRAY_AB[self._enc_idx[1] & 3]
        self.fw = NativeFirmware(
            init_ms=0,
            j1_ab=(ab0[0] << 1) | ab0[1],
            j2_ab=(ab1[0] << 1) | ab1[1],
        )

        self.master_fd, self.slave_fd = pty.openpty()
        tty.setraw(self.master_fd, termios.TCSANOW)
        tty.setraw(self.slave_fd, termios.TCSANOW)
        os.set_blocking(self.master_fd, False)
        self.pty_path = os.ttyname(self.slave_fd)

        self._rx_buf = bytearray()
        self._tx_buf = bytearray()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sim_us = 0

    def set_jam(self, axis: int, jammed: bool) -> None:
        self.plant.jammed[axis] = jammed

    def _update_encoders_from_angles(self, q0: float, q1: float, now_us: int) -> None:
        for ax, q in enumerate((q0, q1)):
            target_idx = int(round(q * ENC_COUNTS_PER_RAD))
            while self._enc_idx[ax] != target_idx:
                self._enc_idx[ax] += 1 if target_idx > self._enc_idx[ax] else -1
                a, b = GRAY_AB[self._enc_idx[ax] & 3]
                self.fw.set_encoder_pins(ax, a, b, now_us)

    def _drain_pty_rx(self, now_ms: int, now_us: int) -> None:
        while True:
            try:
                chunk = os.read(self.master_fd, 256)
                if not chunk:
                    break
                self._rx_buf.extend(chunk)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EIO):
                    break
                raise
        while b"\n" in self._rx_buf:
            raw_line, _, rest = self._rx_buf.partition(b"\n")
            self._rx_buf = bytearray(rest)
            line = raw_line.decode("ascii", errors="replace").strip()
            if line:
                self.fw.rx_line(line, now_ms, now_us)

    def _flush_pty_tx(self) -> None:
        while True:
            line = self.fw.pop_tx_line()
            if line is None:
                break
            if len(self._tx_buf) > 16384:
                self._tx_buf.clear()
            self._tx_buf.extend((line + "\n").encode("ascii"))
        while self._tx_buf:
            try:
                n = os.write(self.master_fd, self._tx_buf)
                if n <= 0:
                    break
                del self._tx_buf[:n]
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EIO):
                    break
                raise

    def step_once(self, dt_us: int) -> tuple[float, float]:
        self._sim_us += dt_us
        now_ms = self._sim_us // 1000
        self._drain_pty_rx(now_ms, self._sim_us)
        self.fw.tick(now_ms, self._sim_us)
        deltas = self.fw.consume_step_deltas()
        self.plant.apply_step_deltas(*deltas)
        self.plant.set_gripper_mm(self.fw.get_gripper_mm())
        _, en_grav, en_other, _ = self.fw.get_state()
        q0, q1 = self.plant.step(dt_us * 1e-6, en_other=en_other, en_grav=en_grav)
        self._update_encoders_from_angles(q0, q1, self._sim_us)
        self.fw.set_home_switch(0, q0 <= 0.0 and q0 >= -self.home_band_rad)
        self.fw.set_home_switch(1, q1 <= 0.0 and q1 >= -self.home_band_rad)
        self._flush_pty_tx()
        return (q0, q1)

    def start(self) -> None:
        dt_us = max(500, 1_000_000 // self.tick_hz)
        dt_s = dt_us * 1e-6

        def _loop():
            next_t = time.monotonic()
            while not self._stop.is_set():
                self.step_once(dt_us)
                next_t += dt_s
                rem = next_t - time.monotonic()
                if rem > 0:
                    time.sleep(rem)
                else:
                    next_t = time.monotonic()

        self._thread = threading.Thread(target=_loop, name="armothy-sil", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if hasattr(self.plant, "close"):
            self.plant.close()
        self.fw.close()
        for fd in (self.master_fd, self.slave_fd):
            try:
                os.close(fd)
            except OSError:
                pass


def main() -> int:
    p = argparse.ArgumentParser(description="Armothy Real C++ Firmware + Physics PTY Simulator")
    p.add_argument("--physics", choices=["auto", "mujoco", "builtin"], default="auto")
    p.add_argument("--model", choices=["j1_j2", "ur6dof", "workbench"], default="workbench")
    p.add_argument("--viewer", action="store_true", help="Launch MuJoCo 3D viewer (use mjpython on macOS)")
    p.add_argument("--init-j1-deg", type=float, default=5.0)
    p.add_argument("--init-j2-deg", type=float, default=5.0)
    args = p.parse_args()

    runner = ArmothySilRunner(
        physics=args.physics,
        viewer=args.viewer,
        model_name=args.model,
        init_q1_deg=args.init_j1_deg,
        init_q2_deg=args.init_j2_deg,
    )
    runner.start()
    print(f"Armothy SIL running ({runner.physics_name} / {runner.model_name} + compiled C++ armothy_core.hpp)")
    print(f"Serial PTY ready at: {runner.pty_path}")
    print("Connect with:")
    print(f"  ARMOTHY_PORT={runner.pty_path} ARMOTHY_AUTOCONNECT=1 uvicorn app:app --port 8080")
    print(f"  python3 Control/sim/teleop_record.py --port {runner.pty_path}")
    print("Press Ctrl+C to stop.")
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nStopping simulator...")
    finally:
        runner.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
