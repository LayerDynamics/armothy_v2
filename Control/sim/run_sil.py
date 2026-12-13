#!/usr/bin/env python3
"""True-to-device Armothy Firmware + Physics Simulator behind a real POSIX PTY.

Compiles and runs the EXACT C++17 firmware core (Control/esp32/include/armothy_core.hpp)
coupled to a real rigid-body physics plant (MuJoCo when installed, or built-in
2-DOF Lagrangian gravity/inertia dynamics) and exposes a real OS serial device
(/dev/ttysXXX on macOS, /dev/pts/X on Linux).

Supports:
  --model ur6dof     : Full 7-DOF UR Coaxial + 24BYJ-48 parallel jaw gripper (default)
  --model workbench  : Full 7-DOF UR Coaxial + workbench vials + wrist/overhead cameras
  --model j1_j2      : Legacy 2-DOF J1/J2 plant
"""
import argparse
from collections import deque
import ctypes
import errno
import math
import os
from pathlib import Path
import platform
import pty
import select
import subprocess
import sys
import termios
import threading
import time
import tty
import warnings

SIM_DIR = Path(__file__).resolve().parent
REPO_ROOT = SIM_DIR.parents[1]
sys.path.insert(0, str(REPO_ROOT / "Control" / "firmware"))
from esp32_bridge import encode_command
from pi5_gpio import PI5_HOME_PINS
from kinematics import WORKBENCH_SOURCE, workbench_frames_m

CORE_HPP = REPO_ROOT / "Control" / "esp32" / "include" / "armothy_core.hpp"
BRIDGE_CPP = SIM_DIR / "armothy_sim_bridge.cpp"
SIM_XML_DIR = REPO_ROOT / "Control" / "ros2" / "armothy_bringup" / "sim"
ARCHIVE_DIR = REPO_ROOT / "Control" / "ros2" / "armothy_bringup" / "archive"
MJCF_XML = SIM_XML_DIR / "armothy_ur_coaxial_6dof.xml"
MJCF_MODELS = {
    "j1_j2": ARCHIVE_DIR / "armothy_j1_j2.xml",
    "ur6dof": SIM_XML_DIR / "armothy_ur_coaxial_6dof.xml",
    "workbench": SIM_XML_DIR / "armothy_workbench.xml",
}

LIB_EXT = ".dylib" if platform.system() == "Darwin" else ".so"
LIB_PATH = SIM_DIR / f"libarmothy_fw{LIB_EXT}"

GRAY_AB = ((0, 0), (0, 1), (1, 1), (1, 0))

STEPS_PER_RAD = (
    19200.0 / (2.0 * math.pi),    # J1:  6:1 Base Yaw +Z
    115200.0 / (2.0 * math.pi),   # J2: 36:1 Shoulder Pitch +Y
    12800.0 / (2.0 * math.pi),    # J3:  4:1 Upper-Arm Roll +Z
    76800.0 / (2.0 * math.pi),    # J4: 24:1 Elbow Pitch +Y
    12800.0 / (2.0 * math.pi),    # J5:  4:1 Wrist 1 Pitch +Y
    12800.0 / (2.0 * math.pi),    # J6:  4:1 Wrist 2 Yaw +Z
     3200.0 / (2.0 * math.pi),    # J7:  1:1 Wrist 3 Tool Roll -Y
)
GRIP_HALF_STEPS_PER_MM = 43.24529254
# Printable optical disks (x4 quadrature): J1/J2 = 36 slots (144 CPR), J3-J7 = 24 slots (96 CPR)
ENC_COUNTS_PER_RAD = (
    144.0 / (2.0 * math.pi),
    144.0 / (2.0 * math.pi),
     96.0 / (2.0 * math.pi),
     96.0 / (2.0 * math.pi),
     96.0 / (2.0 * math.pi),
     96.0 / (2.0 * math.pi),
     96.0 / (2.0 * math.pi),
)


def _lib_matches_host_arch(lib_path: Path) -> bool:
    """Return True when the compiled shared library matches the host CPU architecture."""
    machine = platform.machine().lower()
    if platform.system() == "Darwin":
        proc = subprocess.run(["lipo", "-archs", str(lib_path)], capture_output=True, text=True)
        return proc.returncode == 0 and machine in proc.stdout.lower().split()
    proc = subprocess.run(["file", "-b", str(lib_path)], capture_output=True, text=True)
    if proc.returncode != 0:
        return False
    desc = proc.stdout.lower()
    if machine in ("x86_64", "amd64"):
        return "x86-64" in desc or "x86_64" in desc
    if machine in ("arm64", "aarch64"):
        return "aarch64" in desc or "arm64" in desc
    return machine in desc


def ensure_firmware_lib() -> Path:
    """Compile armothy_core.hpp + armothy_sim_bridge.cpp into a native shared lib."""
    needs_build = not LIB_PATH.exists()
    if not needs_build:
        lib_mtime = LIB_PATH.stat().st_mtime
        needs_build = (
            CORE_HPP.stat().st_mtime > lib_mtime
            or BRIDGE_CPP.stat().st_mtime > lib_mtime
            or not _lib_matches_host_arch(LIB_PATH)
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
        self._lib.armothy_rx_bytes.argtypes = [c_void_p, c_char_p, ctypes.c_size_t, c_uint32, c_uint32]
        self._lib.armothy_tx_full.argtypes = [c_void_p]
        self._lib.armothy_tx_full.restype = ctypes.c_bool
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

    def rx_line(self, line: str, now_ms: int, now_us: int) -> None:
        self.rx_bytes(encode_command(line), now_ms, now_us)

    def rx_bytes(self, data: bytes, now_ms: int, now_us: int) -> None:
        self._lib.armothy_rx_bytes(self._ctx, data, len(data), now_ms, now_us)

    def tx_full(self) -> bool:
        return self._lib.armothy_tx_full(self._ctx)

    def pop_tx_line(self) -> str | None:
        buf = ctypes.create_string_buffer(1024)
        n = self._lib.armothy_pop_tx_line(self._ctx, buf, len(buf))
        if n <= 0:
            return None
        return buf.value.decode("ascii", errors="replace")

    def set_encoder_pins(self, axis: int, a: int, b: int, now_us: int) -> None:
        self._lib.armothy_set_encoder_pins(self._ctx, axis, a, b, now_us)

    def set_home_switch(self, axis: int, asserted: bool) -> None:
        self._lib.armothy_set_home_switch(self._ctx, axis, 1 if asserted else 0)

    def tick(self, now_ms: int, now_us: int) -> None:
        self._lib.armothy_tick(self._ctx, now_ms, now_us)

    def consume_step_deltas(self) -> tuple[int, ...]:
        deltas = (ctypes.c_int32 * 7)()
        self._lib.armothy_consume_step_deltas(self._ctx, deltas)
        return tuple(deltas)

    def get_gripper_mm(self) -> float:
        gs = ctypes.c_int32()
        mask = ctypes.c_uint8()
        self._lib.armothy_get_gripper_state(self._ctx, ctypes.byref(gs), ctypes.byref(mask))
        return max(0.0, min(40.0, float(gs.value) / GRIP_HALF_STEPS_PER_MM))

    def get_state(self) -> tuple[tuple[int, ...], bool, bool, bool]:
        en_g = ctypes.c_uint8()
        en_o = ctypes.c_uint8()
        fh = ctypes.c_uint8()
        steps = (ctypes.c_int32 * 7)()
        self._lib.armothy_get_state(
            self._ctx, steps, ctypes.byref(en_g), ctypes.byref(en_o), ctypes.byref(fh)
        )
        return (tuple(steps), bool(en_g.value), bool(en_o.value), bool(fh.value))

    def close(self) -> None:
        if getattr(self, "_ctx", None):
            self._lib.armothy_destroy(self._ctx)
            self._ctx = None


class BuiltinRigidBodyPlant:
    """2-DOF rigid-body dynamics for Armothy J1 (yaw) and J2 (gravity-loaded pitch)."""

    def __init__(self, init_q1_rad: float = 0.0, init_q2_rad: float = 0.0):
        self.q = [init_q1_rad, init_q2_rad]
        self.qd = [0.0, 0.0]
        self.rotor_q = [init_q1_rad, init_q2_rad]
        self.jammed = [False, False]
        self._prev_enabled = [False, False]

    def apply_step_deltas(self, *deltas: int) -> None:
        self.rotor_q[0] += deltas[0] / STEPS_PER_RAD[0]
        self.rotor_q[1] += deltas[1] / STEPS_PER_RAD[1]

    def set_gripper_mm(self, _opening_mm: float) -> None:
        pass

    def step(self, dt_s: float, en_other: bool, en_grav: bool) -> tuple[tuple[float, ...], tuple[float, float]]:
        # Match stepper energization: lock rotor electrical target to current physical angle on enable rising edge.
        if en_other and not self._prev_enabled[0]:
            self.rotor_q[0] = self.q[0]
        if en_grav and not self._prev_enabled[1]:
            self.rotor_q[1] = self.q[1]
        self._prev_enabled[0] = en_other
        self._prev_enabled[1] = en_grav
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

        return ((self.q[0], self.q[1], 0.0, 0.0, 0.0, 0.0, 0.0), (0.0, 0.0))


class MuJoCoPlant:
    """MuJoCo physics backend supporting 2-DOF and seven-axis arm/workbench scenes."""

    ARM_JOINTS = ("j1_yaw", "j2_pitch", "j3_roll", "j4_pitch", "j5_pitch", "j6_yaw", "j7_roll")
    GRAV_FLAGS = (False, True, False, True, True, False, False)
    # Passive unpowered stepper detent + planetary gearbox static drag (N*m) for J1-J7.
    # Applied only while a joint driver is disabled so energized position actuators
    # keep zero Coulomb deadband droop during precision manipulation.
    UNPOWERED_DETENT_NM = (0.06, 0.18, 0.04, 0.14, 0.05, 0.04, 0.018)

    def __init__(
        self,
        init_q1_rad: float = 0.0,
        init_q2_rad: float = 0.0,
        viewer: bool = False,
        model_name: str = "ur6dof",
        *,
        oblique_oh3: bool | None = None,
        rgb_oh4: bool | None = None,
        h4_geometry: bool | None = None,
        shape_target: str | None = None,
        neighbor_shape: str | None = None,
        box_mm=None,
    ):
        import mujoco  # type: ignore

        self._mj = mujoco
        if model_name not in MJCF_MODELS:
            raise ValueError("Unknown MuJoCo geometry")
        self.model_name = model_name
        # Ordinary workbench/teleop launches use the current sensor assembly.
        # Historical optical replays pass their three switches explicitly.
        current_sensors = model_name == 'workbench' and all(
            value is None for value in (oblique_oh3, rgb_oh4, h4_geometry))
        oblique_oh3 = current_sensors if oblique_oh3 is None else oblique_oh3
        rgb_oh4 = current_sensors if rgb_oh4 is None else rgb_oh4
        h4_geometry = current_sensors if h4_geometry is None else h4_geometry
        self.h4_geometry = h4_geometry
        self.sensor_physics = {
            'geometry': 'current H4/OH4' if h4_geometry and rgb_oh4 else 'historical or mixed optical profile',
            'mass_properties_qualified': False,
            'sensor_contacts_enabled': False,
            'scope': 'sensor geometry supports rendering and ray queries; payload/contact dynamics are unqualified',
        }
        xml_path = MJCF_MODELS[model_name]
        if model_name == "workbench":
            import json
            manifest = SIM_XML_DIR.parent / "meshes/fusion_fork_v22/manifest.json"
            source = json.loads(manifest.read_text())
            if (source["lineage"] != "urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA"
                    or source["version"] != 22 or source["units"] != "mm"
                    or source["source_state"] != WORKBENCH_SOURCE):
                raise ValueError("Unexpected workbench geometry revision")
            self.source_state = source["source_state"]
        self.rgb_oh4 = rgb_oh4
        if h4_geometry and not oblique_oh3:
            raise ValueError('Current H4 geometry requires the wrist mounting profile')
        if box_mm is not None and (not shape_target or len(box_mm) not in (2, 3) or
                                   not all(18 <= v <= 38 for v in box_mm[:2]) or
                                   (len(box_mm) == 3 and not 35 <= box_mm[2] <= 65)):
            raise ValueError("Box dimensions outside simulation fixture")
        if neighbor_shape is not None and (not shape_target or neighbor_shape == shape_target or
                                           neighbor_shape not in ('box','cylinder','hexagon')):
            raise ValueError('Use two different fixture shapes')
        if shape_target is not None and (not rgb_oh4 or shape_target not in ('box','cylinder','hexagon','triangle')):
            raise ValueError('Shape trials require the OH4 workbench and a known shape')
        if rgb_oh4 and not oblique_oh3:
            raise ValueError("OH4 uses the oblique overhead mounting fixture")
        if oblique_oh3:
            if model_name != "workbench":
                raise ValueError("OH3 mounting trial requires the workbench")
            spec = mujoco.MjSpec.from_file(str(xml_path))
            if shape_target:
                # Compile fresh collision bounds, mass properties and optical geometry.
                for name in ('red', 'green'):
                    geom = spec.geom('vial_'+name+'_geom')
                    geom.material = 'block_red'
                    kind = shape_target if name == 'red' else (
                        neighbor_shape or ('box' if shape_target == 'cylinder' else 'cylinder'))
                    if kind in ('hexagon', 'triangle'):
                        # Single convex solid, 28 mm across flats. Both
                        # optical rays and contact generation use this mesh.
                        step = 60 if kind == 'hexagon' else 120
                        angles = [math.radians(a) for a in range(step//2, 360, step)]
                        r = .014 / math.cos(math.pi/6) if kind == 'hexagon' else .018
                        vertices = [v for z in (-.025, .025) for a in angles
                                    for v in (r*math.cos(a), r*math.sin(a), z)]
                        mesh_name = 'hex_prism' if kind == 'hexagon' else 'triangular_prism'
                        spec.add_mesh(name=mesh_name, uservert=vertices)
                        geom.type = mujoco.mjtGeom.mjGEOM_MESH
                        geom.meshname = mesh_name
                    elif kind == 'box':
                        geom.type = mujoco.mjtGeom.mjGEOM_BOX
                        width, depth = (26., 32.) if box_mm is None else box_mm[:2]
                        height = box_mm[2] if box_mm is not None and len(box_mm) == 3 else 50.
                        geom.size = [width/2000, depth/2000, height/2000]
                        spec.body('vial_'+name).pos[2] = height/2000
                    else:
                        geom.size = [.012, .025, 0.]
            # The two optical centers and both mesh origins lie on the same
            # X axis. Pitch the whole assembly about it before compilation.
            for part in (spec.geom("Overhead_pcb"), spec.geom("Overhead_assembly"),
                         spec.camera("overhead_cam"), spec.camera("overhead_right_cam")):
                if not (math.isclose(part.pos[1], -.22) and math.isclose(part.pos[2], .98)):
                    raise ValueError("OH3 base mounting datum changed")
                part.pos[1] = -.56
                part.alt.type = mujoco.mjtOrientation.mjORIENTATION_QUAT
                part.quat[:] = [math.cos(math.radians(10)), math.sin(math.radians(10)), 0, 0]
            if rgb_oh4:
                from pcb_geometry import verify_current
                verify_current('OH4')
                for suffix in ("assembly", "pcb"):
                    spec.mesh("Overhead_"+suffix).file = str(
                        SIM_XML_DIR.parent / "meshes" / "vision" / ("OH4_"+suffix+".stl"))
                    spec.mesh("Overhead_"+suffix).scale = [.001, .001, .001]
                # OH4 STEP is rotated 180 degrees about X to face the table.
                # U12 array center (136,68.3) vs stereo midpoint (136,92.3).
                theta = math.radians(20)
                spec.worldbody.add_camera(name="oh4_rgb",
                    pos=[0, -.56-.024*math.cos(theta), .98-.024*math.sin(theta)],
                    quat=[math.cos(theta/2),math.sin(theta/2),0,0],
                    fovy=52.)  # provisional lens, equal pupil heights
            if h4_geometry:
                from pcb_geometry import install_h4
                install_h4(spec)
            self.model = spec.compile()
        else:
            self.model = mujoco.MjModel.from_xml_path(str(xml_path))
        self.oblique_oh3 = oblique_oh3
        self.data = mujoco.MjData(self.model)
        self._pending_time_s = 0.0

        self._qpos_adr = []
        self._dof_adr = []
        for jname in self.ARM_JOINTS:
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, jname)
            if jid >= 0:
                self._qpos_adr.append(int(self.model.jnt_qposadr[jid]))
                self._dof_adr.append(int(self.model.jnt_dofadr[jid]))

        self.num_arm_dof = len(self._qpos_adr)
        self._grip_l_act = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "grip_l_pos")
        self._grip_l_jnt = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "grip_left")
        self._grip_r_jnt = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "grip_right")
        self._grip_l_qadr = int(self.model.jnt_qposadr[self._grip_l_jnt]) if self._grip_l_jnt >= 0 else -1
        self._grip_r_qadr = int(self.model.jnt_qposadr[self._grip_r_jnt]) if self._grip_r_jnt >= 0 else -1
        self._grip_opening_mm = 40.0

        self._sensor_slices: dict[str, tuple[int, int]] = {}
        for sid in range(self.model.nsensor):
            sname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_SENSOR, sid)
            if sname:
                adr = int(self.model.sensor_adr[sid])
                dim = int(self.model.sensor_dim[sid])
                self._sensor_slices[sname] = (adr, adr + dim)

        home_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, "home")
        if home_id >= 0:
            if shape_target and self.model.nq > 9:
                self.model.key_qpos[home_id, 9:] = self.model.qpos0[9:]
            mujoco.mj_resetDataKeyframe(self.model, self.data, home_id)
        self.rotor_q = [0.0] * 7
        for idx in range(self.num_arm_dof):
            self.rotor_q[idx] = float(self.data.qpos[self._qpos_adr[idx]])
        if init_q1_rad != 0.0:
            self.rotor_q[0] = init_q1_rad
            self.data.qpos[self._qpos_adr[0]] = init_q1_rad
        if init_q2_rad != 0.0:
            self.rotor_q[1] = init_q2_rad
            self.data.qpos[self._qpos_adr[1]] = init_q2_rad
        for idx in range(self.num_arm_dof):
            self.data.ctrl[idx] = self.rotor_q[idx]
        if self._grip_l_act >= 0:
            self.data.ctrl[self._grip_l_act] = (40.0 - self._grip_opening_mm) * 0.0005
        mujoco.mj_forward(self.model, self.data)
        self.last_sensors: dict[str, object] = self.read_sensors()

        self.jammed = [False] * 7
        self._prev_enabled = [False] * self.num_arm_dof
        self._saved_gain = [float(self.model.actuator_gainprm[i, 0]) for i in range(self.num_arm_dof)]
        self._saved_bias = [float(self.model.actuator_biasprm[i, 1]) for i in range(self.num_arm_dof)]
        self._saved_damping = [float(self.model.actuator_biasprm[i, 2]) for i in range(self.num_arm_dof)]
        self._saved_frictionloss = [
            float(self.model.dof_frictionloss[self._dof_adr[i]]) for i in range(self.num_arm_dof)
        ]
        self._viewer = None
        if viewer:
            import mujoco.viewer  # type: ignore
            self._viewer = mujoco.viewer.launch_passive(self.model, self.data)

    def set_preview_feedback(self, state) -> None:
        """Position a separate kinematic preview from seven degrees and jaw gap in mm."""
        if (self.num_arm_dof != 7 or min(self._grip_l_qadr, self._grip_r_qadr) < 0
                or state is None or len(state) != 8 or not all(map(math.isfinite, state))
                or not 0 <= state[7] <= 40):
            raise ValueError("Camera preview needs seven finite joint angles and a 0–40 mm gap")
        self.data.qpos[self._qpos_adr] = [math.radians(q) for q in state[:7]]
        self.data.qpos[[self._grip_l_qadr, self._grip_r_qadr]] = (40-state[7])/2000
        self._mj.mj_forward(self.model, self.data)

    def read_sensors(self) -> dict[str, object]:
        """Read joint positions, velocities, gripper positions, TCP, and IMUs from data.sensordata."""
        sd = self.data.sensordata
        out: dict[str, object] = {}
        q_list = []
        qd_list = []
        for idx in range(7):
            q_sl = self._sensor_slices.get(f"j{idx + 1}_q")
            if q_sl is not None:
                q_list.append(float(sd[q_sl[0]]))
            elif idx < self.num_arm_dof:
                q_list.append(float(self.data.qpos[self._qpos_adr[idx]]))
            else:
                q_list.append(0.0)

            qd_sl = self._sensor_slices.get(f"j{idx + 1}_qd")
            if qd_sl is not None:
                qd_list.append(float(sd[qd_sl[0]]))
            elif idx < self.num_arm_dof:
                qd_list.append(float(self.data.qvel[self._dof_adr[idx]]))
            else:
                qd_list.append(0.0)

        out["q"] = tuple(q_list)
        out["qd"] = tuple(qd_list)
        if self.model_name == "workbench":
            frames = workbench_frames_m(q_list, source_state=self.source_state)
            out["fusion_source_state"] = self.source_state
            out["controller_wrist_m"] = frames[-2]
            out["controller_tcp_m"] = frames[-1]

        gl_sl = self._sensor_slices.get("grip_l_q")
        gr_sl = self._sensor_slices.get("grip_r_q")
        gl = float(sd[gl_sl[0]]) if gl_sl is not None else (float(self.data.qpos[self._grip_l_qadr]) if self._grip_l_qadr >= 0 else 0.0)
        gr = float(sd[gr_sl[0]]) if gr_sl is not None else (float(self.data.qpos[self._grip_r_qadr]) if self._grip_r_qadr >= 0 else 0.0)
        out["grip_jaws_m"] = (gl, gr)
        out["grip_opening_mm"] = max(0.0, min(40.0, 40.0 - (gl + gr) * 1000.0))
        counts = tuple(round(q * scale) for q, scale in zip(q_list, ENC_COUNTS_PER_RAD))
        out["encoder_counts"] = counts
        out["encoder_ab"] = tuple(GRAY_AB[n & 3] for n in counts)
        out["home_switches"] = tuple(-math.radians(0.8) <= q <= 0 for q in q_list)
        out["gripper_home"] = out["grip_opening_mm"] <= 0.5
        out["actuator_effort"] = tuple(self.data.actuator_force)
        out["actuator_target"] = tuple(self.data.ctrl)
        if "gripper_home" in self._sensor_slices:
            for j, ab in enumerate(out["encoder_ab"], 1):
                self.data.sensor(f"j{j}_encoder_ab").data[:] = ab
                self.data.sensor(f"j{j}_home").data[:] = out["home_switches"][j-1]
            self.data.sensor("gripper_home").data[:] = out["gripper_home"]

        for sname in ("tcp_pos", "imu_base_accel", "imu_upper_arm_accel",
                      "trial_wrist_accel", "trial_wrist_gyro"):
            sl = self._sensor_slices.get(sname)
            if sl is not None:
                sample = sd[sl[0]:sl[1]]
                if sname != "tcp_pos":
                    # MuJoCo reports specific force along the mounted sensor axes.
                    # Retain those values, then rotate only the fixed mounting
                    # transform so J2 motion remains observable in the link frame.
                    out[sname + "_sensor"] = tuple(map(float, sample))
                    site = int(self.model.sensor(sname).objid[0])
                    link = sample.copy()
                    self._mj.mju_rotVecQuat(link, sample, self.model.site_quat[site])
                    sample = link
                out[sname] = tuple(map(float, sample))
        return out

    def apply_step_deltas(self, *deltas: int) -> None:
        for i in range(min(len(deltas), self.num_arm_dof)):
            self.rotor_q[i] += deltas[i] / STEPS_PER_RAD[i]

    def set_gripper_mm(self, opening_mm: float) -> None:
        self._grip_opening_mm = max(0.0, min(40.0, opening_mm))

    def step(self, dt_s: float, en_other: bool, en_grav: bool) -> tuple[tuple[float, ...], tuple[float, float]]:
        for idx in range(self.num_arm_dof):
            en = en_grav if self.GRAV_FLAGS[idx] else en_other
            if en and not self._prev_enabled[idx]:
                self.rotor_q[idx] = float(self.data.qpos[self._qpos_adr[idx]])
            self._prev_enabled[idx] = en
            self.model.actuator_gainprm[idx, 0] = self._saved_gain[idx] if en else 0.0
            self.model.actuator_biasprm[idx, 1] = self._saved_bias[idx] if en else 0.0
            self.model.actuator_biasprm[idx, 2] = self._saved_damping[idx] if en else 0.0
            detent = self.UNPOWERED_DETENT_NM[idx] if idx < len(self.UNPOWERED_DETENT_NM) else 0.0
            self.model.dof_frictionloss[self._dof_adr[idx]] = (
                self._saved_frictionloss[idx] if en else max(self._saved_frictionloss[idx], detent)
            )
            self.data.ctrl[idx] = self.rotor_q[idx]

        # Each jaw moves half the change in the 0–40 mm opening; equality couples grip_right.
        slide_m = (40.0 - self._grip_opening_mm) * 0.0005
        if self._grip_l_act >= 0:
            self.data.ctrl[self._grip_l_act] = slide_m

        saved_q = [float(self.data.qpos[a]) for a in self._qpos_adr]
        # Integrate whole model timesteps and carry fractional time into the next call.
        timestep = self.model.opt.timestep
        self._pending_time_s += dt_s
        steps = int((self._pending_time_s + 1e-12) / timestep)
        self._pending_time_s -= steps * timestep
        for _ in range(steps):
            self._mj.mj_step(self.model, self.data)
            for idx in range(self.num_arm_dof):
                if self.jammed[idx]:
                    self.data.qpos[self._qpos_adr[idx]] = saved_q[idx]
                    self.data.qvel[self._dof_adr[idx]] = 0.0
        if self._viewer is not None and self._viewer.is_running():
            self._viewer.sync()
        if steps:
            self._mj.mj_forward(self.model, self.data)
        self.last_sensors = self.read_sensors()
        return (self.last_sensors["q"], self.last_sensors["grip_jaws_m"])  # type: ignore[return-value]

    def close(self) -> None:
        if self._viewer is not None:
            self._viewer.close()


class _SilFdTransport:
    """LineTransport backed by a POSIX PTY file descriptor."""

    def __init__(self, fd: int, timeout_s: float = 0.1):
        self._fd = fd
        self._timeout_s = timeout_s
        self._buf = bytearray()
        self._lock = threading.Lock()

    def write_line(self, line: str) -> None:
        os.write(self._fd, encode_command(line))

    def read_line(self) -> str | None:
        with self._lock:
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

    def read_pending_lines(self) -> list[str]:
        with self._lock:
            while True:
                try:
                    chunk = os.read(self._fd, 512)
                except OSError as exc:
                    if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                        break
                    raise
                if not chunk:
                    break
                self._buf.extend(chunk)
            lines: list[str] = []
            while b"\n" in self._buf:
                raw, _, rest = self._buf.partition(b"\n")
                self._buf = bytearray(rest)
                text = raw.decode("ascii", errors="replace").strip()
                if text:
                    lines.append(text)
            return lines

    def close(self) -> None:
        if self._fd >= 0:
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = -1


class InProcessSilTransport:
    """In-process LineTransport for environments where POSIX PTYs are unavailable or disabled."""

    def __init__(self, runner: "ArmothySilRunner", timeout_s: float = 0.1):
        self._runner = runner
        self._timeout_s = timeout_s
        self._buf = bytearray()

    def write_line(self, line: str) -> None:
        self._runner.write_raw(encode_command(line))

    def read_line(self) -> str | None:
        deadline = time.monotonic() + self._timeout_s
        while True:
            if b"\n" in self._buf:
                raw, _, rest = self._buf.partition(b"\n")
                self._buf = bytearray(rest)
                return raw.decode("ascii", errors="replace").strip()
            with self._runner._inproc_cv:
                if self._runner._inproc_tx:
                    self._buf.extend(self._runner._inproc_tx)
                    self._runner._inproc_tx.clear()
                    continue
                rem = deadline - time.monotonic()
                if rem <= 0:
                    return None
                self._runner._inproc_cv.wait(timeout=rem)

    def read_pending_lines(self) -> list[str]:
        with self._runner._inproc_cv:
            if self._runner._inproc_tx:
                self._buf.extend(self._runner._inproc_tx)
                self._runner._inproc_tx.clear()
        lines: list[str] = []
        while b"\n" in self._buf:
            raw, _, rest = self._buf.partition(b"\n")
            self._buf = bytearray(rest)
            text = raw.decode("ascii", errors="replace").strip()
            if text:
                lines.append(text)
        return lines

    def close(self) -> None:
        pass


class ArmothySilRunner:
    """Runs the compiled C++ firmware + physics plant behind a real POSIX PTY (or in-process)."""

    _INPROC_TX_CAP = 4096

    def __init__(
        self,
        physics: str = "auto",
        viewer: bool = False,
        model_name: str = "ur6dof",
        init_q1_deg: float = 0.0,
        init_q2_deg: float = 0.0,
        home_band_deg: float = 0.8,
        tick_hz: int = 1000,
        use_pty: bool | None = None,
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
            if model_name != "j1_j2":
                warnings.warn(
                    f"BuiltinRigidBodyPlant only models 2-DOF (J1/J2); ignoring 7-DOF kinematics for model_name={model_name!r}",
                    RuntimeWarning,
                    stacklevel=2,
                )
            self.plant = BuiltinRigidBodyPlant(init_q1, init_q2)

        self._enc_idx = [0] * 7
        self._enc_idx[0] = int(round(init_q1 * ENC_COUNTS_PER_RAD[0]))
        self._enc_idx[1] = int(round(init_q2 * ENC_COUNTS_PER_RAD[1]))
        self.encoder_ab: list[tuple[int, int]] = [GRAY_AB[idx & 3] for idx in self._enc_idx]
        self.q: list[float] = [init_q1, init_q2, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.grip_jaws_m: tuple[float, float] = (0.0, 0.0)
        self.home_switches: list[bool] = [False] * 7
        self.gripper_home_switch: bool = False
        self._pi5_ctrl = None

        ab0 = self.encoder_ab[0]
        ab1 = self.encoder_ab[1]
        self.fw = NativeFirmware(
            init_ms=0,
            j1_ab=(ab0[0] << 1) | ab0[1],
            j2_ab=(ab1[0] << 1) | ab1[1],
        )

        self._inproc_rx = bytearray()
        self._inproc_tx = bytearray()
        self._inproc_cv = threading.Condition()
        self.master_fd = -1
        self.slave_fd = -1
        self.pty_path: str | None = None
        if use_pty is not False:
            try:
                self.master_fd, self.slave_fd = pty.openpty()
                tty.setraw(self.master_fd, termios.TCSANOW)
                tty.setraw(self.slave_fd, termios.TCSANOW)
                os.set_blocking(self.master_fd, False)
                try:
                    self.pty_path = os.ttyname(self.slave_fd)
                except OSError:
                    # Sandboxed macOS shells may block os.ttyname() with Errno 34 even when the PTY fds work.
                    self.pty_path = None
            except OSError:
                if use_pty is True:
                    raise
                for fd in (self.master_fd, self.slave_fd):
                    if fd >= 0:
                        try:
                            os.close(fd)
                        except OSError:
                            pass
                self.master_fd = -1
                self.slave_fd = -1
                self.pty_path = None

        self._tx_buf = bytearray()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sim_us = 0

    def open_transport(self, timeout_s: float = 0.1):
        """Return a LineTransport connected to the PTY (path or slave_fd) or in-process queue."""
        if self.pty_path is not None:
            fd = os.open(self.pty_path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            return _SilFdTransport(fd, timeout_s=timeout_s)
        if self.slave_fd >= 0:
            fd = os.dup(self.slave_fd)
            os.set_blocking(fd, False)
            return _SilFdTransport(fd, timeout_s=timeout_s)
        return InProcessSilTransport(self, timeout_s=timeout_s)

    def write_raw(self, data: bytes) -> None:
        """Write raw bytes to the firmware RX side (PTY slave or in-process buffer)."""
        if self.slave_fd >= 0:
            os.write(self.slave_fd, data)
        else:
            with self._inproc_cv:
                self._inproc_rx.extend(data)

    def attach_pi5_gpio(self, pi5_ctrl) -> None:
        """Attach a Pi5GpioController to receive simulated J3-J7 encoders and J1-J7/Gripper home switches."""
        self._pi5_ctrl = pi5_ctrl

    def get_joint_angles(self) -> tuple[float, ...]:
        return tuple(self.q)

    def get_joint_velocities(self) -> tuple[float, ...]:
        if hasattr(self.plant, "last_sensors") and "qd" in self.plant.last_sensors:
            return tuple(self.plant.last_sensors["qd"])  # type: ignore[arg-type]
        if hasattr(self.plant, "qd"):
            qd = list(self.plant.qd)
            return tuple(qd + [0.0] * (7 - len(qd)))
        return (0.0,) * 7

    def get_gripper_jaws_m(self) -> tuple[float, float]:
        return self.grip_jaws_m

    def get_encoder_counts(self) -> tuple[int, ...]:
        return tuple(self._enc_idx)

    def get_encoder_ab(self, axis: int) -> tuple[int, int]:
        return self.encoder_ab[axis]

    def get_home_switches(self) -> tuple[bool, ...]:
        return tuple(self.home_switches)

    def get_imu_accel(self) -> dict[str, tuple[float, float, float]]:
        """Return available link-frame samples in m/s². Missing sensors have no entry."""
        samples = getattr(self.plant, "last_sensors", {})
        return {part: samples[key] for part in ("base", "upper_arm")
                if (key := f"imu_{part}_accel") in samples}

    def set_jam(self, axis: int, jammed: bool) -> None:
        self.plant.jammed[axis] = jammed

    def _update_encoders_from_angles(self, q_all: tuple[float, ...], now_us: int) -> None:
        for ax, q in enumerate(q_all[:7]):
            target_idx = int(round(q * ENC_COUNTS_PER_RAD[ax]))
            while self._enc_idx[ax] != target_idx:
                self._enc_idx[ax] += 1 if target_idx > self._enc_idx[ax] else -1
                a, b = GRAY_AB[self._enc_idx[ax] & 3]
                self.encoder_ab[ax] = (a, b)
                if ax < 2:
                    self.fw.set_encoder_pins(ax, a, b, now_us)
                elif self._pi5_ctrl is not None:
                    self._pi5_ctrl.feed_encoder_ab(f"J{ax + 1}", a, b, timestamp_ns=now_us * 1000)

    def _drain_pty_rx(self, now_ms: int, now_us: int) -> None:
        if self.fw.tx_full():
            return
        if self.master_fd < 0:
            with self._inproc_cv:
                if not self._inproc_rx:
                    return
                chunk = bytes(self._inproc_rx[:256])
                del self._inproc_rx[:256]
            self.fw.rx_bytes(chunk, now_ms, now_us)
            return
        try:
            chunk = os.read(self.master_fd, 256)
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EIO):
                return
            raise
        self.fw.rx_bytes(chunk, now_ms, now_us)

    def _flush_pty_tx(self) -> None:
        while True:
            if not self._tx_buf:
                line = self.fw.pop_tx_line()
                if line is None:
                    break
                self._tx_buf.extend((line + "\r\n").encode("ascii"))
            if self.master_fd < 0:
                with self._inproc_cv:
                    space = self._INPROC_TX_CAP - len(self._inproc_tx)
                    if space <= 0:
                        break
                    chunk = self._tx_buf[:space]
                    self._inproc_tx.extend(chunk)
                    del self._tx_buf[:len(chunk)]
                    self._inproc_cv.notify_all()
                continue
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
        if dt_us <= 0:
            raise ValueError("dt_us must be positive")
        end_us = self._sim_us + dt_us
        while self._sim_us < end_us:
            self._drain_pty_rx(self._sim_us // 1000, self._sim_us)
            # Sample the plant at least once per millisecond even for batched callers.
            boundary = min(end_us, (self._sim_us // 1000 + 1) * 1000)
            for tick_us in range((self._sim_us // 100 + 1) * 100, boundary + 1, 100):
                self.fw.tick(tick_us // 1000, tick_us)
            elapsed_us = boundary - self._sim_us
            self._sim_us = boundary
            q0, q1 = self._step_plant(elapsed_us)
            self._flush_pty_tx()
        return q0, q1

    def _step_plant(self, dt_us: int) -> tuple[float, float]:
        deltas = self.fw.consume_step_deltas()
        self.plant.apply_step_deltas(*deltas)
        self.plant.set_gripper_mm(self.fw.get_gripper_mm())
        _, en_grav, en_other, _ = self.fw.get_state()
        q_all, grip_jaws = self.plant.step(dt_us * 1e-6, en_other=en_other, en_grav=en_grav)
        self.q = list(q_all)
        self.grip_jaws_m = grip_jaws
        self._update_encoders_from_angles(q_all, self._sim_us)
        for ax, q in enumerate(q_all[:7]):
            asserted = (-self.home_band_rad <= q <= 0.0)
            self.home_switches[ax] = asserted
            self.fw.set_home_switch(ax, asserted)
            if self._pi5_ctrl is not None:
                backend = getattr(self._pi5_ctrl, "backend", None)
                if backend is not None and hasattr(backend, "inject_input"):
                    pin = PI5_HOME_PINS.get(f"J{ax + 1}")
                    if pin is not None:
                        backend.inject_input(pin, 0 if asserted else 1)
        grip_mm = max(0.0, min(40.0, 40.0 - (grip_jaws[0] + grip_jaws[1]) * 1000.0))
        self.gripper_home_switch = grip_mm <= 0.5
        if self._pi5_ctrl is not None:
            backend = getattr(self._pi5_ctrl, "backend", None)
            if backend is not None and hasattr(backend, "inject_input"):
                gpin = PI5_HOME_PINS.get("Gripper")
                if gpin is not None:
                    backend.inject_input(gpin, 0 if self.gripper_home_switch else 1)
        return (q_all[0], q_all[1])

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
            if fd >= 0:
                try:
                    os.close(fd)
                except OSError:
                    pass


def main() -> int:
    p = argparse.ArgumentParser(description="Armothy Real C++ Firmware + Physics PTY Simulator")
    p.add_argument("--physics", choices=["auto", "mujoco", "builtin"], default="auto")
    p.add_argument("--model", choices=["j1_j2", "ur6dof", "workbench"], default="workbench")
    p.add_argument("--viewer", action="store_true", help="Launch MuJoCo 3D viewer (use mjpython on macOS)")
    p.add_argument("--init-j1-deg", type=float, default=0.0)
    p.add_argument("--init-j2-deg", type=float, default=0.0)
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
    if hasattr(runner.plant, 'sensor_physics'):
        print('Sensor physics: ' + runner.plant.sensor_physics['scope'])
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
