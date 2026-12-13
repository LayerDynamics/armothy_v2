#!/usr/bin/env python3
"""Cross-stack spec drift checker for Armothy.

Structurally parses and cross-checks:
  1. J1-J6 gear ratios, gravity flags, and soft limits across C++ firmware
     (armothy_core.hpp), Python (joints.py), ROS 2 URDF, and both MuJoCo MJCFs.
  2. Signed joint axes, XYZ offsets and non-zero FK frames/orientations across
     Python, URDF, actual compiled MuJoCo models and React transform declarations.
     The compact controller drives ur6dof, URDF and React. The workbench
     controller must independently agree with the v22 export and compiled MJCF.
  3. Carrier PCB (armothy_carrier.kicad_pcb) net-to-pin mappings for ESP32
     (U1A/U1B), A4988 sockets (A1-A6), and Pi 5 40-pin header (J5) against
     armothy_core.hpp and pi5_gpio.py, including E-stop, I2C, rails and straps.
  4. Gripper runtime gearbox calibration, stroke, jaw coupling and coil timeout.
"""
from __future__ import annotations

import argparse
import ast
import importlib.util
import json
import math
import operator
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

REPO_ROOT = Path(__file__).resolve().parents[1]

# Expected locked 7-DOF specs (source of truth from AGENTS.md)
EXPECTED_GEAR_RATIOS: dict[str, float] = {
    "J1": 6.0,
    "J2": 36.0,
    "J3": 4.0,
    "J4": 24.0,
    "J5": 4.0,
    "J6": 4.0,
    "J7": 1.0,
}

EXPECTED_ENCODER_SLOTS: dict[str, int] = {
    "J1": 36,
    "J2": 36,
    "J3": 24,
    "J4": 24,
    "J5": 24,
    "J6": 24,
    "J7": 24,
}

EXPECTED_LIMITS_DEG: dict[str, tuple[float, float]] = {
    "J1": (-180.0, 180.0),
    "J2": (-90.0, 90.0),
    "J3": (-180.0, 180.0),
    "J4": (-135.0, 135.0),
    "J5": (-110.0, 110.0),
    "J6": (-180.0, 180.0),
    "J7": (-180.0, 180.0),
}

EXPECTED_GRAVITY_LOADED: dict[str, bool] = {
    "J1": False,
    "J2": True,
    "J3": False,
    "J4": True,
    "J5": True,
    "J6": False,
    "J7": False,
}

# Expected cumulative zero-pose world Z heights above workbench (meters)
EXPECTED_WORLD_Z_M: dict[str, float] = {
    "J1": 0.148,
    "J2": 0.216,
    "J3": 0.2985,
    "J4": 0.381,
    "J5": 0.516,
    "J6": 0.659,
    "J7": 0.702,
    "TCP": 0.702,
}

WORKBENCH_WORLD_Z_M = dict(EXPECTED_WORLD_Z_M, J1=.159, J3=.32675)

JOINT_XML_NAMES: dict[str, str] = {
    "J1": "j1_yaw",
    "J2": "j2_pitch",
    "J3": "j3_roll",
    "J4": "j4_pitch",
    "J5": "j5_pitch",
    "J6": "j6_yaw",
    "J7": "j7_roll",
}

# Standard 38-pin ESP32 DevKitC header mapping: (footprint_ref, pin_str) -> ESP32 GPIO
ESP32_38PIN_TO_GPIO: dict[tuple[str, str], int] = {
    # U1A: Left header (pins 1..19, USB at top)
    ("U1A", "3"): 36,
    ("U1A", "4"): 39,
    ("U1A", "5"): 34,
    ("U1A", "6"): 35,
    ("U1A", "7"): 32,
    ("U1A", "8"): 33,
    ("U1A", "9"): 25,
    ("U1A", "10"): 26,
    ("U1A", "11"): 27,
    ("U1A", "12"): 14,
    ("U1A", "13"): 12,
    ("U1A", "15"): 13,
    # U1B: Right header (pins 1..19, top to bottom)
    ("U1B", "2"): 23,
    ("U1B", "3"): 22,
    ("U1B", "4"): 1,
    ("U1B", "5"): 3,
    ("U1B", "6"): 21,
    ("U1B", "8"): 19,
    ("U1B", "9"): 18,
    ("U1B", "10"): 5,
    ("U1B", "11"): 17,
    ("U1B", "12"): 16,
    ("U1B", "13"): 4,
    ("U1B", "14"): 0,
    ("U1B", "15"): 2,
    ("U1B", "16"): 15,
}
ESP32_GPIO_TO_HEADER_PIN: dict[int, tuple[str, str]] = {
    gpio: ref_pin for ref_pin, gpio in ESP32_38PIN_TO_GPIO.items()
}

# Standard Raspberry Pi 40-pin header: physical pin -> BCM GPIO
PI5_PHYS_TO_BCM: dict[str, int] = {
    "3": 2,
    "5": 3,
    "7": 4,
    "8": 14,
    "10": 15,
    "11": 17,
    "12": 18,
    "13": 27,
    "15": 22,
    "16": 23,
    "18": 24,
    "19": 10,
    "21": 9,
    "22": 25,
    "23": 11,
    "24": 8,
    "26": 7,
    "27": 0,
    "28": 1,
    "29": 5,
    "31": 6,
    "32": 12,
    "33": 13,
    "35": 19,
    "36": 16,
    "37": 26,
    "38": 20,
    "40": 21,
}
PI5_BCM_TO_PHYS: dict[int, str] = {bcm: phys for phys, bcm in PI5_PHYS_TO_BCM.items()}

_SAFE_BINOPS = {
    ast.Add: operator.add,
    ast.Sub: operator.sub,
    ast.Mult: operator.mul,
    ast.Div: operator.truediv,
}
_SAFE_UNARYOPS = {
    ast.UAdd: operator.pos,
    ast.USub: operator.neg,
}


def _eval_xacro_expr(expr: str, props: dict[str, float]) -> float:
    """Safely evaluate a numeric xacro expression like '${j2_z - foot_rail_z - 0.114}'."""
    expr = expr.strip()
    if expr.startswith("${") and expr.endswith("}"):
        expr = expr[2:-1].strip()
    tree = ast.parse(expr, mode="eval")

    def _eval(node: ast.AST) -> float:
        if isinstance(node, ast.Expression):
            return _eval(node.body)
        if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
            return float(node.value)
        if isinstance(node, ast.Name):
            if node.id not in props:
                raise KeyError(f"Unknown xacro property: {node.id}")
            return props[node.id]
        if isinstance(node, ast.BinOp) and type(node.op) in _SAFE_BINOPS:
            return _SAFE_BINOPS[type(node.op)](_eval(node.left), _eval(node.right))
        if isinstance(node, ast.UnaryOp) and type(node.op) in _SAFE_UNARYOPS:
            return _SAFE_UNARYOPS[type(node.op)](_eval(node.operand))
        raise ValueError(f"Unsupported xacro expression: {expr}")

    return _eval(tree)


def _eval_xacro_vec3(raw: str, props: dict[str, float]) -> tuple[float, float, float]:
    """Parse an xyz attribute that may contain '${...}' tokens with internal spaces."""
    tokens = re.findall(r"\$\{[^}]+\}|[^\s]+", raw.strip())
    if len(tokens) != 3:
        raise ValueError(f"Expected 3 components in xyz='{raw}', got {tokens}")
    vals = tuple(_eval_xacro_expr(tok, props) for tok in tokens)
    return (vals[0], vals[1], vals[2])


def _load_py_module(path: Path, name: str):
    """Load a Python module from path without polluting global sys.modules permanently."""
    parent = str(path.parent)
    added = parent not in sys.path
    if added:
        sys.path.insert(0, parent)
    try:
        spec = importlib.util.spec_from_file_location(name, str(path))
        if spec is None or spec.loader is None:
            raise RuntimeError(f"Cannot load module {path}")
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        spec.loader.exec_module(mod)
        return mod
    finally:
        if added and parent in sys.path:
            sys.path.remove(parent)


def parse_armothy_core_hpp(path: Path) -> dict:
    """Parse AXES, default_limits, and pin constants from armothy_core.hpp."""
    text = path.read_text(encoding="utf-8")

    pins: dict[str, int] = {}
    for pname in (
        "PIN_EN_GRAVITY",
        "PIN_EN_OTHER",
        "PIN_J1_ENC_A",
        "PIN_J1_ENC_B",
        "PIN_J2_ENC_A",
        "PIN_J2_ENC_B",
    ):
        m = re.search(rf"\b{pname}\s*=\s*(\d+)\s*;", text)
        if m:
            pins[pname] = int(m.group(1))

    m_axes = re.search(r"AXES\s*\[\s*NUM_AXES\s*\]\s*=\s*\{([\s\S]*?)\};", text)
    axes: list[dict] = []
    if m_axes:
        row_re = re.compile(
            r"\{\s*(\d+)\s*,\s*(\d+)\s*,\s*(true|false)\s*,\s*(true|false)\s*,"
            r"\s*(\d+)\s*,\s*(true|false|\([^)]+\))\s*,\s*([0-9.]+)f?\s*,\s*([0-9.]+)f?\s*,\s*([0-9.]+)f?\s*\}"
        )
        for m in row_re.finditer(m_axes.group(1)):
            axes.append({
                "step_pin": int(m.group(1)),
                "dir_pin": int(m.group(2)),
                "gravity_loaded": m.group(3) == "true",
                "has_encoder": m.group(4) == "true",
                "home_pin": int(m.group(5)),
                "has_home_switch": m.group(6) == "true",
                "steps_per_enc_count": float(m.group(7)),
            })

    m_lim = re.search(r"default_limits\s*\[\s*NUM_AXES\s*\]\s*=\s*\{([^}]+)\}", text)
    default_limits = [int(x.strip()) for x in m_lim.group(1).split(",") if x.strip()] if m_lim else []

    return {
        "pins": pins,
        "axes": axes,
        "default_limits": default_limits,
    }


def parse_urdf(path: Path) -> dict:
    """Parse xacro properties, joint limits, and cumulative world Z from the 6-DOF URDF."""
    root = ET.parse(path).getroot()
    props: dict[str, float] = {}
    for elem in root:
        tag = elem.tag.split("}")[-1]
        if tag == "property":
            props[elem.attrib["name"]] = float(elem.attrib["value"])

    joints: dict[str, dict] = {}
    child_to_joint: dict[str, str] = {}
    for j in root.findall("joint"):
        name = j.attrib["name"]
        parent = j.find("parent").attrib["link"]  # type: ignore[union-attr]
        child = j.find("child").attrib["link"]  # type: ignore[union-attr]
        origin = j.find("origin")
        xyz = _eval_xacro_vec3(origin.attrib.get("xyz", "0 0 0"), props) if origin is not None else (0.0, 0.0, 0.0)
        lim_el = j.find("limit")
        limits = None
        if lim_el is not None and "lower" in lim_el.attrib and "upper" in lim_el.attrib:
            limits = (float(lim_el.attrib["lower"]), float(lim_el.attrib["upper"]))
        axis_el = j.find("axis")
        axis = _eval_xacro_vec3(axis_el.get("xyz", "1 0 0"), props) if axis_el is not None else (1., 0., 0.)
        rpy = _eval_xacro_vec3(origin.get("rpy", "0 0 0"), props) if origin is not None else (0., 0., 0.)
        mimic = j.find("mimic")
        joints[name] = {"parent": parent, "child": child, "xyz": xyz, "limits": limits,
                        "axis": axis, "rpy": rpy, "type": j.get("type"),
                        "mimic": dict(mimic.attrib) if mimic is not None else None}
        child_to_joint[child] = name

    import numpy as np
    link_pos: dict[str, tuple[float, float, float]] = {"world": (0.0, 0.0, 0.0)}
    link_rot = {"world": np.eye(3)}

    def resolve_link(link: str) -> tuple[float, float, float]:
        if link in link_pos:
            return link_pos[link]
        jinfo = joints[child_to_joint[link]]
        px, py, pz = resolve_link(jinfo["parent"])
        parent_rotation = link_rot[jinfo["parent"]]
        delta = parent_rotation @ np.asarray(jinfo["xyz"])
        pos = tuple(np.asarray((px, py, pz)) + delta)
        roll, pitch, yaw = jinfo["rpy"]
        cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
        local_rotation = np.asarray([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                                     [-sp, cp*sr, cp*cr]])
        link_rot[link] = parent_rotation @ local_rotation
        link_pos[link] = pos
        return pos

    for jinfo in joints.values():
        resolve_link(jinfo["child"])

    world_z = {
        "J1": link_pos["j1_turret_link"][2],
        "J2": link_pos["j2_upper_arm_link"][2],
        "J3": link_pos["j3_upper_roll_link"][2],
        "J4": link_pos["j3_forearm_link"][2],
        "J5": link_pos["j4_wrist1_link"][2],
        "J6": link_pos["j5_wrist2_link"][2],
        "J7": link_pos["j6_tool_flange_link"][2],
        "TCP": link_pos["gripper_left_jaw_link"][2],
    }
    joint_limits = {
        jkey: joints[xml_name]["limits"]
        for jkey, xml_name in JOINT_XML_NAMES.items()
        if xml_name in joints and joints[xml_name]["limits"] is not None
    }
    return {"props": props, "world_z": world_z, "joint_limits": joint_limits, "joints": joints}


def _load_mujoco_with_includes(path: Path) -> ET.Element:
    """Parse a MuJoCo XML file, merging any top-level <include file='...'/> elements."""
    root = ET.parse(path).getroot()
    for inc in list(root.findall("include")):
        inc_file = inc.attrib.get("file", "")
        if not inc_file:
            continue
        inc_root = _load_mujoco_with_includes(path.parent / inc_file)
        for child in list(inc_root):
            if child.tag in ("worldbody", "asset", "default", "contact", "equality", "actuator", "sensor"):
                target = root.find(child.tag)
                if target is None:
                    root.append(child)
                else:
                    for sub in list(child):
                        target.append(sub)
        root.remove(inc)
    return root


def parse_mujoco(path: Path) -> dict:
    """Parse joint ranges, actuator ctrlranges, and cumulative world positions from MuJoCo XML."""
    root = _load_mujoco_with_includes(path)
    worldbody = root.find("worldbody")
    if worldbody is None:
        raise ValueError(f"Missing <worldbody> in {path}")

    body_pos: dict[str, tuple[float, float, float]] = {}
    site_pos: dict[str, tuple[float, float, float]] = {}
    joint_ranges: dict[str, tuple[float, float]] = {}

    import numpy as np

    def walk(elem: ET.Element, acc: tuple[float, float, float], rotation=None) -> None:
        if rotation is None:
            rotation = np.eye(3)
        for child in elem:
            if child.tag == "body":
                raw = child.attrib.get("pos", "0 0 0").split()
                dx, dy, dz = (float(raw[0]), float(raw[1]), float(raw[2]))
                cur = tuple(np.asarray(acc) + rotation @ np.asarray((dx, dy, dz)))
                if any(k in child.attrib for k in ("euler", "axisangle", "xyaxes", "zaxis")):
                    raise ValueError("Explicit quaternion required for MuJoCo body frame inspection")
                quaternion = np.asarray([float(v) for v in child.get("quat", "1 0 0 0").split()])
                quaternion /= np.linalg.norm(quaternion)
                w, x, y, z = quaternion
                local_rotation = np.asarray([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                    [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                    [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
                bname = child.attrib.get("name", "")
                if bname:
                    body_pos[bname] = cur
                walk(child, cur, rotation @ local_rotation)
            elif child.tag == "joint":
                jname = child.attrib.get("name", "")
                rng = child.attrib.get("range")
                if jname and rng:
                    lo, hi = [float(v) for v in rng.split()]
                    joint_ranges[jname] = (lo, hi)
            elif child.tag == "site":
                sname = child.attrib.get("name", "")
                raw = child.attrib.get("pos", "0 0 0").split()
                dx, dy, dz = (float(raw[0]), float(raw[1]), float(raw[2]))
                if sname:
                    site_pos[sname] = tuple(np.asarray(acc) + rotation @ np.asarray((dx, dy, dz)))

    walk(worldbody, (0.0, 0.0, 0.0))

    actuator_ranges: dict[str, tuple[float, float]] = {}
    act = root.find("actuator")
    if act is not None:
        for pos_el in act.findall("position"):
            jname = pos_el.attrib.get("joint", "")
            cr = pos_el.attrib.get("ctrlrange")
            if jname and cr:
                lo, hi = [float(v) for v in cr.split()]
                actuator_ranges[jname] = (lo, hi)

    body_map = {
        "J1": "j1_turret",
        "J2": "j2_upper_arm",
        "J3": "j3_upper_roll",
        "J4": "j4_forearm",
        "J5": "j5_wrist1",
        "J6": "j6_wrist2",
        "J7": "j7_tool",
    }
    world_z = {k: body_pos[bname][2] for k, bname in body_map.items() if bname in body_pos}
    if "tcp_site" in site_pos:
        world_z["TCP"] = site_pos["tcp_site"][2]

    return {
        "world_z": world_z,
        "tcp_pos": site_pos.get("tcp_site"),
        "joint_limits": {k: joint_ranges[v] for k, v in JOINT_XML_NAMES.items() if v in joint_ranges},
        "actuator_limits": {k: actuator_ranges[v] for k, v in JOINT_XML_NAMES.items() if v in actuator_ranges},
    }


def parse_arm3d_viewport(path: Path) -> dict:
    """Parse cumulative Three.js +Y (= CAD +Z) heights for J1-J6 & TCP from Arm3DViewport.tsx."""
    text = path.read_text(encoding="utf-8")
    m_start = re.search(r"function\s+UrCoaxial6DofAssembly\b", text)
    m_end = re.search(r"\nexport\s+function\s+Arm3DViewport\b", text)
    if m_start and m_end and m_end.start() > m_start.start():
        body = text[m_start.start():m_end.start()]
    else:
        body = text

    # Base foot-rail lift group: first <group position={[x, y, z]}> before qRad[0]
    m_base = re.search(r"<group\s+position=\{\[\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*\]\s*\}>", body)
    if not m_base:
        raise ValueError("Could not find base <group position={...}> in Arm3DViewport.tsx")
    base_y = float(m_base.group(2))

    # Joint groups qRad[0]..qRad[5]
    joint_y_deltas: dict[int, float] = {}
    group_re = re.compile(
        r"<group\s+position=\{\[\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*\]\s*\}\s+"
        r"rotation=\{\[[^\]]*qRad\[(\d+)\][^\]]*\]\s*\}>"
    )
    for m in group_re.finditer(body):
        idx = int(m.group(4))
        joint_y_deltas[idx] = float(m.group(2))

    # Jaw mesh Y offset inside J6 group
    m_jaw = re.search(r"<mesh\s+position=\{\[\s*-jawOffset\s*,\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*\]\s*\}", body)
    jaw_y_delta = float(m_jaw.group(1)) if m_jaw else None

    world_z: dict[str, float] = {}
    acc = base_y
    for idx in range(7):
        if idx not in joint_y_deltas:
            break
        acc += joint_y_deltas[idx]
        world_z[f"J{idx + 1}"] = acc
    if "J7" in world_z and jaw_y_delta is not None:
        world_z["TCP"] = world_z["J7"] + jaw_y_delta

    return {"base_y": base_y, "base_xyz": tuple(float(v) for v in m_base.groups()), "world_z": world_z}


def parse_carrier_pcb_nets(path: Path) -> dict[str, dict[str, str]]:
    """Parse KiCad 10 footprint pad->net mappings from armothy_carrier.kicad_pcb."""
    from pcb.generate_jlcpcb_cpl import parse_sexp
    tree = parse_sexp(path.read_text(encoding="utf-8"))
    by_ref = {}
    for fp in tree[1:]:
        if not isinstance(fp, list) or not fp or fp[0] != "footprint":
            continue
        refs = [p[2] for p in fp if isinstance(p, list) and len(p) >= 3
                and p[:2] == ["property", "Reference"]]
        if len(refs) != 1 or refs[0] in by_ref:
            raise ValueError("Missing/duplicate PCB footprint reference")
        pads = {}
        for pad in fp:
            if not isinstance(pad, list) or not pad or pad[0] != "pad":
                continue
            nets = [n[-1] for n in pad if isinstance(n, list) and n and n[0] == "net"]
            if nets:
                number = str(pad[1])
                if number in pads and pads[number] != nets[0]:
                    raise ValueError(f"Conflicting nets on {refs[0]}.{number}")
                pads[number] = nets[0]
        by_ref[refs[0]] = pads
    return by_ref


def check_extended_kinematics(repo_root, kin, joints_mod, pi5, core_rel, urdf_rel, mj_rels, tsx_rel, urdf, record):
    """Compare signed transforms at isolated and combined poses, without stepping physics."""
    import numpy as np
    import mujoco

    expected_axes = [(0, 0, 1), (0, 1, 0), (0, 0, 1), (0, 1, 0), (0, 1, 0), (0, 0, 1), (0, -1, 0)]
    local_xyz = [(0, 0, kin.J1_AXIS_HEIGHT_ABOVE_RAILS_M),
                 (0, kin.J2_LATERAL_M, kin.SHOULDER_HEIGHT_M - kin.FOOT_RAIL_HEIGHT_M - kin.J1_AXIS_HEIGHT_ABOVE_RAILS_M),
                 (0, kin.J2_TO_J3_LATERAL_M, kin.UPPER_ARM_LOWER_M),
                 (0, 0, kin.UPPER_ARM_UPPER_M),
                 (0, kin.J4_TO_J5_LATERAL_M, kin.FOREARM_LEN_M),
                 (0, 0.0173, 0.143),
                 kin.J6_TO_J7_OFFSET_M]
    # One signed displacement per joint plus two mixed configurations expose
    # axis-sign, lateral-offset, order-of-rotation and orientation drift.
    poses = [[0.] * 7]
    for i in range(7):
        q = [0.] * 7
        q[i] = (-1 if i % 2 else 1) * .37
        poses.append(q)
    poses += [[.4, -.5, .25, .6, -.3, .7, -.8], [-.6, .4, -.35, -.7, .5, -.3, .9]]

    def transform(xyz, rotation=None):
        out = np.eye(4)
        out[:3, 3] = xyz
        if rotation is not None:
            out[:3, :3] = rotation
        return out

    def rotate(axis, angle):
        axis = np.asarray(axis, dtype=float)
        axis /= np.linalg.norm(axis)
        x, y, z = axis
        skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * skew @ skew

    names = list(JOINT_XML_NAMES.values())
    for i, name in enumerate(names):
        info = urdf['joints'][name]
        ok = (np.allclose(info['axis'], expected_axes[i], atol=1e-9, rtol=0)
              and np.allclose(info['xyz'], local_xyz[i], atol=1e-9, rtol=0)
              and np.allclose(info['rpy'], (0, 0, math.pi if i == 4 else 0), atol=1e-9, rtol=0)
              and info['type'] == 'revolute')
        record('kinematics', urdf_rel, f'URDF J{i+1} local XYZ and signed axis match Python', ok,
               f"xyz={info['xyz']}, axis={info['axis']}, rpy={info['rpy']}")
    for q in poses:
        transforms = {'world': np.eye(4)}
        def resolve(link):
            if link in transforms:
                return transforms[link]
            info = next(v for v in urdf['joints'].values() if v['child'] == link)
            t = resolve(info['parent']) @ transform(info['xyz'], kin.rpy_to_rot(*info['rpy']))
            name = next(k for k, v in urdf['joints'].items() if v is info)
            if name in names:
                t = t @ transform((0, 0, 0), rotate(info['axis'], q[names.index(name)]))
            transforms[link] = t
            return t
        expected = kin.fk_7dof_frames(q)
        got = [resolve(urdf['joints'][name]['child'])[:3, 3] for name in names[1:]]
        end = resolve(urdf['joints'][names[-1]]['child'])
        pose = kin.fk_7dof(q)
        ok = np.allclose(got, expected[:len(got)], atol=1e-8, rtol=0) and np.allclose(end[:3,:3], pose.rot, atol=1e-8, rtol=0)
        record('fk_pose', urdf_rel, f'URDF non-zero FK frames/orientation q={q}', ok)

    text = (repo_root / tsx_rel).read_text()
    groups = re.findall(r'<group\s+position=\{\[([^]]+)\]\}\s+rotation=\{\[([^]]*qRad\[\d+\][^]]*)\]\}>', text)
    base = parse_arm3d_viewport(repo_root / tsx_rel)['base_xyz']
    record('kinematics', tsx_rel, 'React base XYZ matches foot-rail lift',
           np.allclose(base, (0, kin.FOOT_RAIL_HEIGHT_M, 0), atol=1e-9, rtol=0), str(base))
    react = {}
    for position, rotation in groups:
        xyz = tuple(float(v.strip()) for v in position.split(','))
        tokens = [v.strip() for v in rotation.split(',')]
        matches = [(i, re.fullmatch(r'(-?)qRad\[(\d+)\]', token)) for i, token in enumerate(tokens)]
        matches = [(i, m) for i, m in matches if m]
        if len(matches) != 1:
            raise ValueError('Unsupported React joint rotation')
        axis_index, match = matches[0]
        index = int(match[2])
        for axis, token in enumerate(tokens):
            if axis == axis_index:
                continue
            expected_token = 'Math.PI' if index == 4 and axis == 1 else '0'
            if token != expected_token:
                raise ValueError('Unexpected React fixed joint rotation')
        axis_three = [0., 0., 0.]
        axis_three[axis_index] = -1. if match[1] else 1.
        axis_cad = (axis_three[0], -axis_three[2], axis_three[1])
        index = int(match[2])
        if index in react:
            raise ValueError('Duplicate React joint transform')
        react[index] = ((xyz[0], -xyz[2], xyz[1]), axis_cad, xyz, tokens)
    for i in range(7):
        got = react.get(i)
        ok = got is not None and np.allclose(got[0], local_xyz[i], atol=1e-9, rtol=0) and np.allclose(got[1], expected_axes[i], atol=1e-9, rtol=0)
        record('kinematics', tsx_rel, f'React J{i+1} local XYZ and signed axis match Python', ok, str(got))

    # Three.js default Euler order is XYZ: Rx * Ry * Rz. Evaluate the
    # actual restricted JSX tokens, including J4's fixed half-turn, rather
    # than testing only translations and the variable's signed axis.
    basis = np.asarray([[1., 0., 0.], [0., 0., 1.], [0., -1., 0.]])
    for q in poses:
        t = transform(base)
        frames = []
        for i in range(7):
            xyz, tokens = react[i][2:]
            rotation = np.eye(3)
            for axis_index, token in enumerate(tokens):
                if token == 'Math.PI':
                    angle = math.pi
                elif token == '0':
                    angle = 0.
                else:
                    match = re.fullmatch(r'(-?)qRad\[(\d+)\]', token)
                    if not match or int(match[2]) != i:
                        raise ValueError('Unknown React angle expression')
                    angle = (-1 if match[1] else 1) * q[i]
                axis = [0., 0., 0.]
                axis[axis_index] = 1.
                rotation = rotation @ rotate(axis, angle)
            t = t @ transform(xyz, rotation)
            if i:
                frames.append(basis.T @ t[:3, 3])
        tcp_local = basis @ np.asarray(kin.J6_TO_TCP_OFFSET_M)
        tcp = basis.T @ (t[:3, :3] @ tcp_local + t[:3, 3])
        pose = kin.fk_7dof(q)
        ok = (np.allclose(frames, kin.fk_7dof_frames(q)[:len(frames)], atol=1e-8, rtol=0)
              and np.allclose(tcp, (pose.x, pose.y, pose.z), atol=1e-8, rtol=0)
              and np.allclose(basis.T @ t[:3, :3] @ basis, pose.rot, atol=1e-8, rtol=0))
        record('fk_pose', tsx_rel, f'React complete XYZ Euler FK frames/TCP/orientation q={q}', ok)

    for rel in mj_rels:
        try:
            model = mujoco.MjModel.from_xml_path(str(repo_root / rel))
            data = mujoco.MjData(model)
            workbench = Path(rel).name == "armothy_workbench.xml"
            if workbench:
                manifest = repo_root / "Control/ros2/armothy_bringup/meshes/fusion_fork_v22/manifest.json"
                source = json.loads(manifest.read_text())
                state = source['source_state']
                pivots = np.asarray(source['pivots_mm'][1:8],float)/1000 + [0,0,.034]
                zero = np.asarray(kin.workbench_frames_m([0.]*7,source_state=state))
                record('kinematics',rel,'Workbench J1-J7 pivots and controller identity match Fusion fork v22',
                       source['version']==22 and source['units']=='mm'
                       and source['lineage']=='urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA'
                       and np.allclose(zero[:7,:3,3],pivots,atol=1e-9,rtol=0))
            for i, name in enumerate(names):
                joint = model.joint(name)
                record('kinematics', rel, f'MuJoCo {name} signed hinge axis',
                       int(joint.type[0]) == int(mujoco.mjtJoint.mjJNT_HINGE) and np.allclose(joint.axis, expected_axes[i], atol=1e-9, rtol=0))
            for q in poses:
                mujoco.mj_resetData(model, data)
                for name, angle in zip(names, q):
                    data.qpos[int(model.joint(name).qposadr[0])] = angle
                mujoco.mj_forward(model, data)
                site = data.site('tcp_site')
                if workbench:
                    chain = np.asarray(kin.workbench_frames_m(q,source_state=state))
                    actual = [data.body(model.joint(name).bodyid[0]) for name in names]+[site]
                    ok = (np.allclose([b.xpos for b in actual],chain[:,:3,3],atol=1e-8,rtol=0)
                          and np.allclose([b.xmat.reshape(3,3) for b in actual],chain[:,:3,:3],atol=1e-8,rtol=0)
                          and np.allclose([data.joint(name).xanchor for name in names],chain[:7,:3,3],atol=1e-8,rtol=0))
                    record('fk_pose',rel,f'MuJoCo non-zero FK v22 J1-J7 anchors, frames/TCP/orientation q={q}',ok,
                           f'TCP max error={np.max(np.abs(site.xpos-chain[-1,:3,3])):.3g} m')
                    continue
                pose = kin.fk_7dof(q)
                expected = kin.fk_7dof_frames(q)
                bodies = ['j2_upper_arm', 'j3_upper_roll', 'j4_forearm', 'j5_wrist1', 'j6_wrist2', 'j7_tool']
                ok = (np.allclose([data.body(name).xpos for name in bodies], expected[:len(bodies)], atol=1e-8, rtol=0)
                      and np.allclose(site.xpos, (pose.x, pose.y, pose.z), atol=1e-8, rtol=0)
                      and np.allclose(site.xmat.reshape(3,3), pose.rot, atol=1e-8, rtol=0))
                record('fk_pose', rel, f'MuJoCo non-zero FK frames/TCP/orientation q={q}', ok,
                       f'TCP max error={np.max(np.abs(site.xpos - [pose.x, pose.y, pose.z])):.3g} m')
        except Exception as exc:
            record('fk_pose', rel, 'MuJoCo model compiles and supports FK verification', False, str(exc))

    # Runtime calibration is derived from the actual 63.68395:1 gearbox, not
    # the nominal 64:1 approximation (~43.46012 half-steps/mm).
    grip = joints_mod.ARMOTHY_GRIPPER
    actual = 64. * 63.68395 / (2. * math.pi * 15.)
    cpp = (repo_root / core_rel).read_text()
    def cpp_number(name):
        hit = re.search(r'\b' + name + r'\s*=\s*([0-9.]+)f?\s*;', cpp)
        return float(hit[1]) if hit else float('nan')
    ok = (math.isclose(grip.half_steps_per_rev, 64. * 63.68395, abs_tol=1e-5)
          and math.isclose(grip.pinion_pitch_dia_mm, 15., abs_tol=1e-9)
          and math.isclose(grip.half_steps_per_mm_opening, actual, abs_tol=1e-7)
          and math.isclose(pi5.GRIP_HALF_STEPS_PER_MM, actual, abs_tol=1e-7)
          and math.isclose(cpp_number('GRIP_HALF_STEPS_PER_MM'), actual, abs_tol=1e-7)
          and grip.max_opening_mm == pi5.GRIP_MAX_OPENING_MM == cpp_number('GRIP_MAX_OPENING_MM') == 40.
          and pi5.GRIP_MIN_OPENING_MM == 0.
          and pi5.GRIP_MAX_STEPS == cpp_number('GRIP_MAX_STEPS') == round(40 * actual)
          and math.isclose(pi5.GRIP_COIL_IDLE_OFF_S, .1)
          and cpp_number('GRIP_COIL_IDLE_OFF_MS') == 100.)
    record('gripper', core_rel, 'Gripper actual gearbox ratio, calibration, stroke and coil-off agree across C++/Python', ok,
           f'actual={actual:.8f} half-steps/mm; nominal 64:1 is distinct')
    left, right = [urdf['joints'][name] for name in ('gripper_left_jaw', 'gripper_right_jaw')]
    mimic = right['mimic'] or {}
    ok = (left['type'] == right['type'] == 'prismatic'
          and left['limits'] == right['limits'] == (0., .020)
          and left['axis'] == (1., 0., 0.) and right['axis'] == (-1., 0., 0.)
          and left['mimic'] is None and mimic.get('joint') == 'gripper_left_jaw'
          and float(mimic.get('multiplier', 'nan')) == 1.
          and float(mimic.get('offset', 'nan')) == 0.)
    record('gripper', urdf_rel, 'URDF gripper 40 mm symmetric stroke and jaw mimic', ok)
    for rel in mj_rels:
        xml = _load_mujoco_with_includes(repo_root / rel)
        jaw = [xml.find(f".//joint[@name='{name}']") for name in ('grip_left', 'grip_right')]
        equalities = xml.findall('./equality/joint')
        ok = all(j is not None and j.get('type') == 'slide' and tuple(map(float,j.get('range','').split())) == (0.,.020) for j in jaw)
        ok = ok and [tuple(map(float,j.get('axis','').split())) for j in jaw] == [(1.,0.,0.),(-1.,0.,0.)]
        ok = ok and any({e.get('joint1'),e.get('joint2')} == {'grip_left','grip_right'} and tuple(map(float,e.get('polycoef','').split())) == (0.,1.,0.,0.,0.)
                               and e.get('active', 'true') == 'true' for e in equalities)
        master_act = xml.find("./actuator/position[@joint='grip_left']")
        slave_act = xml.find("./actuator/position[@joint='grip_right']")
        ok = ok and master_act is not None and slave_act is None and tuple(map(float,master_act.get('ctrlrange','').split())) == (0.,.020)
        record('gripper', rel, 'MuJoCo gripper 40 mm symmetric stroke, master actuator and equality', ok)
    clamp = re.search(r'Math.max\(0,\s*Math.min\(40,\s*gripperMm\)\)\s*/\s*2000', text)
    sides = all(re.search(r'position=\{\[\s*' + re.escape(sign) + r'jawOffset\s*,', text) for sign in ('-', ''))
    record('gripper', tsx_rel, 'React gripper clamps 0..40 mm and divides opening symmetrically between jaws', bool(clamp and sides))


def run_all_checks(repo_root: Path = REPO_ROOT) -> list[dict]:
    results: list[dict] = []

    def record(category: str, rel: str, desc: str, ok: bool, detail: str = "") -> None:
        entry = {"category": category, "file": rel, "description": desc, "ok": bool(ok)}
        if detail:
            entry["detail"] = detail
        results.append(entry)

    # --- Load authoritative modules & files ---
    core_rel = "Control/esp32/include/armothy_core.hpp"
    joints_rel = "Control/firmware/joints.py"
    kin_rel = "Control/firmware/kinematics.py"
    pi5_rel = "Control/firmware/pi5_gpio.py"
    urdf_rel = "Control/ros2/armothy_bringup/urdf/armothy_ur_coaxial_6dof.urdf.xacro"
    mj6_rel = "Control/ros2/armothy_bringup/sim/armothy_ur_coaxial_6dof.xml"
    mjwb_rel = "Control/ros2/armothy_bringup/sim/armothy_workbench.xml"
    tsx_rel = "Control/web-portal/frontend/src/components/Arm3DViewport.tsx"
    pcb_rel = "Hardware/Electronics/PCB/armothy_carrier/armothy_carrier.kicad_pcb"

    core = parse_armothy_core_hpp(repo_root / core_rel)
    joints_mod = _load_py_module(repo_root / joints_rel, "_sync_specs_joints")
    kin_mod = _load_py_module(repo_root / kin_rel, "_sync_specs_kinematics")
    pi5_mod = _load_py_module(repo_root / pi5_rel, "_sync_specs_pi5_gpio")
    urdf = parse_urdf(repo_root / urdf_rel)
    mj6 = parse_mujoco(repo_root / mj6_rel)
    mjwb = parse_mujoco(repo_root / mjwb_rel)
    tsx = parse_arm3d_viewport(repo_root / tsx_rel)
    pcb_pads = parse_carrier_pcb_nets(repo_root / pcb_rel)

    joints_cfg = joints_mod.ARMOTHY_UR_7DOF_JOINTS

    # =========================================================================
    # 1. Gear ratios, gravity flags, and soft limits across J1-J6
    # =========================================================================
    record(
        "firmware_pins",
        core_rel,
        "ESP32 split enable pins (EN_GRAVITY=4, EN_OTHER=23)",
        core["pins"].get("PIN_EN_GRAVITY") == 4 and core["pins"].get("PIN_EN_OTHER") == 23,
        f"got EN_GRAVITY={core['pins'].get('PIN_EN_GRAVITY')}, EN_OTHER={core['pins'].get('PIN_EN_OTHER')}",
    )

    for idx in range(7):
        jname = f"J{idx + 1}"
        cfg = joints_cfg[jname]
        exp_ratio = EXPECTED_GEAR_RATIOS[jname]
        exp_lo_deg, exp_hi_deg = EXPECTED_LIMITS_DEG[jname]
        exp_lo_rad, exp_hi_rad = math.radians(exp_lo_deg), math.radians(exp_hi_deg)
        exp_grav = EXPECTED_GRAVITY_LOADED[jname]

        # 1a. joints.py
        exp_slots = EXPECTED_ENCODER_SLOTS[jname]
        ok_py = (
            math.isclose(cfg.gear_ratio, exp_ratio, abs_tol=1e-6)
            and cfg.encoder_slots == exp_slots
            and math.isclose(cfg.min_angle_rad, exp_lo_rad, abs_tol=1e-4)
            and math.isclose(cfg.max_angle_rad, exp_hi_rad, abs_tol=1e-4)
            and cfg.gravity_loaded is exp_grav
        )
        record(
            "joint_specs",
            joints_rel,
            f"Python {jname} gear ratio ({exp_ratio:g}:1), encoder ({exp_slots}-slot), limits ([{exp_lo_deg:g}, {exp_hi_deg:g}] deg), gravity={exp_grav}",
            ok_py,
            f"ratio={cfg.gear_ratio}, slots={cfg.encoder_slots}, limits=[{math.degrees(cfg.min_angle_rad):.1f}, {math.degrees(cfg.max_angle_rad):.1f}], grav={cfg.gravity_loaded}",
        )

        # 1b. armothy_core.hpp (steps_per_enc_count encodes gear ratio, default_limits encodes soft limits)
        if idx < len(core["axes"]) and idx < len(core["default_limits"]):
            ax = core["axes"][idx]
            exp_spe = cfg.steps_per_output_rev / cfg.encoder_counts_per_rev
            exp_lim_steps = cfg.angle_to_steps(cfg.max_angle_rad)
            got_lim_steps = core["default_limits"][idx]
            ok_cpp = (
                math.isclose(ax["steps_per_enc_count"], exp_spe, abs_tol=1e-3)
                and abs(got_lim_steps - exp_lim_steps) <= 1
                and ax["gravity_loaded"] is exp_grav
            )
            detail = (
                f"steps/enc={ax['steps_per_enc_count']:.6f} (exp {exp_spe:.6f}), "
                f"limit=+/-{got_lim_steps} (exp +/-{exp_lim_steps}), grav={ax['gravity_loaded']}"
            )
        else:
            ok_cpp = False
            detail = f"missing axis/limit entry for {jname}"
        record(
            "joint_specs",
            core_rel,
            f"C++ {jname} gear ratio (steps/enc), soft limit steps, and gravity_loaded match joints.py",
            ok_cpp,
            detail,
        )

        # 1c. URDF joint limits
        ulim = urdf["joint_limits"].get(jname)
        ok_urdf = (
            ulim is not None
            and math.isclose(ulim[0], exp_lo_rad, abs_tol=1e-3)
            and math.isclose(ulim[1], exp_hi_rad, abs_tol=1e-3)
        )
        record(
            "joint_specs",
            urdf_rel,
            f"URDF {jname} ({JOINT_XML_NAMES[jname]}) limits match [{exp_lo_deg:g}, {exp_hi_deg:g}] deg",
            ok_urdf,
            f"got={ulim}, exp=({exp_lo_rad:.4f}, {exp_hi_rad:.4f})",
        )

        # 1d. MuJoCo 6-DOF & workbench joint ranges + actuator ctrlranges
        for mj_rel, mj_data, label in (
            (mj6_rel, mj6, "MuJoCo 6-DOF"),
            (mjwb_rel, mjwb, "MuJoCo workbench"),
        ):
            jlim = mj_data["joint_limits"].get(jname)
            alim = mj_data["actuator_limits"].get(jname)
            ok_mj = (
                jlim is not None
                and alim is not None
                and math.isclose(jlim[0], exp_lo_rad, abs_tol=1e-3)
                and math.isclose(jlim[1], exp_hi_rad, abs_tol=1e-3)
                and math.isclose(alim[0], exp_lo_rad, abs_tol=1e-3)
                and math.isclose(alim[1], exp_hi_rad, abs_tol=1e-3)
            )
            record(
                "joint_specs",
                mj_rel,
                f"{label} {jname} joint range & actuator ctrlrange match [{exp_lo_deg:g}, {exp_hi_deg:g}] deg",
                ok_mj,
                f"joint={jlim}, ctrl={alim}",
            )

    # =========================================================================
    # 2. Cumulative world Z for J1-J6 and TCP across all 4 kinematic stacks
    # =========================================================================
    # 2a. kinematics.py
    kin_z = {
        "J1": kin_mod.FOOT_RAIL_HEIGHT_M + kin_mod.J1_AXIS_HEIGHT_ABOVE_RAILS_M,
        "J2": kin_mod.SHOULDER_HEIGHT_M,
        "J3": kin_mod.SHOULDER_HEIGHT_M + kin_mod.UPPER_ARM_LOWER_M,
        "J4": kin_mod.SHOULDER_HEIGHT_M + kin_mod.UPPER_ARM_LEN_M,
        "J5": kin_mod.SHOULDER_HEIGHT_M + kin_mod.UPPER_ARM_LEN_M + kin_mod.FOREARM_LEN_M,
        "J6": kin_mod.SHOULDER_HEIGHT_M + kin_mod.UPPER_ARM_LEN_M + kin_mod.FOREARM_LEN_M + kin_mod.J5_TO_J6_OFFSET_M[2],
        "J7": kin_mod.SHOULDER_HEIGHT_M + kin_mod.UPPER_ARM_LEN_M + kin_mod.FOREARM_LEN_M + kin_mod.J5_TO_J6_OFFSET_M[2] + kin_mod.J6_TO_J7_OFFSET_M[2],
        "TCP": kin_mod.fk_7dof([0.0] * 7).z,
    }
    fk_zero = kin_mod.fk_7dof([0.0] * 7)

    stacks = [
        ("kinematics.py", kin_rel, kin_z),
        ("URDF 6-DOF", urdf_rel, urdf["world_z"]),
        ("MuJoCo 6-DOF", mj6_rel, mj6["world_z"]),
        ("MuJoCo workbench", mjwb_rel, mjwb["world_z"]),
        ("React Arm3DViewport", tsx_rel, tsx["world_z"]),
    ]
    for stack_name, rel, z_map in stacks:
        mismatches = []
        heights = WORKBENCH_WORLD_Z_M if rel == mjwb_rel else EXPECTED_WORLD_Z_M
        for frame, exp_z in heights.items():
            got = z_map.get(frame)
            if got is None or not math.isclose(got, exp_z, abs_tol=1e-6):
                mismatches.append(f"{frame}={got} (exp {exp_z:.3f})")
        record(
            "world_z",
            rel,
            f"{stack_name} cumulative world Z matches J1..J7 & TCP ({heights['J1']:.3f}..{heights['TCP']:.3f} m)",
            len(mismatches) == 0,
            "all exact" if not mismatches else "; ".join(mismatches),
        )

    # Verify the actual controller path assigned to each MJCF.
    for mj_rel, mj_data, label in (
        (mj6_rel, mj6, "MuJoCo 6-DOF"),
        (mjwb_rel, mjwb, "MuJoCo workbench"),
    ):
        tcp = mj_data.get("tcp_pos")
        ref = (fk_zero.x,fk_zero.y,fk_zero.z)
        method = "fk_7dof"
        if mj_rel == mjwb_rel:
            method = "workbench_frames_m"
            tip = kin_mod.workbench_frames_m([0.]*7,source_state=kin_mod.WORKBENCH_SOURCE)[-1]
            ref = tuple(row[3] for row in tip[:3])
        ok_tcp = tcp is not None and all(math.isclose(a,b,abs_tol=1e-6) for a,b in zip(tcp,ref))
        record(
            "world_z",
            mj_rel,
            f"{label} zero-pose TCP (x, y, z) matches kinematics.{method}",
            ok_tcp,
            f"mj={tcp}, fk={ref}",
        )

    # =========================================================================
    # 3. Carrier PCB net-to-pin verification vs armothy_core.hpp & pi5_gpio.py
    # =========================================================================
    def pcb_net_for_esp32_gpio(gpio: int) -> str | None:
        ref_pin = ESP32_GPIO_TO_HEADER_PIN.get(gpio)
        if ref_pin is None:
            return None
        ref, pin = ref_pin
        return pcb_pads.get(ref, {}).get(pin)

    def pcb_net_for_pi5_bcm(bcm: int) -> str | None:
        phys = PI5_BCM_TO_PHYS.get(bcm)
        if phys is None:
            return None
        return pcb_pads.get("J5", {}).get(phys)

    # 3a. ESP32 -> PCB net checks (STEP, DIR, EN_GRAVITY, EN_OTHER, J1/J2 ENC & HOME)
    esp32_mismatches: list[str] = []
    expected_esp32: list[tuple[str, int, str]] = [
        ("PIN_EN_GRAVITY", core["pins"]["PIN_EN_GRAVITY"], "/EN_GRAVITY"),
        ("PIN_EN_OTHER", core["pins"]["PIN_EN_OTHER"], "/EN_OTHER"),
        ("PIN_J1_ENC_A", core["pins"]["PIN_J1_ENC_A"], "/ENC_J1_A"),
        ("PIN_J1_ENC_B", core["pins"]["PIN_J1_ENC_B"], "/ENC_J1_B"),
        ("PIN_J2_ENC_A", core["pins"]["PIN_J2_ENC_A"], "/ENC_J2_A"),
        ("PIN_J2_ENC_B", core["pins"]["PIN_J2_ENC_B"], "/ENC_J2_B"),
    ]
    for idx, ax in enumerate(core["axes"][:6]):  # v1.0 PCB has A1-A6; J7 is external A7 breakout until v2.0
        j = idx + 1
        expected_esp32.append((f"J{j}_STEP", ax["step_pin"], f"/J{j}_STEP"))
        expected_esp32.append((f"J{j}_DIR", ax["dir_pin"], f"/J{j}_DIR"))
        if ax["has_home_switch"]:
            expected_esp32.append((f"J{j}_HOME", ax["home_pin"], f"/HOME_J{j}"))

    for label, gpio, exp_net in expected_esp32:
        got_net = pcb_net_for_esp32_gpio(gpio)
        if got_net != exp_net:
            esp32_mismatches.append(f"{label} (GPIO {gpio}): PCB={got_net} != {exp_net}")

    record(
        "pcb_pinout",
        pcb_rel,
        f"Carrier PCB U1A/U1B nets match all {len(expected_esp32)} ESP32 pins in armothy_core.hpp",
        len(esp32_mismatches) == 0,
        "all matched" if not esp32_mismatches else "; ".join(esp32_mismatches),
    )

    # 3b. A4988 StepStick sockets A1-A6 -> EN/STEP/DIR nets vs armothy_core.hpp (v1.0 has 6 sockets; A7 is external breakout until v2.0)
    a4988_mismatches: list[str] = []
    for idx, ax in enumerate(core["axes"][:6]):
        j = idx + 1
        ref = f"A{j}"
        pads = pcb_pads.get(ref, {})
        exp_en = "/EN_GRAVITY" if ax["gravity_loaded"] else "/EN_OTHER"
        checks_a = [("15", f"/J{j}_STEP"), ("16", f"/J{j}_DIR"),
                    ("1", "/GND"), ("2", "/+3V3"), ("7", "/GND"), ("8", "/+24V"),
                    ("3", f"/M{j}_1B"), ("4", f"/M{j}_1A"),
                    ("5", f"/M{j}_2A"), ("6", f"/M{j}_2B"),
                    *[(str(pin), "/+3V3") for pin in range(10, 15)]]
        # Immutable six-axis electrical baseline. Never apply this enable
        # assignment to the seven-axis controller or claim compatibility.
        legacy_enable = {3: "/EN_GRAVITY", 5: "/EN_OTHER"}.get(j, exp_en)
        checks_a.append(("9", legacy_enable))
        for pin, exp_net in checks_a:
            got_net = pads.get(pin)
            if got_net != exp_net:
                a4988_mismatches.append(f"{ref}.pin{pin}: PCB={got_net} != {exp_net}")

    record(
        "pcb_pinout",
        pcb_rel,
        "Carrier PCB A1-A6 historical StepStick wiring and straps preserved (A3/A5 enables incompatible with seven axes)",
        len(a4988_mismatches) == 0,
        "all matched" if not a4988_mismatches else "; ".join(a4988_mismatches),
    )

    # 3c. Pi 5 40-pin IDC J5 -> PCB net checks vs pi5_gpio.py (v1.0 6-DOF PCB; 7-DOF J3..J7 encoders/homes remapped until v2.0)
    pi5_mismatches: list[str] = []
    expected_pi5: list[tuple[str, int, str]] = [
        ("EXT_ESTOP", pi5_mod.PI5_EXT_ESTOP_PIN, "/EXT_ESTOP_IN"),
        ("I2C1_SDA", 2, "/I2C1_SDA"), ("I2C1_SCL", 3, "/I2C1_SCL"),
        ("HOME_GRIPPER", pi5_mod.PI5_HOME_PINS["GRIPPER"], "/HOME_GRIP"),
    ]
    for i, bcm in enumerate(pi5_mod.PI5_GRIPPER_COIL_PINS, start=1):
        expected_pi5.append((f"GRIP_IN{i}", bcm, f"/GRIP_IN{i}"))

    # Archived v1.0 IDC pin positions differ from the current Pi 5 map.
    legacy_idc = {"7":"HOME_J3","18":"HOME_J4","22":"HOME_J5","24":"HOME_J6",
                  "29":"ENC_J3_A","31":"ENC_J3_B","33":"ENC_J4_A","35":"ENC_J4_B",
                  "37":"ENC_J5_A","32":"ENC_J5_B","36":"ENC_J6_A","38":"ENC_J6_B"}
    for pin, net in legacy_idc.items():
        if pcb_pads.get("J5",{}).get(pin) != "/"+net:
            pi5_mismatches.append(f"Historical IDC pin {pin} expected /{net}")
    for label, bcm, exp_net in expected_pi5:
        got_net = pcb_net_for_pi5_bcm(bcm)
        if got_net != exp_net:
            pi5_mismatches.append(f"{label} (BCM {bcm}): PCB={got_net} != {exp_net}")

    record(
        "pcb_pinout",
        pcb_rel,
        f"Carrier PCB J5 (Pi 5 40-pin IDC) preserves historical feedback wiring and {len(expected_pi5)} shared BCM connections",
        len(pi5_mismatches) == 0,
        "all matched" if not pi5_mismatches else "; ".join(pi5_mismatches),
    )

    check_extended_kinematics(repo_root, kin_mod, joints_mod, pi5_mod, core_rel, urdf_rel,
                              (mj6_rel, mjwb_rel), tsx_rel, urdf, record)
    return results


def main() -> int:
    ap = argparse.ArgumentParser(description="Verify locked Armothy mechanical, kinematic, and PCB pinout specs across all layers")
    ap.add_argument("--json", action="store_true", dest="as_json")
    args = ap.parse_args()

    results = run_all_checks(REPO_ROOT)
    all_ok = all(r["ok"] for r in results)
    if args.as_json:
        print(json.dumps({"all_ok": all_ok, "total": len(results), "checks": results}, indent=2))
    else:
        for r in results:
            tag = "PASS" if r["ok"] else "FAIL"
            detail = f" — {r['detail']}" if not r["ok"] and r.get("detail") else ""
            print(f"[{tag}] {r['description']} ({r['file']}){detail}")
        passed = sum(1 for r in results if r["ok"])
        print(f"\nSpec sync: {'CLEAN' if all_ok else 'DRIFT DETECTED'} ({passed}/{len(results)} checks passed)")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
