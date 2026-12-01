#!/usr/bin/env python3
"""Cross-stack spec drift checker for Armothy (C++ firmware, Python, URDF, MuJoCo, React 3D)."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[1]

CHECKS = [
    ("Control/esp32/include/armothy_core.hpp", "PIN_EN_GRAVITY = 4", "ESP32 EN_GRAVITY pin = GPIO 4"),
    ("Control/esp32/include/armothy_core.hpp", "PIN_EN_OTHER   = 23", "ESP32 EN_OTHER pin = GPIO 23"),
    ("Control/esp32/include/armothy_core.hpp", "9600,  12800", "ESP32 default soft limits J1 +/-9600, J2 +/-12800"),
    ("Control/firmware/joints.py", "gear_ratio=6.0", "Python J1 gear ratio = 6:1"),
    ("Control/firmware/joints.py", "gear_ratio=16.0", "Python J2 gear ratio = 16:1"),
    ("Control/firmware/kinematics.py", "SHOULDER_HEIGHT_M = 0.216", "Kinematics J2 height = 0.216 m (with 34 mm foot rails)"),
    ("Control/firmware/kinematics.py", "UPPER_ARM_LEN_M = 0.180", "Kinematics upper arm length = 0.180 m"),
    ("Control/firmware/kinematics.py", "FOREARM_LEN_M = 0.180", "Kinematics forearm length = 0.180 m"),
    ("Control/ros2/armothy_bringup/urdf/armothy_ur_coaxial_6dof.urdf.xacro", 'name="j2_z" value="0.216"', "URDF 6-DOF J2 height = 0.216 m"),
    ("Control/ros2/armothy_bringup/sim/armothy_ur_coaxial_6dof.xml", 'body name="base_link" pos="0 0 0.034"', "MuJoCo 6-DOF base_link foot-rail lift = +0.034 m"),
    ("Control/ros2/armothy_bringup/sim/armothy_workbench.xml", 'body name="base_link" pos="0 0 0.034"', "MuJoCo workbench base_link foot-rail lift = +0.034 m"),
    ("Control/ros2/armothy_bringup/sim/armothy_workbench.xml", 'range="-1.5708 1.5708"', "MuJoCo workbench J2 pitch limit = +/-90 deg"),
    ("Control/web-portal/frontend/src/components/Arm3DViewport.tsx", "position={[0, 0.034, 0]}", "React 3D foot-rail lift = +0.034 m"),
    ("Control/web-portal/frontend/src/components/Arm3DViewport.tsx", "position={[0, 0.18, 0]}", "React 3D distal J3 face at 0.180 m"),
]


def main() -> int:
    ap = argparse.ArgumentParser(description="Verify locked Armothy mechanical & pinout specs across all layers")
    ap.add_argument("--json", action="store_true", dest="as_json")
    args = ap.parse_args()

    results = []
    for rel, needle, desc in CHECKS:
        p = REPO_ROOT / rel
        ok = p.exists() and needle in p.read_text(encoding="utf-8")
        results.append({"file": rel, "description": desc, "ok": ok})

    all_ok = all(r["ok"] for r in results)
    if args.as_json:
        print(json.dumps({"all_ok": all_ok, "checks": results}, indent=2))
    else:
        for r in results:
            print(f"[{'PASS' if r['ok'] else 'FAIL'}] {r['description']} ({r['file']})")
        print(f"\nSpec sync: {'CLEAN' if all_ok else 'DRIFT DETECTED'}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
