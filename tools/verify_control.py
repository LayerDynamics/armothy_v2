#!/usr/bin/env python3
"""One-command verification runner for the entire Armothy control, sim, ROS 2, and web stack."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import py_compile
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET

REPO_ROOT = Path(__file__).resolve().parents[1]
VENV_PY = REPO_ROOT / ".armothy-runtime" / "venv" / "bin" / "python"
PY = str(VENV_PY if VENV_PY.exists() else Path(sys.executable))


def run_step(name: str, cmd: list[str], cwd: Path, env: dict[str, str] | None = None) -> dict:
    t0 = time.monotonic()
    merged_env = os.environ.copy()
    merged_env["PYTHONDONTWRITEBYTECODE"] = "1"
    if env:
        merged_env.update(env)
    proc = subprocess.run(cmd, cwd=str(cwd), env=merged_env, capture_output=True, text=True)
    dt = round(time.monotonic() - t0, 2)
    tail = (proc.stderr or proc.stdout or "").strip().splitlines()[-4:]
    return {
        "name": name,
        "ok": proc.returncode == 0,
        "duration_s": dt,
        "exit_code": proc.returncode,
        "summary": " | ".join(tail),
        **({"output": proc.stdout + proc.stderr} if proc.returncode else {}),
    }


def check_xml_and_syntax() -> dict:
    t0 = time.monotonic()
    control = REPO_ROOT / "Control"
    py_files = [
        p for p in control.rglob("*.py")
        if "node_modules" not in p.parts and "__pycache__" not in p.parts
    ]
    xml_files = [
        control / "ros2/armothy_bringup/package.xml",
        control / "ros2/armothy_bringup/archive/armothy_j1_j2.urdf.xacro",
        control / "ros2/armothy_bringup/urdf/armothy_ur_coaxial_6dof.urdf.xacro",
        control / "ros2/armothy_bringup/archive/armothy_j1_j2.xml",
        control / "ros2/armothy_bringup/sim/armothy_ur_coaxial_6dof.xml",
        control / "ros2/armothy_bringup/sim/armothy_workbench.xml",
    ]
    try:
        for pf in py_files:
            py_compile.compile(str(pf), doraise=True)
        for xf in xml_files:
            ET.parse(xf)
        return {
            "name": "xml_and_syntax",
            "ok": True,
            "duration_s": round(time.monotonic() - t0, 2),
            "exit_code": 0,
            "summary": f"py_compile OK ({len(py_files)} files), XML OK ({len(xml_files)} files)",
        }
    except Exception as exc:
        return {
            "name": "xml_and_syntax",
            "ok": False,
            "duration_s": round(time.monotonic() - t0, 2),
            "exit_code": 1,
            "summary": str(exc),
        }


def check_pcb_geometry() -> dict:
    evidence = Path.home() / '.codex/artifacts/armothy/geometry-toolkit/control-tests' / uuid.uuid4().hex
    evidence.parent.mkdir(parents=True, exist_ok=True)
    return run_step('current_pcb_geometry',
        [PY, '-B', '-m', 'pytest', '-p', 'no:cacheprovider', '--basetemp', str(evidence),
         'Control/sim/test_pcb_geometry.py', 'Control/sim/test_pcb_provenance.py',
         'Control/sim/test_oh4_rgb.py', 'Control/sim/test_h4_place.py', '-q', '--tb=short'],
        cwd=REPO_ROOT)


def main() -> int:
    ap = argparse.ArgumentParser(description="Verify all Armothy control, sim, ROS 2, and web portal checks")
    ap.add_argument("--skip-frontend", action="store_true")
    ap.add_argument("--json", action="store_true", dest="as_json")
    ap.add_argument('--only-geometry', action='store_true', help='Run the same current-PCB stage used by full verification')
    args = ap.parse_args()

    results = [check_pcb_geometry()]
    if not args.only_geometry:
        results.extend([
        run_step(
            "esp32_firmware_build",
            [PY, "-m", "platformio", "run", "--environment", "esp32dev"],
            cwd=REPO_ROOT / "Control" / "esp32",
        ),
        run_step(
            "firmware_unit_tests",
            [PY, "-m", "unittest", "discover", "-s", "tests", "-v"],
            cwd=REPO_ROOT / "Control" / "firmware",
        ),
        run_step(
            "sil_cpp_pty_e2e",
            [PY, "-m", "unittest", "discover", "-s", str(REPO_ROOT / "Control" / "sim"), "-p", "test_*.py", "-v"],
            cwd=REPO_ROOT,
        ),
        run_step(
            "portal_backend_mujoco_e2e",
            [PY, "-m", "unittest", "discover", "-s", str(REPO_ROOT / "Control" / "web-portal" / "backend" / "tests"), "-p", "test_*.py", "-v"],
            cwd=REPO_ROOT,
        ),
        check_xml_and_syntax(),
        ])

    if not args.skip_frontend and not args.only_geometry:
        fe_dir = REPO_ROOT / "Control" / "web-portal" / "frontend"
        path_env = {"PATH": f"/opt/homebrew/bin:{os.environ.get('PATH', '')}"}
        results.append(run_step("frontend_tsc_vite_build", ["npm", "run", "build"], cwd=fe_dir, env=path_env))

    all_ok = all(r["ok"] for r in results)
    if args.as_json:
        print(json.dumps({"all_ok": all_ok, "checks": results}, indent=2))
    else:
        for r in results:
            tag = "PASS" if r["ok"] else "FAIL"
            print(f"[{tag}] {r['name']:26s} ({r['duration_s']:5.2f}s)  {r['summary']}")
            if r.get("output"):
                print(r["output"].rstrip())
        print(f"\nOverall: {'ALL PASSED' if all_ok else 'FAILED'}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
