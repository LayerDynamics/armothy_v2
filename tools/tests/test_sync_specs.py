"""Regression tests proving tools/sync_specs.py detects cross-stack drift."""
from __future__ import annotations

import shutil
import sys
import tempfile
import unittest
import copy
from unittest.mock import patch
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "tools"))
import sync_specs  # noqa: E402


SYNC_FILES = [
    "Control/esp32/include/armothy_core.hpp",
    "Control/firmware/joints.py",
    "Control/firmware/kinematics.py",
    "Control/firmware/pi5_gpio.py",
    "Control/ros2/armothy_bringup/urdf/armothy_ur_coaxial_6dof.urdf.xacro",
    "Control/ros2/armothy_bringup/sim/armothy_ur_coaxial_6dof.xml",
    "Control/ros2/armothy_bringup/sim/armothy_workbench.xml",
    "Control/ros2/armothy_bringup/sim/armothy_fork_v22.xml",
    "Control/web-portal/frontend/src/components/Arm3DViewport.tsx",
    "Hardware/Electronics/PCB/armothy_carrier/armothy_carrier.kicad_pcb",
]


def _copy_sync_tree(tmp: Path) -> Path:
    for rel in SYNC_FILES:
        src = REPO_ROOT / rel
        dst = tmp / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
    # Full MuJoCo FK compilation uses the maintained native mesh assets.
    # Share them read-only instead of copying thousands of unchanged meshes.
    mesh_rel = "Control/ros2/armothy_bringup/meshes"
    mesh_link = tmp / mesh_rel
    mesh_link.parent.mkdir(parents=True, exist_ok=True)
    mesh_link.symlink_to(REPO_ROOT / mesh_rel, target_is_directory=True)
    return tmp


class SyncSpecsTests(unittest.TestCase):
    def test_current_repo_is_clean(self):
        results = sync_specs.run_all_checks(REPO_ROOT)
        failed = [r for r in results if not r["ok"]]
        self.assertEqual([], failed, f"Unexpected failures: {failed}")
        self.assertGreaterEqual(len(results), 40)

    def test_detects_j4_soft_limit_drift_in_cpp(self):
        with tempfile.TemporaryDirectory() as td:
            root = _copy_sync_tree(Path(td))
            p = root / "Control/esp32/include/armothy_core.hpp"
            p.write_text(p.read_text(encoding="utf-8").replace("6400,  28800, 3911,", "6400,  26000, 3911,", 1), encoding="utf-8")
            results = sync_specs.run_all_checks(root)
            failed = [r for r in results if not r["ok"]]
            self.assertTrue(any("C++ J4" in r["description"] for r in failed), failed)

    def test_detects_j3_limit_drift_in_mujoco(self):
        with tempfile.TemporaryDirectory() as td:
            root = _copy_sync_tree(Path(td))
            p = root / "Control/ros2/armothy_bringup/sim/armothy_ur_coaxial_6dof.xml"
            p.write_text(p.read_text(encoding="utf-8").replace('name="j3_roll" type="hinge" axis="0 0 1" range="-3.14159 3.14159"', 'name="j3_roll" type="hinge" axis="0 0 1" range="-2.0 2.0"', 1), encoding="utf-8")
            results = sync_specs.run_all_checks(root)
            failed = [r for r in results if not r["ok"]]
            self.assertTrue(any("MuJoCo 6-DOF J3" in r["description"] for r in failed), failed)

    def test_detects_world_z_drift_in_urdf(self):
        with tempfile.TemporaryDirectory() as td:
            root = _copy_sync_tree(Path(td))
            p = root / "Control/ros2/armothy_bringup/urdf/armothy_ur_coaxial_6dof.urdf.xacro"
            p.write_text(
                p.read_text(encoding="utf-8").replace('xyz="0 -0.0295 ${j5_to_j6_z}"', 'xyz="0 -0.0295 0.065"'),
                encoding="utf-8",
            )
            results = sync_specs.run_all_checks(root)
            failed = [r for r in results if not r["ok"]]
            self.assertTrue(any("URDF 6-DOF cumulative world Z" in r["description"] for r in failed), failed)

    def test_detects_world_z_drift_in_arm3d_viewport(self):
        with tempfile.TemporaryDirectory() as td:
            root = _copy_sync_tree(Path(td))
            p = root / "Control/web-portal/frontend/src/components/Arm3DViewport.tsx"
            p.write_text(
                p.read_text(encoding="utf-8").replace("position={[0, 0.143, -0.0173]}", "position={[0, 0.100, -0.0173]}"),
                encoding="utf-8",
            )
            results = sync_specs.run_all_checks(root)
            failed = [r for r in results if not r["ok"]]
            self.assertTrue(any("React Arm3DViewport cumulative world Z" in r["description"] for r in failed), failed)

    def test_detects_carrier_pcb_net_mismatch(self):
        with tempfile.TemporaryDirectory() as td:
            root = _copy_sync_tree(Path(td))
            p = root / "Hardware/Electronics/PCB/armothy_carrier/armothy_carrier.kicad_pcb"
            p.write_text(
                p.read_text(encoding="utf-8").replace('(net "/HOME_J4")', '(net "/HOME_J5")'),
                encoding="utf-8",
            )
            results = sync_specs.run_all_checks(root)
            failed = [r for r in results if not r["ok"]]
            self.assertTrue(any("Carrier PCB J5" in r["description"] for r in failed), failed)

    def test_detects_carrier_pcb_esp32_net_mismatch(self):
        with tempfile.TemporaryDirectory() as td:
            root = _copy_sync_tree(Path(td))
            p = root / "Hardware/Electronics/PCB/armothy_carrier/armothy_carrier.kicad_pcb"
            p.write_text(
                p.read_text(encoding="utf-8").replace('(net "/J4_STEP")', '(net "/J5_STEP")'),
                encoding="utf-8",
            )
            results = sync_specs.run_all_checks(root)
            failed = [r for r in results if not r["ok"]]
            self.assertTrue(any("Carrier PCB U1A/U1B" in r["description"] for r in failed), failed)
            self.assertTrue(any("Carrier PCB A1-A6" in r["description"] for r in failed), failed)


class H1DriftTests(unittest.TestCase):
    def mutation(self, rel, old, new, expected):
        with tempfile.TemporaryDirectory() as td:
            root = _copy_sync_tree(Path(td))
            p = root / rel
            text = p.read_text()
            self.assertIn(old, text, 'Mutation must actually change its target')
            p.write_text(text.replace(old, new, 1))
            failed = [r for r in sync_specs.run_all_checks(root) if not r['ok']]
            self.assertTrue(any(expected in r['description'] for r in failed), failed)

    def test_estop_gpio_drift(self):
        self.mutation('Control/firmware/pi5_gpio.py', 'PI5_EXT_ESTOP_PIN: int = 21',
                      'PI5_EXT_ESTOP_PIN: int = 20', 'Carrier PCB J5')

    def test_i2c_and_all_stepstick_straps_and_power_are_checked(self):
        path = REPO_ROOT / 'Hardware/Electronics/PCB/armothy_carrier/armothy_carrier.kicad_pcb'
        original = sync_specs.parse_carrier_pcb_nets(path)
        cases = [('J5', pin, 'Carrier PCB J5') for pin in ('3', '5')]
        cases += [(f'A{axis}', str(pin), 'Carrier PCB A1-A6')
                  for axis in range(1, 7) for pin in range(1, 17)]
        for ref, pin, desc in cases:
            with self.subTest(ref=ref, pin=pin):
                pads = copy.deepcopy(original)
                pads[ref][pin] = '/WRONG_NET'
                with patch.object(sync_specs, 'parse_carrier_pcb_nets', return_value=pads), \
                     patch.object(sync_specs, 'check_extended_kinematics'):
                    failed = [r for r in sync_specs.run_all_checks(REPO_ROOT) if not r['ok']]
                self.assertTrue(any(desc in r['description'] for r in failed), failed)

    def test_pcb_parser_is_independent_of_indentation(self):
        source = REPO_ROOT / 'Hardware/Electronics/PCB/armothy_carrier/armothy_carrier.kicad_pcb'
        expected = sync_specs.parse_carrier_pcb_nets(source)
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / 'reformatted.kicad_pcb'
            p.write_text(source.read_text().replace('\t', '    '))
            self.assertEqual(sync_specs.parse_carrier_pcb_nets(p), expected)
            p.write_text(' '.join(source.read_text().splitlines()))
            self.assertEqual(sync_specs.parse_carrier_pcb_nets(p), expected)

    def test_named_j1_height_drift(self):
        self.mutation('Control/firmware/kinematics.py', 'J1_AXIS_HEIGHT_ABOVE_RAILS_M = 0.114',
                      'J1_AXIS_HEIGHT_ABOVE_RAILS_M = 0.115', 'kinematics.py cumulative world Z')

    def test_urdf_lateral_offset_drift(self):
        self.mutation('Control/ros2/armothy_bringup/urdf/armothy_ur_coaxial_6dof.urdf.xacro',
                      'xyz="0 -0.0295 ${j5_to_j6_z}"', 'xyz="0 -0.0395 ${j5_to_j6_z}"', 'URDF J7 local XYZ')

    def test_urdf_axis_sign_drift(self):
        self.mutation('Control/ros2/armothy_bringup/urdf/armothy_ur_coaxial_6dof.urdf.xacro',
                      '<axis xyz="0 -1 0"', '<axis xyz="0 1 0"', 'URDF non-zero FK')

    def test_react_lateral_offset_drift(self):
        self.mutation('Control/web-portal/frontend/src/components/Arm3DViewport.tsx',
                      'position={[0, 0.143, -0.0173]}', 'position={[0.01, 0.143, -0.0173]}', 'React J6 local XYZ')

    def test_react_base_lateral_offset_drift(self):
        self.mutation('Control/web-portal/frontend/src/components/Arm3DViewport.tsx',
                      'position={[0, 0.034, 0]}', 'position={[0.01, 0.034, 0]}', 'React base XYZ')

    def test_react_axis_sign_drift(self):
        self.mutation('Control/web-portal/frontend/src/components/Arm3DViewport.tsx',
                      'rotation={[0, qRad[5], 0]}', 'rotation={[0, -qRad[5], 0]}', 'React J6 local XYZ')

    def test_nonzero_fk_detects_mujoco_axis_sign(self):
        for name,axis in [('armothy_ur_coaxial_6dof.xml','0 -1 0'),('armothy_fork_v22.xml','-0 -1 -0')]:
            with self.subTest(model=name):
                self.mutation('Control/ros2/armothy_bringup/sim/' + name,
                              f'axis="{axis}"', 'axis="0 1 0"', 'MuJoCo non-zero FK')

    def test_detects_workbench_controller_drift(self):
        self.mutation('Control/firmware/kinematics.py','-.0498, .05425','-.0398, .05425',
                      'MuJoCo non-zero FK v22')

    def test_detects_workbench_pivot_drift(self):
        self.mutation('Control/ros2/armothy_bringup/sim/armothy_fork_v22.xml',
                      'pos="0 0.0185 0.11075"', 'pos="0 0.0085 0.11075"',
                      'MuJoCo non-zero FK v22')

    def test_gripper_runtime_calibration_drift(self):
        self.mutation('Control/firmware/pi5_gpio.py', 'GRIP_HALF_STEPS_PER_MM: float = 43.24529254',
                      'GRIP_HALF_STEPS_PER_MM: float = 43.0', 'Gripper actual gearbox')

    def test_gripper_cpp_calibration_drift(self):
        self.mutation('Control/esp32/include/armothy_core.hpp', '= 43.24529254f;',
                      '= 43.0f;', 'Gripper actual gearbox')

    def test_gripper_python_ratio_drift(self):
        self.mutation('Control/firmware/joints.py', 'half_steps_per_rev: float = 4075.7728',
                      'half_steps_per_rev: float = 4096.0', 'Gripper actual gearbox')

    def test_gripper_urdf_mimic_drift(self):
        self.mutation('Control/ros2/armothy_bringup/urdf/armothy_ur_coaxial_6dof.urdf.xacro',
                      'multiplier="1.0"', 'multiplier="-1.0"', 'URDF gripper')

    def test_gripper_mujoco_equality_drift(self):
        for name in ('armothy_ur_coaxial_6dof.xml', 'armothy_fork_v22.xml'):
            with self.subTest(model=name):
                self.mutation('Control/ros2/armothy_bringup/sim/' + name,
                              'polycoef="0 1 0 0 0"', 'polycoef="0 -1 0 0 0"', 'MuJoCo gripper')

    def test_disabled_gripper_equality_is_rejected(self):
        self.mutation('Control/ros2/armothy_bringup/sim/armothy_ur_coaxial_6dof.xml',
                      'polycoef="0 1 0 0 0"', 'polycoef="0 1 0 0 0" active="false"', 'MuJoCo gripper')

    def test_gripper_react_stroke_drift(self):
        self.mutation('Control/web-portal/frontend/src/components/Arm3DViewport.tsx',
                      'Math.min(40, gripperMm)', 'Math.min(30, gripperMm)', 'React gripper')


if __name__ == "__main__":
    unittest.main()
