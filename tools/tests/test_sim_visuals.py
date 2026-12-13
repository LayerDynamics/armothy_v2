"""Native visual coverage, asset integrity and articulated model agreement."""
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import unittest
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
BRINGUP = ROOT / 'Control/ros2/armothy_bringup'
sys.path.insert(0, str(ROOT / 'Control/firmware'))
from kinematics import fk_6dof_frames
sys.path.insert(0, str(ROOT / 'tools'))
from sync_specs import _eval_xacro_vec3
from sync_sim_visuals import body_coverage, rigid_hardware_owners, owner


def _rpy_matrix(values):
    r,p,y=values
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]]) @ np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]]) @ np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])


class NativeVisualTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.urdf = ET.parse(BRINGUP / 'urdf/armothy_ur_coaxial_6dof.urdf.xacro').getroot()
        folders = {Path(mesh.get('filename').removeprefix('package://armothy_bringup/')).parent
                   for mesh in cls.urdf.findall('.//visual/geometry/mesh')}
        if len(folders) != 1:
            raise AssertionError('Active native mesh references span different releases')
        cls.manifest = json.loads((BRINGUP / next(iter(folders)) / 'manifest.json').read_text())
        cls.models = [mujoco.MjModel.from_xml_path(str(BRINGUP / 'sim' / filename))
                      for filename in ('armothy_ur_coaxial_6dof.xml', 'armothy_workbench.xml')]

    def test_native_coverage_hashes_scale_and_registration(self):
        records = self.manifest['meshes']
        self.assertEqual(len({r['occurrence'] for r in records}), self.manifest['occurrences'])
        self.assertIn(f'fusion_v{self.manifest["version"]}', records[0]['file'])
        self.assertTrue(self.manifest['source_state'])
        for record in records:
            raw = (BRINGUP / record['file']).read_bytes()
            self.assertEqual(hashlib.sha256(raw).hexdigest(), record['sha256'])
            self.assertEqual(len(raw), 84 + struct.unpack('<I', raw[80:84])[0] * 50)
            local = np.array(record['link_local_sample_mm'])
            rotation = np.asarray(self.manifest['home_rotations'][record['link']])
            cad = rotation @ local + self.manifest['pivots_cad_mm'][record['link']]
            np.testing.assert_allclose(cad, record['source_world_sample_mm'], atol=1e-6)
        meshes = self.urdf.findall('.//visual/geometry/mesh')
        self.assertEqual(len(meshes), len(records))
        self.assertFalse(self.urdf.findall('.//visual/geometry/box'))
        self.assertFalse(self.urdf.findall('.//visual/geometry/cylinder'))
        for mesh in meshes:
            self.assertEqual(mesh.get('scale'), '0.001 0.001 0.001')
            uri = mesh.get('filename')
            self.assertTrue(uri.startswith('package://armothy_bringup/'))
            self.assertTrue((BRINGUP / uri.removeprefix('package://armothy_bringup/')).is_file())

    def test_both_mujoco_scenes_use_all_native_visuals_without_collision_mass(self):
        for model in self.models:
            self.assertEqual(model.nmesh, len(self.manifest['meshes']))
            for index in range(model.ngeom):
                name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, index) or ''
                if name.startswith('fusion_'):
                    self.assertEqual(model.geom_contype[index], 0)
                    self.assertEqual(model.geom_conaffinity[index], 0)
                    self.assertEqual(model.geom_group[index], 1)

    def test_pivots_agree_with_native_and_fk_in_moving_poses(self):
        names = ('j1_yaw', 'j2_pitch', 'j3_pitch', 'j4_pitch', 'j5_yaw', 'j6_roll')
        bodies = ('j2_upper_arm', 'j3_forearm', 'j4_wrist1', 'j5_wrist2', 'j6_tool')
        poses = [[0] * 6, [20, 30, -45, 25, 35, -60], [-90, -45, 75, -30, -80, 40]]
        for model in self.models:
            for degrees in poses:
                data = mujoco.MjData(model)
                radians = [math.radians(v) for v in degrees]
                for name, angle in zip(names, radians):
                    data.qpos[model.joint(name).qposadr[0]] = angle
                mujoco.mj_forward(model, data)
                expected = fk_6dof_frames(radians)
                for name, position in zip(bodies, expected):
                    np.testing.assert_allclose(data.xpos[model.body(name).id], position, atol=1e-9)
                np.testing.assert_allclose(data.site_xpos[model.site('tcp_site').id], expected[-1], atol=1e-9)
                if not any(degrees):
                    for index, name in enumerate(('j1_turret',) + bodies, 1):
                        native = np.asarray(self.manifest['pivots_cad_mm'][index]) / 1000 + [0, 0, .034]
                        np.testing.assert_allclose(data.xpos[model.body(name).id], native, atol=1e-9)

    def test_urdf_and_mujoco_link_transforms_agree_when_articulated(self):
        props = {e.get('name'): float(e.get('value')) for e in self.urdf
                 if e.tag.endswith('}property')}
        angles = dict(zip(('j1_yaw', 'j2_pitch', 'j3_pitch', 'j4_pitch', 'j5_yaw', 'j6_roll'),
                          map(math.radians, (20, 30, -45, 25, 35, -60))))
        transforms = {'world': np.eye(4)}
        for joint in self.urdf.findall('joint'):
            origin = joint.find('origin')
            translation = np.eye(4)
            if origin is not None:
                translation[:3, :3] = _rpy_matrix(_eval_xacro_vec3(origin.get('rpy', '0 0 0'), props))
                translation[:3, 3] = _eval_xacro_vec3(origin.get('xyz'), props)
            rotation = np.eye(4)
            angle = angles.get(joint.get('name'), 0)
            if joint.get('type') == 'revolute':
                x, y, z = map(float, joint.find('axis').get('xyz').split())
                skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
                rotation[:3, :3] += math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)
            transforms[joint.find('child').get('link')] = transforms[joint.find('parent').get('link')] @ translation @ rotation
        model = self.models[0]
        data = mujoco.MjData(model)
        for name, angle in angles.items():
            data.qpos[model.joint(name).qposadr[0]] = angle
        mujoco.mj_forward(model, data)
        links = ('base_link', 'j1_turret_link', 'j2_upper_arm_link', 'j3_forearm_link',
                 'j4_wrist1_link', 'j5_wrist2_link', 'j6_tool_flange_link')
        bodies = ('base_link', 'j1_turret', 'j2_upper_arm', 'j3_forearm', 'j4_wrist1', 'j5_wrist2', 'j6_tool')
        for link, body in zip(links, bodies):
            native_id = model.body(body).id
            np.testing.assert_allclose(transforms[link][:3, 3], data.xpos[native_id], atol=1e-9)
            np.testing.assert_allclose(transforms[link][:3, :3], data.xmat[native_id].reshape(3, 3), atol=1e-9)

    def test_ros_install_includes_every_visual_asset(self):
        from unittest.mock import patch
        import os
        import runpy
        saved = Path.cwd()
        try:
            os.chdir(BRINGUP)
            with patch('setuptools.setup') as setup:
                runpy.run_path(str(BRINGUP / 'setup.py'))
            data_files = setup.call_args.kwargs['data_files']
        finally:
            os.chdir(saved)
        installed = {f for _, files in data_files for f in files}
        for record in self.manifest['meshes']:
            self.assertIn(record['file'], installed)

    def test_hardware_follows_actual_native_rigid_target(self):
        inventory = {'joints': [
            dict(kind=0, suppressed=False,
                 occurrenceOne='Hardware:1+J5_H2010_Logical_A_Moving:1',
                 occurrenceTwo='Segment:1+J5_Rotating_and_J6_Drum:1'),
            dict(kind=0, suppressed=False,
                 occurrenceOne='Hardware:1+J6_2GT_Pulley_Intact_Service:1',
                 occurrenceTwo='Segment:1+J6_Tool_Flange_Single_Body:1'),
            dict(kind=0, suppressed=False,
                 occurrenceOne='Hardware:1+J5_608ZZ_Outer_M8_Cartridge:1',
                 occurrenceTwo='Segment:1+J4_Rotating_and_J5_54T_Drum:1')]}
        overrides = rigid_hardware_owners(inventory)
        self.assertEqual(owner('Hardware:1+J5_H2010_Logical_A_Moving:1', overrides), 5)
        self.assertEqual(owner('Hardware:1+J6_2GT_Pulley_Intact_Service:1', overrides), 6)
        self.assertEqual(owner('Hardware:1+J5_608ZZ_Outer_M8_Cartridge:1', overrides), 4)

    def test_body_coverage_detects_missing_and_duplicate_body(self):
        expected = body_coverage([dict(path='Part:1', bodies=['Body1', 'Body2'])], True)
        partial = body_coverage([dict(path='Part:1', bodies=[dict(name='Body1')])])
        self.assertNotEqual(expected, partial)
        with self.assertRaises(ValueError):
            body_coverage([dict(path='Part:1', bodies=[dict(name='Body1'), dict(name='Body1')])])


if __name__ == '__main__':
    unittest.main()
