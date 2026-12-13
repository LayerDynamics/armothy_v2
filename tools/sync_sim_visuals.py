#!/usr/bin/env python3
"""Install native Fusion tessellation as shared URDF/MuJoCo visual assets.

Mesh coordinates are millimeters in the target link's local frame. Collision
primitives and their masses remain separate from the native visual surfaces.
"""
import argparse
import hashlib
import json
import struct
from pathlib import Path
import xml.etree.ElementTree as ET
from collections import Counter

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BRINGUP = ROOT / 'Control/ros2/armothy_bringup'
LINKS = ['base_link', 'j1_turret_link', 'j2_upper_arm_link', 'j3_forearm_link',
         'j4_wrist1_link', 'j5_wrist2_link', 'j6_tool_flange_link',
         'gripper_left_jaw_link', 'gripper_right_jaw_link']
BODIES = ['base_link', 'j1_turret', 'j2_upper_arm', 'j3_forearm', 'j4_wrist1',
          'j5_wrist2', 'j6_tool', 'gripper_jaw_left', 'gripper_jaw_right']
# Current native compact joint-frame translations in CAD millimeters. CAD floor is -34 mm.
PIVOTS = np.array([[0, 0, 0], [0, 0, 114], [0, 40, 182], [0, 8.7, 362],
                   [0, -27.7, 542], [0, -45, 685], [0, -15.5, 728],
                   [0, -15.5, 728], [0, -15.5, 728]])

# CAD root-space orientations of each link at mechanical zero.
HOME_ROTATIONS = [np.eye(3) for _ in LINKS]
for _index in range(4, len(LINKS)):
    HOME_ROTATIONS[_index] = np.diag([-1., -1., 1.])


def child_frame(index):
    parent = HOME_ROTATIONS[index - 1]
    xyz = parent.T @ (PIVOTS[index] - PIVOTS[index - 1]) / 1000
    rotation = parent.T @ HOME_ROTATIONS[index]
    return xyz, rotation


def owner(path, overrides=None):
    """Assign CAD occurrences by their named mechanical mounting side.

    Internal transmission surfaces follow their containing link; this visual
    model does not simulate individual planet/sun gear rotation.
    """
    name = path.split('+')[1] if '+' in path else path
    if path.startswith('Base:'):
        return 0
    if path.startswith('Electronics:'):
        return 2 if 'ADXL345_0x1D_Upper_Arm' in name else 0
    if path.startswith('Grip:'):
        return 7 if 'Jaw_Left' in name else 8 if 'Jaw_Right' in name else 6
    if path.startswith('Hardware:'):
        matches = [(prefix, link) for prefix, link in (overrides or {}).items()
                   if path == prefix or path.startswith(prefix + '+')]
        if matches:
            return max(matches, key=lambda pair: len(pair[0]))[1]
        if name.startswith('J') and name[1:2] in '123456':
            return int(name[1]) - 1
        if name.startswith('Gripper_'):
            return 6
        if name.startswith('Plinth_and_Joint_Fasteners'):
            return 0
    if path.startswith('Segment:'):
        if 'Upper_Arm_Hollow_Tube' in name:
            return 2
        if 'Forearm_Hollow_Tube' in name:
            return 3
        if name.startswith('J') and name[1:2] in '123456':
            joint = int(name[1])
            moving = ('Rotating', 'Turret', 'Tool_Flange', 'Encoder_Disk', 'Output_Carrier')
            if any(word in name for word in moving):
                return joint
            if ('Right_Yellow_Cap' in name and joint in (2, 4)) or ('Left_Yellow_Cap' in name and joint == 3):
                return joint
            if '24T_Planet' in name and joint == 1:
                return 1
            return joint - 1
    raise ValueError('No reviewed link ownership for ' + path)


def rigid_hardware_owners(inventory):
    """Use actual active rigid attachments for hardware on a moving side."""
    result = {}
    edges = []
    for joint in inventory['joints']:
        if joint.get('kind') != 0 or joint.get('suppressed', False):
            continue
        one, two = joint.get('occurrenceOne'), joint.get('occurrenceTwo')
        if one and two:
            edges.append((one, two))
    for _ in range(len(edges) + 1):
        changed = False
        for one, two in edges:
            for hardware, target in ((one, two), (two, one)):
                if not hardware.startswith('Hardware:'):
                    continue
                if target.startswith('Hardware:'):
                    known = [prefix for prefix in result
                             if target == prefix or target.startswith(prefix + '+')]
                    if not known:
                        continue
                    link = owner(target, result)
                else:
                    link = owner(target)
                if hardware in result and result[hardware] != link:
                    raise ValueError('Conflicting native rigid ownership for ' + hardware)
                if hardware not in result:
                    result[hardware] = link
                    changed = True
        if not changed:
            break
    return result


def body_coverage(occurrences, inventory=False):
    pairs = Counter((o['path'], body if inventory else body['name'])
                    for o in occurrences for body in o['bodies'])
    if any(count != 1 for count in pairs.values()):
        raise ValueError('Duplicate native occurrence/body pairs')
    return pairs


def install_all(manifest_path):
    manifest = json.loads(manifest_path.read_text())
    if not manifest['complete']:
        raise ValueError('Native export is incomplete')
    inventory = json.loads(Path(manifest['inventory']).read_text())
    if inventory['source_state'] != manifest['source_state'] or inventory.get('modified', True):
        raise ValueError('Native inventory must match the unchanged saved source')
    ownership = rigid_hardware_owners(inventory)
    for index in range(1, 7):
        joint = next(j for j in inventory['joints'] if j['name'].startswith(f'J{index} ') and j['kind'] == 1)
        frame = np.asarray(joint['transform_cm']).reshape(4, 4)
        # A revolute datum may slide along its own axis without changing
        # motion. J1's existing simulation datum is 11 mm below Fusion's
        # native origin on the same +Z axis; retain this equivalent datum.
        delta = frame[:3, 3] * 10 - PIVOTS[index]
        if not np.allclose(np.cross(delta, frame[:3, 2]), 0, atol=0.001):
            raise ValueError(f'Native J{index} datum changed; reconcile the shared kinematics before installation')
    occurrences = []
    for filename in manifest['files']:
        data = json.loads(Path(filename).read_text())
        if data['source_state'] != manifest['source_state']:
            raise ValueError('Mixed native source states')
        occurrences.extend(data['occurrences'])
    expected_bodies = body_coverage(inventory['occurrences'], True)
    if body_coverage(occurrences) != expected_bodies:
        raise ValueError('Native body coverage differs from inventory')
    assets = BRINGUP / f'meshes/fusion_v{inventory["version"]}'
    assets.mkdir(parents=True, exist_ok=True)
    records = []
    for occurrence in occurrences:
        link = owner(occurrence['path'], ownership)
        transform = np.asarray(occurrence['matrix_cm']).reshape(4, 4)
        transform[:3, 3] *= 10
        for body in occurrence['bodies']:
            vertices = np.asarray(body['positions_mm']).reshape(-1, 3)
            # Explicit components avoid an Apple Accelerate matmul FPE warning.
            world = np.stack([sum(vertices[:, k] * transform[row, k] for k in range(3))
                              + transform[row, 3] for row in range(3)], axis=1)
            vertices = (world - PIVOTS[link]) @ HOME_ROTATIONS[link]
            if not np.isfinite(vertices).all():
                raise ValueError('Non-finite native vertices')
            key = hashlib.sha256((occurrence['path'] + '/' + body['name']).encode()).hexdigest()[:16]
            path = assets / f'{LINKS[link]}_{key}.stl'
            write_stl(path, vertices, body['indices'])
            records.append(dict(file=str(path.relative_to(BRINGUP)), link=link,
                                occurrence=occurrence['path'], body=body['name'],
                                rgba=body['rgba'] or [0.13, 0.14, 0.16, 1],
                                triangles=len(body['indices']) // 3,
                                source_world_sample_mm=world[0].tolist(),
                                link_local_sample_mm=vertices[0].tolist(),
                                sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    if Counter((r['occurrence'], r['body']) for r in records) != expected_bodies:
        raise ValueError('Installed mesh body coverage differs from native inventory')
    ET.register_namespace('xacro', 'http://www.ros.org/wiki/xacro')
    urdf = BRINGUP / 'urdf/armothy_ur_coaxial_6dof.urdf.xacro'
    tree = ET.parse(urdf, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    for index, name in enumerate(LINKS):
        link = tree.find(f".//link[@name='{name}']")
        for visual in list(link.findall('visual')):
            link.remove(visual)
        if index in range(1, 7):
            joint = next(j for j in tree.findall('joint') if j.find('child').get('link') == name)
            delta, rotation = child_frame(index)
            joint.find('origin').set('xyz', ' '.join(f'{v:.9g}' for v in delta))
            joint.find('origin').set('rpy', '0 0 3.141592653589793' if index == 4 else '0 0 0')
        for record in (r for r in records if r['link'] == index):
            visual = ET.SubElement(link, 'visual')
            ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh', filename='package://armothy_bringup/' + record['file'],
                          scale='0.001 0.001 0.001')
            ET.SubElement(ET.SubElement(visual, 'material', name=Path(record['file']).stem), 'color',
                          rgba=' '.join(map(str, record['rgba'])))
    for name, value in [('j4_to_j5_y', '.0173'), ('j4_to_j5_z', '.143'), ('j5_to_j6_z', '.043')]:
        tree.find(f".//{{http://www.ros.org/wiki/xacro}}property[@name='{name}']").set('value', value)
    ET.indent(tree, space='  ')
    tree.write(urdf, encoding='unicode', xml_declaration=True)
    for filename in ('armothy_ur_coaxial_6dof.xml', 'armothy_workbench.xml'):
        target = BRINGUP / 'sim' / filename
        tree = ET.parse(target, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
        asset = tree.find('asset')
        for mesh in list(asset.findall('mesh')):
            if mesh.get('name', '').startswith('fusion_'):
                asset.remove(mesh)
        for index, name in enumerate(BODIES):
            body = tree.find(f".//body[@name='{name}']")
            if index in range(1, 7):
                delta, rotation = child_frame(index)
                body.set('pos', ' '.join(f'{v:.9g}' for v in delta))
                body.set('quat', '0 0 0 1' if index == 4 else '1 0 0 0')
            for geom in list(body.findall('geom')):
                if geom.get('name', '').startswith('fusion_'):
                    body.remove(geom)
                else:
                    geom.set('rgba', '0 0 0 0')
                    geom.set('group', '3')
            for record in (r for r in records if r['link'] == index):
                name = 'fusion_' + Path(record['file']).stem
                ET.SubElement(asset, 'mesh', name=name, file='../' + record['file'],
                              scale='0.001 0.001 0.001', inertia='shell')
                ET.SubElement(body, 'geom', name=name, type='mesh', mesh=name,
                              rgba=' '.join(map(str, record['rgba'])), contype='0', conaffinity='0', mass='0', group='1')
        ET.indent(tree, space='  ')
        tree.write(target, encoding='unicode')
    provenance = dict(lineage=inventory['lineage'], version=inventory['version'],
                      source_state=manifest['source_state'], units='mm', cad_floor_z_mm=-34,
                      pivots_cad_mm=PIVOTS.tolist(), home_rotations=[r.tolist() for r in HOME_ROTATIONS],
                      occurrences=len(occurrences), meshes=records,
                      native_joints=inventory['joints'],
                      datum_note='J1 simulation datum is 11 mm below the native origin on the same +Z axis; revolute motion is identical.',
                      limitations=['Visual surfaces only; collision proxies and masses are not CAD-qualified.',
                                   'Individual internal transmission gears are not independently simulated.'])
    (assets / 'manifest.json').write_text(json.dumps(provenance, indent=2))
    print(json.dumps({'occurrences': len(occurrences), 'meshes': len(records), 'manifest': str(assets / 'manifest.json')}))


def write_stl(path, vertices, indices):
    triangles = vertices[np.asarray(indices).reshape(-1, 3)]
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    normals /= np.where(lengths > 0, lengths, 1)[:, None]
    with path.open('wb') as stream:
        stream.write(b'Armothy native Fusion visual'.ljust(80, b'\0'))
        stream.write(struct.pack('<I', len(triangles)))
        for normal, triangle in zip(normals, triangles):
            stream.write(struct.pack('<12fH', *normal, *triangle.flatten(), 0))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument("--manifest", type=Path, required=True)
    install_all(parser.parse_args().manifest)
