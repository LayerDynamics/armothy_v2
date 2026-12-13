"""Build the seven-axis MuJoCo workbench from the canonical saved Fusion fork."""
import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from sync_sim_visuals import BRINGUP, body_coverage, owner, write_stl

BODIES = ['base_link','j1_turret','j2_upper_arm','j3_upper_roll','j4_forearm',
          'j5_wrist1','j6_wrist2','j7_tool','gripper_jaw_left','gripper_jaw_right']


def link(path):
    # Legacy J3..6 part numbers refer to J4..7 after insertion of the roll.
    if '+J3_Roll_' in path:
        return 2 if any(k in path for k in ('Lower_Housing','NEMA17','GT2_18T_Sun')) else 3
    if '+J3_Stationary_' in path or path.startswith('Hardware:1+J3_'):
        return 3
    if path.startswith('Segment:1+J3_') and owner(path)==2:
        return 3
    old = owner(path)
    return old+int(old>=3)


def build(manifest):
    export = json.loads(manifest.read_text())
    inv = json.loads(Path(export['inventory']).read_text())
    if (not export['complete'] or inv['modified'] or inv['source_state']!=export['source_state']
            or inv['lineage']!='urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA'
            or inv['version']!=22 or inv['units']!='mm'):
        raise ValueError('Expected saved canonical v22 assembly')
    occ = []
    for file in export['files']:
        batch = json.loads(Path(file).read_text())
        if batch['source_state']!=inv['source_state'] or batch['units']!='mm':
            raise ValueError('Mixed export')
        occ.extend(batch['occurrences'])
    if body_coverage(occ)!=body_coverage(inv['occurrences'],True):
        raise ValueError('Incomplete assembly')
    arm = ET.parse(BRINGUP/'sim/armothy_ur_coaxial_6dof.xml')
    arm.getroot().set('model','Armothy_Fusion_fork_v22')
    bodies = [arm.find(f".//body[@name='{n}']") for n in BODIES]
    asset = arm.find('asset')
    for e in list(asset.findall('mesh')):
        if e.get('name').startswith('fusion_'):
            asset.remove(e)
    for b in bodies:
        for geom in list(b.findall('geom')):
            if geom.get('group')=='1':
                b.remove(geom)
    pivots = [np.zeros(3)]
    def fmt(arr):
        return ' '.join(f'{x:.10g}' for x in arr)
    for i in range(1,8):
        j, = [j for j in inv['joints'] if j['kind']==1 and not j['suppressed']
              and j['name'].startswith(f'J{i} ')]
        if abs(j['rotationValue'])>1e-7 or j['rotationAxis']!=2:
            raise ValueError(j['name'])
        frame = np.asarray(j['transform_cm']).reshape(4,4)
        pivots.append(frame[:3,3]*10)
        bodies[i].set('pos',fmt((pivots[i]-pivots[i-1])/1000))
        bodies[i].set('quat','1 0 0 0')
        joint = bodies[i].find('joint')
        # Keep the controller convention for positive tool roll (-Y).
        joint.set('axis',fmt(frame[:3,2]*(-1 if i==7 else 1)))
        joint.set('range',fmt([j['rotationLimits'][k+'Value'] for k in ('minimum','maximum')]))
    pivots.extend([pivots[7],pivots[7]])
    # Place sites at the module origins. Chip offsets and real mounting remain unmeasured.
    for index,site,part in [(0,'imu_base_site','ADXL345_0x53_Base'),(2,'imu_upper_arm_site','ADXL345_0x1D_Upper_Arm')]:
        module, = [o for o in occ if part in o['path']]
        T = np.asarray(module['matrix_cm']).reshape(4,4)
        ref = bodies[index].find(f"site[@name='{site}']")
        ref.set('pos',fmt((T[:3,3]*10-pivots[index])/1000))
        ref.set('xyaxes',fmt(T[:3,:2].T.flatten()))
    dest = BRINGUP/'meshes/fusion_fork_v22'
    dest.mkdir(exist_ok=True)
    records = []
    meshes = {}
    for o in occ:
        path = o['path']
        index = link(path)
        frame = np.asarray(o['matrix_cm']).reshape(4,4)
        for body in o['bodies']:
            key = hashlib.sha256((path+'/'+body['name']).encode()).hexdigest()[:16]
            xyz = np.asarray(body['positions_mm']).reshape(-1,3)
            world = np.einsum('ij,nj->ni',frame[:3,:3],xyz)+frame[:3,3]*10
            vertices = world-pivots[index]
            target = dest/(key+'.stl')
            write_stl(target,vertices,body['indices'])
            meshes[key] = index
            name = 'native_'+key
            ET.SubElement(asset,'mesh',name=name,file='../meshes/fusion_fork_v22/'+target.name,
                          scale='0.001 0.001 0.001',inertia='shell',maxhullvert='64')
            ET.SubElement(bodies[index],'geom',type='mesh',name=name,mesh=name,mass='0',group='1',
                          contype='0',conaffinity='0',rgba=fmt(body['rgba'] or [.13,.14,.16,1]))
            records.append(dict(key=key,occurrence=path,body=body['name'],parent=BODIES[index],
                                bounds_mm=[world.min(0).tolist(),world.max(0).tolist()],
                                sha256=hashlib.sha256(target.read_bytes()).hexdigest()))
    hulls = dict(base_plinth_col='Base_Plinth_Tub',j1_turret_ring_col='J2_Ring_Barrel',
                 j2_rot_drum_col='J2_Rotating_Shoulder_Drum',j3_rot_drum_col='J3_Rotating_Elbow_Drum',
                 j5_wrist_base_col='J6_Rear_Motor_Cap',j6_main_case_col='J6_Main_Housing',
                 j6_flange_col='J6_Tool_Flange_Plate',gripper_housing_col='Gripper_Housing',
                 j3_roll_cartridge='J3_Roll_Lower_Housing',jaw_l='Gripper_Grooved_Jaw_Left',
                 jaw_r='Gripper_Grooved_Jaw_Right')
    for i in range(2,6):
        for part in ('Motor_Housing','Ring_Barrel'):
            hulls[f'j{i}_{part.lower()}_col']=f'J{i}_{part}'
    def native(label):
        key, = [r['key'] for r in records if r['occurrence'].endswith('+'+label+':1') or r['body']==label]
        return key
    for geom in arm.findall(".//geom[@group='3']"):
        name = geom.get('name')
        # A single convex hull around the rack and finger fills the open jaw.
        # The finger envelope is 7 x 16 mm, with the end at -111.5 mm.
        if name in ('jaw_l','jaw_r'):
            geom.set('size','0.0035 0.02325 0.008')
            geom.set('pos',('-' if name=='jaw_l' else '')+'0.0235 -0.08825 0')
            continue
        key = native(hulls[name]) if name in hulls else geom.get('mesh')[-16:]
        next(b for b in bodies if geom in b).remove(geom)
        for attr in ('size','pos','quat'):
            geom.attrib.pop(attr,None)
        geom.set('type','mesh')
        geom.set('mesh','native_'+key)
        bodies[meshes[key]].append(geom)
    for label in ('Base_Plinth_Top_Deck_J1_Housing','J3_Roll_Upper_Output_Cap','Forearm_Hollow_Tube',
                  'Gripper_Front_Retaining_Faceplate'):
        key = native(label)
        ET.SubElement(bodies[meshes[key]],'geom',name=label+'_col',type='mesh',mesh='native_'+key,
                      mass='0',group='3',rgba='0.2 0.75 0.35 0.45')
    ET.indent(arm,space='  ')
    arm.write(BRINGUP/'sim/armothy_fork_v22.xml',encoding='unicode')
    data = {k:inv[k] for k in ('lineage','version','source_state','units')}
    data.update(pivots_mm=np.array(pivots).tolist(),meshes=records)
    (dest/'manifest.json').write_text(json.dumps(data,indent=2))
    print(len(occ),len(records))


if __name__=='__main__':
    build(Path(sys.argv[1]))
