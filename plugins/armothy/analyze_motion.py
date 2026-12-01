"""Summarize retained native motion evidence without changing the source record."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import uuid

from geometry import wrapped_degrees
from policy import diagnostic_path,configure_environment


def read_run(path):
    root=diagnostic_path()
    path=Path(path).resolve()
    if not path.is_relative_to(root):raise ValueError('Motion input must be retained native diagnostic evidence')
    data=json.loads(path.read_text())
    if 'native_result_path' in data:
        retained=Path(data['native_result_path']).resolve()
        if not retained.is_relative_to(root):raise ValueError('Native job path escapes diagnostic evidence')
        raw=retained.read_bytes()
        if hashlib.sha256(raw).hexdigest()!=data['native_result_sha256']:raise RuntimeError('Retained native job record changed')
        data=json.loads(raw)[data['native_result_field']]
    if 'samples_path' in data:
        samples=Path(data['samples_path']).resolve()
        if not samples.is_relative_to(root):raise ValueError('Samples path escapes diagnostic evidence')
        raw=samples.read_bytes()
        if hashlib.sha256(raw).hexdigest()!=data['samples_sha256']:raise RuntimeError('Native samples file changed')
        rows=json.loads(raw)['samples']
    else:rows=data['samples']
    if len(rows)!=data['sample_count']:raise RuntimeError('Native sample count differs')
    return data,rows


def summarize(path):
    data,rows=read_run(path);poses=[];errors=[];wrapped_legacy=[];pairs={};clearances={};datums={}
    for row in rows:
        pose={t['joint']['name']:t['requested_deg'] for t in row['targets']};poses.append(pose)
        for target in row['targets']:
            name=target['joint']['name'];basis=target.get('datum','legacy unspecified joint coordinate')
            if name in datums and datums[name]!=basis:errors.append({'pose':row['index'],'reason':'inconsistent angle reference','joint':name})
            datums[name]=basis
            error=wrapped_degrees(target['observed_deg']-target['requested_deg'])
            if abs(error)>1e-5:errors.append({'pose':row['index'],'target':target,'wrapped_error_deg':error})
        for link in row['motion_links']:
            if abs(link['error_deg'])>1e-5:errors.append({'pose':row['index'],'motion_link':link})
        for joint in row['measured_joint_rotations']:
            if abs(joint['wrapped_error_deg'])>1e-4:errors.append({'pose':row['index'],'measured_rotation':joint})
        for measurement in row.get('measurements',[]):
            label=(measurement['one']['occurrence'],measurement['two']['occurrence'])
            previous=clearances.get(label)
            if previous is None or measurement['value']<previous['measurement']['value']:
                clearances[label]={'pose':pose,'sample':row['index'],'measurement':measurement}
        for hit in row.get('interference',{}).get('findings',[]):
            key=tuple(sorted(hit['scope_body_indices']))
            pair=pairs.setdefault(key,{'one':hit['one'],'two':hit['two'],'samples':[],
                'maximum_volume_mm3':0,'classification':hit['classification'],'reason':hit.get('reason')})
            pair['samples'].append(row['index'])
            if hit['volume_mm3']>pair['maximum_volume_mm3']:
                pair.update(maximum_volume_mm3=hit['volume_mm3'],maximum_pose=pose)
    for failure in data['motion_failures']:
        # Preserve an older handler's false failure when Fusion represented a
        # requested negative angle as its equivalent positive 360-degree wrap.
        # Accept only after independently checking that exact recorded sample.
        if failure.get('reason')=='requested joint angle did not survive recompute':
            row=rows[failure['pose']]
            target=next(t for t in row['targets'] if t['joint']['name']==failure['joint'])
            delta=target['observed_deg']-target['requested_deg']
            if abs(delta)>1e-5 and abs(wrapped_degrees(delta))<1e-5:
                wrapped_legacy.append(dict(failure,raw_coordinate_difference_deg=delta));continue
        errors.append(failure)
    j1_names=('J1 Base Yaw (6 to 1)','J1 base yaw')
    j2_names=('J2 Shoulder Pitch (16 to 1)','J2 shoulder pitch')
    def _pick(p,names):
        for n in names:
            if n in p:return p[n]
        return None
    covered={(_pick(p,j1_names),_pick(p,j2_names)) for p in poses}
    expected={
        'J1_1deg':{(a,0) for a in range(-180,181)},
        'J2_1deg':{(0,a) for a in range(-90,91)},
        'combined_15deg':set(itertools.product(range(-180,181,15),range(-90,91,15)))}
    coverage={name:{'complete':wanted<=covered,'covered':len(wanted&covered),'required':len(wanted),
        'missing':sorted(wanted-covered)} for name,wanted in expected.items()}
    return {'input':str(path),'input_sha256':hashlib.sha256(Path(path).read_bytes()).hexdigest(),
        'source':data.get('source'),'scope':data.get('scope'),'sample_count':len(rows),
        'angle_references':datums,
        'coverage':coverage,'motion_checks_pass':not errors,'motion_errors':errors,
        'legacy_wrapped_coordinate_reports':wrapped_legacy,'minimum_clearances':list(clearances.values()),
        'overlap_pairs':sorted(pairs.values(),key=lambda p:p['maximum_volume_mm3'],reverse=True),
        'overlap_pair_count':len(pairs),'restored':data['restored'],
        'geometry_accepted':False,'continuous_collision_proof':False,'physical_motion_qualified':False,
        'limitations':'Overlap pairs require mechanical review. Equivalent angular coordinates are compared modulo 360 degrees; no unwrapped physical travel or cable-twist assertion.'}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('results',nargs='+',type=Path);args=parser.parse_args()
    configure_environment();reports=[summarize(p) for p in args.results]
    destination=diagnostic_path('analysis/motion-'+uuid.uuid4().hex+'.json');destination.parent.mkdir(exist_ok=True)
    destination.write_text(json.dumps({'runs':reports},indent=2))
    print(json.dumps({'report':str(destination),'runs':[{k:r[k] for k in
        ('input','sample_count','motion_checks_pass','overlap_pair_count','restored')} for r in reports]},indent=2))


if __name__=='__main__':main()
