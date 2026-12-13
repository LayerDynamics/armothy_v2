"""Offline OH4/H4 task trials. Never connect to a robot or transmit commands."""
import argparse
from pathlib import Path
import json
import numpy as np

from h4_place import run, UncertainGrip
from workbench_vision import feedback_frames_mm
from vial_stereo import check_vial_ranges

# Target offset, green distractor position, requested tray slot (all mm), test fault.
CASES = {
    'left_slot': ((-4,-6),(-103,-254),(196,-240,8),None),
    'right_slot': ((4,-6),(-100,-222),(244,-240,8),None),
    'lost_view': ((3,-4),(-103,-254),(196,-240,8),'blackout'),
    'range_bias': ((3,-4),(-103,-254),(196,-240,8),'bias'),
    'sort_red': ((-4,-6),(-103,-254),(196,-240,8),None),
    'sort_green': ((-4,-6),(-103,-254),(244,-240,8),None),
}


class Challenge:
    def __init__(self, case):
        self.name = case
        self.offset,self.green,self.slot,self.fault = CASES[case]
        self.evidence = {}

    def prepare(self,bench,tracker):
        # Only fixture setup and post-run scoring access distractor coordinates.
        model = bench.plant.model
        self.addr = int(model.joint('vial_green_free').qposadr[0])
        model.qpos0[self.addr:self.addr+2] = np.asarray(self.green)/1000
        if self.name.startswith('sort_'):
            tracker.color = None
        if self.name=='sort_green':
            ids=[model.geom(f'vial_{c}_geom').id for c in ('red','green')]
            for array in (model.geom_matid,bench.gray,bench.rgb):
                array[ids]=array[ids[::-1]]
        if self.fault == 'blackout':
            cast = tracker.view.cast
            def interrupted(name):
                image,mask = cast(name)
                if name=='oh4_rgb' and 5.5-1e-8 <= bench.plant.data.time < 5.8:
                    image = np.zeros_like(image)
                return image,mask
            tracker.view.cast = interrupted
        if self.fault == 'bias':
            cast = bench.cast
            def biased(name, **kw):
                data = cast(name, **kw)
                if name=='hand_tof':
                    data['mm'][data['status']==5] += 15
                return data
            bench.cast = biased

    def confirm(self,bench,centers):
        # Frozen hover. Estimate the target from the stereo silhouette only.
        # Check independent wrist rays before any descent. No contact or object IDs.
        sensor = feedback_frames_mm(bench.plant.read_sensors())[0] @ bench.cal['range']['wrist_from_sensor']
        grid = bench.cast('hand_tof')
        valid = (grid['status']==5)&(grid['count']==1)&(grid['sigma']<=2)
        rays = np.einsum('ij,hwj->hwi',sensor[:3,:3],bench.rays['hand_tof'])
        observed = sensor[:3,3]+rays*grid['mm'][...,None]
        observed[~valid] = np.nan
        match = check_vial_ranges(centers,sensor[:3,3],observed)
        err = match['scene_vial_range_error_mm']
        n = int(np.isfinite(err).sum())
        peak = float(np.nanmax(abs(err))) if n else None
        self.evidence = dict(hover_rays=n,hover_peak_mm=peak,hover_center_mm=centers[0].tolist())
        if n<5 or peak>8:
            raise UncertainGrip('Insufficient or conflicting vial range')

    def destination(self,color):
        if self.name.startswith('sort_'):
            return {'red':(196,-240,8),'green':(244,-240,8)}[color]
        return self.slot

    def score(self,result,a):
        drift = np.linalg.norm(a['qpos'][:,self.addr:self.addr+2]*1000-self.green,axis=1)
        if 'checks' in result:
            result['checks']['neighbor_undisturbed'] = bool(drift.max()<=1)
            result['checks']['correct_slot'] = bool(np.linalg.norm(a['vial_mm'][-1,:2]-self.slot[:2])<=5)
            result['success'] = all(result['checks'].values())
        result.update(case=self.name,slot_mm=self.slot,neighbor_drift_mm=float(drift.max()),**self.evidence)
        if self.fault:
            expected = 'RGB missing' if self.fault=='blackout' else 'Insufficient or conflicting vial range'
            phases = a['phase']
            result['expected_stop'] = bool(result.get('interruption')==expected and 9 not in phases
                and (7 in phases if self.fault=='blackout' else 1 not in phases))

    def execute(self):
        return run(*self.offset, rgb=True, challenge=self)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case',choices=CASES)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    case = Challenge(args.case)
    result,frames = case.execute()
    with args.output.open('xb') as stream:
        np.savez_compressed(stream,**frames,report=json.dumps(result,allow_nan=False))
    print(json.dumps(result,allow_nan=False))
    raise SystemExit(0 if result.get('expected_stop',result['success']) else 1)
