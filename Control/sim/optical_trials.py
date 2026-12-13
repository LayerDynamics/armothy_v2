"""Repeat paired OH4/H4 manipulation trials. MuJoCo only, explicit output directory."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np
from camera_conditions import CameraConditions
from shape_tasks import ShapeLift


PROFILES = {
    'reference': None,
    'lit': CameraConditions(),
    'hard': CameraConditions(exposure=.6, shadow=.3, blur_px=.6, noise_dn=1.4,
                             gloss=.12, grain=.04),
    'transient': CameraConditions(obstruction_s=.15),
    'persistent': CameraConditions(obstruction_s=60.),
}


def run(shape, angle, texture, profile):
    task = ShapeLift(shape, shape != 'cylinder', prism_deg=angle)
    task.texture = texture
    task.conditions = PROFILES[profile]
    report, frames = task.execute(place=True)
    report.update(profile=profile, angle=angle, texture=texture,
                  optical_settings=asdict(task.conditions) if task.conditions else None,
                  recovered=bool(report['success'] and report['survey_attempts']>1),
                  withheld_before_approach='approach_qpos' not in frames)
    return report, frames


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--profiles', choices=PROFILES, nargs='+', default=list(PROFILES))
    parser.add_argument('--shapes', choices=['box','cylinder','hexagon'], nargs='+',
                        default=['box','cylinder','hexagon'])
    args = parser.parse_args()
    if args.output.resolve().is_relative_to(Path(__file__).resolve().parents[2]):
        parser.error('Store replay evidence outside the checkout')
    args.output.mkdir(parents=True,exist_ok=False)
    for shape in args.shapes:
        for angle,texture in ([(0,True),(10,False)] if shape=='hexagon' else [(0,True)]):
            for profile in args.profiles:
                report,frames = run(shape,angle,texture,profile)
                path = args.output/f'{profile}_{shape}_{angle}.npz'
                with path.open('xb') as f:
                    np.savez_compressed(f,report=json.dumps(report,allow_nan=False),**frames)
                print(json.dumps({k:report.get(k) for k in (
                    'shape','profile','angle','texture','success','reason','position_error_mm',
                    'placement_error_mm','survey_attempts','recovered','withheld_before_approach')}),flush=True)
