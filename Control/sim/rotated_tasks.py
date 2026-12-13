"""Blind footprint and yaw trials on the offline OH4/H4 workbench."""
import argparse
import json
from pathlib import Path
import numpy as np
from shape_tasks import ShapeLift, H4_MACRO, vision_plant


def dimensions(seed):
    rng = np.random.default_rng(seed)
    return rng.uniform(24, 28), rng.uniform(32, 35), rng.uniform(-12, 12)


class RotatedBox(ShapeLift):
    estimate_box = True

    def __init__(self, seed, swap=False, *, variable_height=False):
        super().__init__('box', swap)
        self.seed = seed
        self.measure_height = variable_height

    def fixture_height(self):
        return np.random.default_rng([self.seed, 77]).uniform(42., 58.) if self.measure_height else 50.

    def fixture(self):
        width, depth, degrees = dimensions(self.seed)
        p = vision_plant(H4_MACRO, rgb_oh4=True, shape_target='box', box_mm=(width, depth, self.fixture_height()))
        addr = int(p.model.joint('vial_red_free').qposadr[0])
        theta = np.radians(degrees)/2
        p.model.qpos0[addr+3:addr+7] = [np.cos(theta), 0, 0, np.sin(theta)]
        return p

    def execute(self, *, place=True, position_seed=None):
        from sequence_tasks import pickup_positions
        sites = pickup_positions(position_seed)
        result, data = super().execute(place=place, sites=sites)
        result.update(position_seed=position_seed, pickup_sites_mm=sites.tolist())
        width, depth, degrees = dimensions(self.seed)
        result.update(seed=self.seed, fixture_mm=[width, depth], fixture_deg=degrees)
        fit = result['fits'].get('box')
        result['fixture_height_mm'] = self.fixture_height()
        if fit and 'height_mm' in fit:
            result['height_error_mm'] = abs(fit['height_mm']-self.fixture_height())
        if fit and 'refined_deg' in fit:
            result['refined_error_deg'] = float(abs((fit['refined_deg']-degrees+90)%180-90))
        if fit:
            result.update(size_error_mm=float(max(abs(np.array(fit['size_mm'])-[width, depth]))),
                          yaw_error_deg=float(abs((fit['yaw_deg']-degrees+90)%180-90)))
        if len(data.get('tcp_mm', [])) > 35:
            result['alignment_mm'] = float(np.linalg.norm(data['tcp_mm'][35, :2]-data['vial_mm'][35, :2]))
        return result, data


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('seed', type=int)
    parser.add_argument('output', type=Path)
    parser.add_argument('--swap', action='store_true')
    parser.add_argument('--lift-only', action='store_true')
    parser.add_argument('--variable-height', action='store_true')
    parser.add_argument('--position-seed', type=int, help='Randomize both pickup positions independently of dimensions')
    parser.add_argument('--flat-grasp', action='store_true')
    args = parser.parse_args()
    task = RotatedBox(args.seed, args.swap, variable_height=args.variable_height)
    task.flat_grasp = args.flat_grasp
    report, data = task.execute(place=not args.lift_only, position_seed=args.position_seed)
    print(json.dumps({k: v for k, v in report.items() if k != 'landing_observations'}, allow_nan=False))
    with args.output.open('xb') as stream:
        np.savez_compressed(stream, **data, report=json.dumps(report, allow_nan=False))
    raise SystemExit(0 if report['success'] else 1)
