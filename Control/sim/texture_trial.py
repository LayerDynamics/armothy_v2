"""OH3 counterfactual illumination benchmark. No projector exists on these boards.

Compare host matching on identical geometry with and without ideal projected
contrast. The illumination path tests geometric shadows only. Assumes diffuse
return, no ambient washout, no optical blur beyond bilinear pattern sampling.
"""
import argparse
from pathlib import Path
import json
import cv2
import numpy as np
import mujoco as mj
from workbench_vision import Workbench, vision_plant, H4_MACRO, transform
from fusion import Stereo
from stream import Record, LEFT, RIGHT, VALID, MIDPOINT


def distances(plant, origin, rays):
    ids = np.empty(len(rays), np.int32)
    depth = np.empty(len(rays))
    for start in range(0, len(ids), 8192):
        s = slice(start, start+8192)
        mj.mj_multiRay(plant.model, plant.data, origin, rays[s].ravel(),
                       np.array([1,1,1,0,0,0], np.uint8), True, -1,
                       ids[s], depth[s], None, len(ids[s]), 3.01)
    return ids, depth


def illuminate(bench, name, pattern):
    p = bench.plant
    cam = p.data.cam(name)
    image, mask = bench.cast(name)
    rays = np.einsum('ij,nj->ni',transform(cam, True)[:3,:3],bench.rays[name].reshape(-1,3))
    ids, depth = distances(p, cam.xpos, rays)
    xyz = cam.xpos + rays * depth[:,None]
    pose = bench.cal['base_from_left']
    origin = (p.data.cam('overhead_cam').xpos + p.data.cam('overhead_right_cam').xpos)/2
    valid = np.flatnonzero(depth > 0)
    delta = xyz[valid] - origin
    length = np.linalg.norm(delta, axis=1)
    hit, first = distances(p, origin, delta / length[:,None])
    lit = (hit == ids[valid]) & (abs(first-length) < 1e-5)
    pixel = np.einsum('ni,ij,kj->nk',delta,pose[:3,:3],bench.cal['K_left'])
    uv = np.full((image.size,2), -1, np.float32)
    uv[valid[lit]] = pixel[lit,:2] / pixel[lit,2:]
    incident = cv2.remap(pattern, uv.reshape(*image.shape,2), None, cv2.INTER_LINEAR)
    return image, mask, incident, xyz.reshape(*image.shape,3)*1000, ids.reshape(image.shape)


def evaluate(bench, seed=7):
    pattern = np.random.default_rng(seed).integers(2, size=(480,640), dtype='u1')*115
    views = [illuminate(bench, name, pattern) for name in ('overhead_cam','overhead_right_cam')]
    cal = bench.cal
    pose = cal['base_from_left']
    target = views[0][4] == bench.vial
    truth = views[0][3]
    out = dict(target=target, truth=truth)
    stats = {}
    for level, gain in [('passive',0), ('low',.1), ('high',1)]:
        imgs = [np.clip(im.astype(float) + gain*inc, 0, 255).astype('u1')
                for im, _, inc, _, _ in views]
        out[level] = np.stack(imgs)
        pair = [Record(kind, VALID|MIDPOINT, cal['device'], 1, 1, 1, 1000, 50,
                       cal['revision'], im.tobytes()) for kind, im in zip((LEFT, RIGHT),imgs)]
        for alg in ('bm','sgbm'):
            key = level+'_'+alg
            pts, _ = Stereo(dict(cal,matcher=alg)).reconstruct(pair, views[0][1])
            error = np.linalg.norm(np.einsum('...i,ji->...j',pts,pose[:3,:3]) + pose[:3,3] - truth, axis=-1)
            out[key] = error
            e = error[target & np.isfinite(error)]
            stats[key] = dict(visible=int(target.sum()), valid=len(e),
                              within_5mm=int((e<=5).sum()), over_25mm=int((e>25).sum()),
                              p95_mm=float(np.percentile(e,95)) if len(e) else None)
    return stats, out


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pose', type=Path, help='Optional saved workbench q array')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--seed', type=int, default=7)
    args = parser.parse_args()
    b = Workbench(vision_plant(H4_MACRO), wrist_profile=H4_MACRO)
    if args.pose:
        with np.load(args.pose) as data:
            b.plant.data.qpos[:] = data['q']
    mj.mj_forward(b.plant.model,b.plant.data)
    report, arrays = evaluate(b,args.seed)
    if args.output:
        with args.output.open('xb') as dest:
            np.savez_compressed(dest, **arrays, report=json.dumps(report))
    print(json.dumps(report,allow_nan=False))
