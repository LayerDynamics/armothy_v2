"""Separate pixel sampling, correspondence loss and depth error on the split plane.

Offline experiment only. Synthetic truth never enters the receiver.
"""
import json
from fractions import Fraction
from dataclasses import replace
import numpy as np
from benchmark_split import traverse
from fusion import register_hand, transform
from optics_replay import scene
from stream import HAND_IMAGE


def sampling_bound(width):
    """Optimistic bound for parallel axes, a flat target and square rectified pixels."""
    height = {640:480,1280:800}[width]
    # 90% of 90 x 70 bench samples spaced 10 mm apart must be in frame.
    # A rectangle covering c columns and r rows must span at least
    # (c-1)*10 and (r-1)*10 mm. Ignore occlusion and stereo borders.
    required = 5670
    pitch = min(max(Fraction(10*(c-1),width),Fraction(10*(r-1),height))
                for c in range(1,91) for r in range(1,71) if c*r>=required)
    # The 180-pixel target spans 120 mm on each axis. Count even both
    # endpoints to favor the rig. A direct sample can support one pixel.
    side = min(180,120//pitch+1)
    return dict(min_pitch_mm=float(pitch),max_hand_columns=side,
                max_direct_fraction=side**2/180**2)


def measure(points, eye, width):
    """Replay one 400 ms traverse, retaining the original 180 x 180 hand ROI."""
    camera = dict(K=[[300,0,320],[0,300,240],[0,0,1]],D=[0]*5,
                  projection='pinhole',size=[640,480],wrist_from_sensor=np.eye(4),
                  max_gap_us=5000,max_age_us=130000,max_spread_mm=20)
    mask = np.zeros((480,640),bool)
    hand = replace(eye,kind=HAND_IMAGE,flags=3,pair=0,payload=bytes(mask.size))
    y,x = np.mgrid[150:330,230:410]
    frames = []
    # At 15 Hz the latest of two hand frames reaches the stereo callback.
    for i in range(1 if width==640 else 2,13,1 if width==640 else 2):
        t = i*1000000//30
        shift = (25,50,75,50,25,0,-25,-50,-75,-50,-25,0)[i-1]
        samples = []
        for dt in (-5000,0,5000,10000):
            at = t//5000*5000+dt
            pose = np.eye(4)
            pose[0,3] = traverse(at)
            samples.append((at+200000,pose))
        mapped = register_hand(points,replace(hand,us=t+200000),replace(eye,us=t+200000),
                               samples,camera,mask,25)
        ids = mapped['hand_stereo_index'][y,x]
        valid = ids>=0
        truth = np.stack([(x+shift-320)*2/3,(y-240)*2/3,np.full_like(x,200)],axis=-1)
        delta = points.reshape(-1,3)[ids[valid]]-truth[valid]
        if not len(delta):
            raise ValueError('no support in hand region')
        frames.append((valid.mean(),np.percentile(np.linalg.norm(delta,axis=1),95),
                       np.percentile(abs(delta[:,2]),95)))
    return dict(min_support=float(min(f[0] for f in frames)),
                worst_p95_mm=float(max(f[1] for f in frames)),
                worst_z_p95_mm=float(max(f[2] for f in frames)))


def study(model,width,depth,seed=139):
    h = {640:480,1280:800}[width]
    _,stereo,pair,indices,total = scene(model,width,h,depth,seed=seed)
    origin = np.array([-21.,0.,200.-depth])
    q = stereo.q
    f = q[2,3]
    # Only the aligned, parallel, 42 mm rig in optics_replay.scene is valid here.
    np.testing.assert_allclose(q,[[1,0,0,q[0,3]],[0,1,0,q[1,3]],[0,0,0,f],[0,0,1/42,0]])
    def plane(z):
        out = np.empty((h,width,3))
        out[:,:,0] = (np.arange(width)+q[0,3])*z/f + origin[0]
        out[:,:,1] = (np.arange(h)[:,None]+q[1,3])*z/f
        out[:,:,2] = z+origin[2]
        return out
    disparity = f*42/depth
    exact = plane(depth)
    result = dict(model=model,width=width,depth_mm=depth,seed=seed,
                  workspace_bound=sampling_bound(width),
                  rectified_f_px=float(f),pitch_mm=float(depth/f),
                  disparity_px=float(disparity),bench_in_frame=len(indices[0])/total)
    # Deliberately optimistic lattice, even where a raw ray would be missing.
    result['perfect'] = measure(exact,pair[0],width)
    xyz,_ = stereo.reconstruct(pair,np.zeros((h,width),bool))
    valid = np.isfinite(xyz).all(axis=2)
    result['bench_valid'] = float(valid[indices].sum()/total)
    exact[~valid] = np.nan
    result['matched_support'] = measure(exact,pair[0],width)
    rounded = plane(f*42/(round(disparity*16)/16))
    rounded[~valid] = np.nan
    result['rounded_disparity'] = measure(rounded,pair[0],width)
    mount = np.eye(4)
    mount[:3,3] = origin
    result['measured_replay'] = measure(transform(xyz,mount),pair[0],width)
    return result


if __name__=='__main__':
    for model in ('CIL023','CIL914'):
        for width in (640,1280):
            for depth in (780,930,980):
                print(json.dumps(study(model,width,depth),allow_nan=False),flush=True)
