"""Synthetic planes at installed angles through the OH3 matcher, without occluders."""
from dataclasses import replace
import sys
import cv2
import numpy as np
from approach import orientation, SCENE, mj

sys.path.insert(0,str(SCENE.parents[4]/'Hardware/Electronics/PCB/cam_in_hand/host'))
from optics_replay import scene


def replay(mid,basis,center,size,level,seed=139):
    _,stereo,pair,_,_ = scene('CIL914',640,480,980)
    y,x = np.indices((480,640),dtype=float)
    x,y = (x-320)*.003/1.4,(y-240)*.003/1.4
    angle = np.hypot(x,y)
    factor = np.divide(np.tan(angle),angle,out=np.ones_like(angle),where=angle>0)
    rays = np.einsum('...i,ji->...j',np.stack([x*factor,y*factor,np.ones_like(x)],axis=-1),basis)
    texture = np.random.default_rng(seed).integers(0,256,(2200,2200),np.uint8)
    origins = [mid+offset*basis[:,0] for offset in (-21,21)]
    def paint(origin):
        # A textured surface extending past the evaluation rectangle.
        if rays[:,:,2].max()>=0:
            raise ValueError('Plane behind a sensor ray')
        hit = origin[:2]+rays[:,:,:2]*((level-origin[2])/rays[:,:,2:])
        uv = ((hit-center[:2])/2+1100).astype(np.float32)
        return cv2.remap(texture,uv,None,cv2.INTER_LINEAR).tobytes()
    samples = tuple(replace(r,payload=paint(o)) for r,o in zip(pair,origins))
    xyz,_ = stereo.reconstruct(samples,np.zeros((480,640),bool))
    # Evaluate the same physical cells for every pose. Missing and clipped
    # samples stay in the denominator. Truth uses the actual rounded pixel ray.
    xx,yy = np.meshgrid(*[np.arange(-s+5,s,10)+c for s,c in zip(size[:2],center[:2])])
    points = np.c_[xx.ravel(),yy.ravel(),np.full(xx.size,level)]
    local = np.einsum('ij,jk->ik',points-origins[0],basis)
    q = stereo.q
    uv = np.rint(local[:,:2]/local[:,2:]*q[2,3]-q[:2,3]).astype(int)
    inside = ((uv>=0)&(uv<[640,480])).all(axis=1)
    u,v = uv[inside].T
    ray = np.c_[(u+q[0,3])/q[2,3],(v+q[1,3])/q[2,3],np.ones(len(u))]
    truth = (level-origins[0][2])/np.einsum('ij,j->i',ray,basis[2])
    valid = np.isfinite(xyz[v,u,2])
    errors = abs(xyz[v,u,2][valid]-truth[valid])
    beyond = int(np.count_nonzero(local[:,2]>1000))
    return int(valid.sum()),len(points),float(np.percentile(errors,95)) if len(errors) else None,beyond


def run():
    m = mj.MjModel.from_xml_path(str(SCENE))
    d = mj.MjData(m)
    mj.mj_forward(m,d)
    cam = d.camera('overhead_cam').xpos*1000
    center = d.geom('workbench_top').xpos*1000
    size = m.geom('workbench_top').size*1000
    center[2] += size[2]
    for dx,dy,z in [(0,0,980),(100,-100,980),(375,50,880),(350,25,880),(275,40,875)]:
        mid = cam+[dx,dy,0]
        mid[2] = z
        aim = center+[0,0,100]-mid
        if (dx,dy,z)==(275,40,875):
            aim[:2] *= .5
        basis = orientation(np.array([0,0,-1]) if dx==dy==0 else aim)
        for h in (0,50,200):
            for seed in (139,448,777):
                print(dx,dy,z,h,seed,*replay(mid,basis,center,size,center[2]+h,seed))


if __name__=='__main__':
    run()
