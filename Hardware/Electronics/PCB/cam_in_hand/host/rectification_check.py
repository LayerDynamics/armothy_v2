"""Off-axis synthetic plane comparison. Fixed maps are used only in this study."""
from dataclasses import replace
import time
import cv2
import numpy as np

from fusion import Stereo
from stream import Record, VALID, MIDPOINT, PRECISION


def off_axis(width, height, fisheye, z, seed=91):
    rotation = cv2.Rodrigues(np.array([.005,.01,-.003]))[0]
    transform = np.eye(4)
    transform[:3,:3] = rotation
    transform[0,3] = -42
    f = 1.4/.003 if fisheye else 300.
    k = [[f,0,width/2],[0,f,height/2],[0,0,1]]
    d = [0.]*(4 if fisheye else 5)
    cal = dict(device=42,revision=3,size=(width,height),right_from_left=transform,
               K_left=k,K_right=k,D_left=d,D_right=d,base_from_left=np.eye(4),
               projection='fisheye' if fisheye else 'pinhole')
    # Inverse-project RAW pixel rays, rotate into left camera space and
    # intersect with Z=z. No rectification map enters image synthesis.
    y,x = np.indices((height,width),dtype=np.float32)
    dx,dy = (x-width/2)/f,(y-height/2)/f
    forward = np.ones_like(dx,bool)
    if fisheye:
        angle = np.hypot(dx,dy)
        forward = angle < np.pi/2
        scale = np.divide(np.tan(angle),angle,out=np.ones_like(angle),where=angle>0)
        dx,dy = dx*scale,dy*scale
    rays = np.stack([dx,dy,np.ones_like(dx)],axis=-1)
    texture = np.random.default_rng(seed).integers(0,256,(2400,2400),np.uint8)
    def paint(ray,center):
        visible = forward & (ray[:,:,2]>1.e-6)
        t = np.divide(z-center[2],ray[:,:,2],where=visible,out=np.zeros_like(dx,dtype=float))
        uv = (ray[:,:,:2]*t[:,:,None]+center[:2])*(f/(1.7*z))+1200
        if not np.isfinite(uv).all():
            raise ValueError('nonfinite plane coordinates')
        uv[(~visible)|(uv<0).any(axis=2)|(uv>=2399).any(axis=2)] = -1
        return cv2.remap(texture,uv.astype(np.float32),None,cv2.INTER_LINEAR).tobytes()
    left = Record(1,VALID|MIDPOINT|(PRECISION if width==1280 else 0),42,1,1,1,1000,50,3,
                  paint(rays,np.zeros(3)))
    right = replace(left,kind=2,seq=2,payload=paint(np.einsum("...i,ij->...j",rays,rotation),-rotation.T@transform[:3,3]))
    return Stereo(cal),(left,right)


def paired_changes(a,b):
    """Compare the same coordinates, keeping loss and gain separate."""
    va,vb = np.isfinite(a),np.isfinite(b)
    both = va & vb
    delta = abs(a[both]-b[both])
    return dict(lost=int((va & ~vb).sum()), gained=int((vb & ~va).sum()),
                common=int(delta.size), changed=int(np.count_nonzero(delta)),
                max_mm=round(float(delta.max()),4) if delta.size else None)


def compare(width,height,fisheye,z,iterations=8):
    stereo,pair = off_axis(width,height,fisheye,z)
    original = stereo.maps
    fixed = [cv2.convertMaps(*maps,cv2.CV_16SC2) for maps in original]
    mask = np.zeros((height,width),bool)
    roi = np.s_[height*3//10:height*7//10,width*3//10:width*7//10]
    times = [[],[]]
    grids = [None,None]
    for i in range(iterations+1):
        for m in ((0,1) if i%2==0 else (1,0)):
            stereo.maps = (original,fixed)[m]
            start = time.perf_counter()
            xyz,_ = stereo.reconstruct(pair,mask)
            times[m].append((time.perf_counter()-start)*1000)
            grids[m] = xyz[:,:,2]
    def score(p):
        return round(float(100*np.isfinite(p).mean()),3),round(float(np.nanpercentile(abs(p-z),95)),4)
    center = [p[roi] for p in grids]
    return ([score(p) for p in center],
            [round(float(np.median(t[1:])),3) for t in times],
            paired_changes(*center), paired_changes(*grids))


if __name__=='__main__':
    print('projection width z_mm center[(coverage_pct,p95_mm) float,fixed] median_ms[float,fixed] center_changes full_changes')
    for w,h,fish in [(640,480,False),(640,480,True),(1280,800,True)]:
        for z in (100,200,500,980):
            print('fisheye' if fish else 'pinhole',w,z,*compare(w,h,fish,z),flush=True)
