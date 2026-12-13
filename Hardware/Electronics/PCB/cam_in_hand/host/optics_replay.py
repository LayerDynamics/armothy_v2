"""Synthetic OH3 stereo replay through the actual host matcher. No device I/O."""
from dataclasses import replace
import time
import cv2
import numpy as np
from fusion import Stereo
from stream import Record, PRECISION, VALID, MIDPOINT


def scene(model, width, rows, depth_mm, matcher='bm', seed=139, *, texture=None):
    fisheye = model == 'CIL914'
    f = (1.4 if fisheye else 2.2)/.003
    k = [[f,0,width/2],[0,f,rows/2],[0,0,1]]
    baseline = np.eye(4)
    baseline[0,3] = -42
    distortion = [0.]*(4 if fisheye else 5)
    cal = dict(matcher=matcher,K_left=k,K_right=k,D_left=distortion,D_right=distortion,
                         projection='fisheye' if fisheye else 'pinhole',
                         device=42,right_from_left=baseline,base_from_left=np.eye(4),
                         size=(width,rows),revision=3)
    stereo = Stereo(cal)
    # Independently back-project each sensor pixel to a common textured
    # world plane. The random texture has a 2 mm sampling interval.
    y,x = np.indices((rows,width),dtype=np.float32)
    dx,dy = (x-width/2)/f,(y-rows/2)/f
    if fisheye:
        theta = np.hypot(dx,dy)
        scale = np.divide(np.tan(theta),theta,out=np.ones_like(theta),where=theta>0)
        dx,dy = dx*scale,dy*scale
    if texture is None:
        texture = np.random.default_rng(seed).integers(0,256,(2200,2200),np.uint8)
    elif texture.shape!=(2200,2200) or texture.dtype!=np.uint8:
        raise ValueError('expected a 2200 square monochrome scene')
    def view(offset):
        return cv2.remap(texture,1100+(dx*depth_mm+offset)/2,
                         1100+dy*depth_mm/2,cv2.INTER_LINEAR).tobytes()
    left = Record(1,VALID|MIDPOINT|(PRECISION if width==1280 else 0),
                  42,1,1,1,1000,50,3,view(-21))
    right = replace(left,kind=2,seq=2,payload=view(21))
    # Fixed 900 x 700 mm bench, counted in 10 mm cells. In camera
    # coordinates +Y points down, opposite the simulation's world Y.
    xx,yy = np.meshgrid(np.arange(-445,450,10),np.arange(-345,350,10)-40)
    q = stereo.q
    u = np.rint((xx+21)*q[2,3]/depth_mm-q[0,3]).astype(int)
    v = np.rint(yy*q[2,3]/depth_mm-q[1,3]).astype(int)
    inside = (u>=0)&(u<width)&(v>=0)&(v<rows)
    return cal,stereo,(left,right),(v[inside],u[inside]),xx.size


def plane(model, width, rows, depth_mm, matcher='bm'):
    _,stereo,pair,indices,total = scene(model,width,rows,depth_mm,matcher)
    mask = np.zeros((rows,width),bool)
    start = time.perf_counter()
    xyz,_ = stereo.reconstruct(pair,mask)
    elapsed = time.perf_counter()-start
    z = xyz[:,:,2][indices]
    errors = abs(z[np.isfinite(z)]-depth_mm)
    return len(errors),total,float(np.percentile(errors,95)) if len(errors) else None,elapsed


if __name__ == '__main__':
    for model in ('CIL914','CIL023'):
        for width,rows in ((640,480),(1280,800)):
            for z in (980,930,780):
                count,total,p95,seconds = plane(model,width,rows,z)
                print(model,width,z,count,total,'p95_mm',p95,'elapsed_s',seconds,flush=True)
