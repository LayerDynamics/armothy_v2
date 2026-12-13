"""OH3 optical screening against Armothy's workbench. No motor interface."""
from pathlib import Path
import numpy as np
import mujoco as mj

SCENE = Path(__file__).resolve().parents[5] / 'Control/ros2/armothy_bringup/sim/armothy_workbench.xml'


def project(slopes, focal, projection):
    """Ideal native pixel coordinates relative to the principal point."""
    r = np.linalg.norm(slopes,axis=-1,keepdims=True)
    if projection == "equidistant":
        slopes = slopes * np.divide(np.arctan(r),r,out=np.ones_like(r),where=r>0)
    elif projection != "rectilinear":
        raise ValueError(projection)
    return slopes*focal/.003


def compare(rays, clear, depth):
    # Horizontal right-image displacement for a depth change along a fixed
    # left ray. Derivative is local, before any distortion correction.
    for model, focal, mapping in [('CIL914',1.4,'equidistant'),
                                  ('CIL023',2.2,'rectilinear')]:
        left,right = rays
        native = np.stack([project(ray,focal,mapping) for ray in rays])
        baseline_mm = 42.
        z = depth*1000
        np.testing.assert_allclose((left-right)*z, np.tile([baseline_mm,0],(len(left),1)),atol=1e-9)
        def shift(dz):
            return project(left-[baseline_mm/(z+dz),0],focal,mapping)[:,0]
        px_per_mm = (shift(.05)-shift(-.05))/.1
        for mode,scale,extent in [('full',1,(1280,800)),('crop',1,(640,480)),
                                  ('wide',.6,(640,480))]:
            limit = np.array(extent)/2
            seen = (abs(native*scale) <= limit).all(axis=(0,2))
            usable = seen & clear
            # Width and height used by bench sample centers before occlusion.
            span = np.ptp(native[0]*scale,axis=0)
            sensitivity = .25/(px_per_mm[usable]*scale)
            print(model,mode,'in both',seen.sum(),'visible',usable.sum(),
                  'unclipped span px',np.round(span,1),
                  '0.25px depth sensitivity median/p95 mm',
                  np.round(np.percentile(sensitivity,[50,95]),2) if len(sensitivity) else 'none')


def screen():
    m = mj.MjModel.from_xml_path(str(SCENE))
    d = mj.MjData(m)
    mj.mj_forward(m,d)
    board = d.camera('overhead_cam')
    bench = m.geom('workbench_top')
    x,y,z = d.geom('workbench_top').xpos
    w,h,t = bench.size
    assert np.allclose(board.xmat.reshape(3,3),np.eye(3))
    print('camera m',board.xpos,'table center m',x,y,z+t,'half extents',w,h)
    for height in (0,.05,.20):
        # Grid of 10 mm cell centers over the full footprint.
        xx,yy = np.meshgrid(np.arange(x-w+.005,x+w,.01),np.arange(y-h+.005,y+h,.01))
        points = np.c_[xx.ravel(),yy.ravel(),np.full(xx.size,z+t+height)]
        clear = np.ones(len(points),bool)
        slope = np.zeros((len(points),2))
        rays = []
        for offset in (-.021,.021):
            origin = board.xpos + [offset,0,0]
            ray = points-origin
            rays.append(ray[:,:2]/-ray[:,2:])
            distance = np.linalg.norm(ray,axis=1)
            slope = np.maximum(slope,abs(ray[:,:2]/ray[:,2:]))
            ids = np.empty(len(points),np.int32)
            hit = np.empty(len(points))
            mj.mj_multiRay(m,d,origin,(ray/distance[:,None]).ravel(),None,True,-1,
                           ids,hit,None,len(points),2.)
            clear &= (hit<0)|(hit>=distance-1e-6)
        print('height mm',height*1000,'clear both',clear.sum(),'of',len(points))
        compare(rays,clear,board.xpos[2]-z-t-height)
        for width,rows in [(1280,800),(640,480)]:
            # Centered rectilinear crop at 3 um pitch, not a binned mode.
            half = .003*np.array([width,rows])/2
            depth = board.xpos[2]-z-t-height
            limits = half*depth/np.array([w+.021+abs(x-board.xpos[0]),h+abs(y-board.xpos[1])])
            print('width',width,'full footprint max EFL mm',round(min(limits),3))
            for focal in (1.8,2.4,2.8,4.0):
                inside = (slope*focal<=half).all(axis=1)
                print(focal,'mm in both',inside.sum(),'visible both',(inside&clear).sum())


if __name__ == '__main__':
    screen()
