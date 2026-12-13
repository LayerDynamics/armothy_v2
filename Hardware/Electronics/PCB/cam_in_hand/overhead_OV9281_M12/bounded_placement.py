"""Cross-target placement screening with a fixed 42 mm stereo baseline."""
from approach import SCENE, mj, orientation, margins, pose, visible, compute_workbench_pick_place_waypoints
import numpy as np


def candidates(center,size):
    # Test edges at 10 mm intervals including corners. Z extrema are at corners.
    w,h = size[:2]
    boundary = np.array([(x,y,z) for z in (0,50,200)
                         for x in np.linspace(-w,w,91) for y in np.linspace(-h,h,71)
                         if abs(x)==w or abs(y)==h])
    for x in range(0,451,25):
        for y in range(-200,201,25):
            for z in (850,875,900,925,950,975):
                mid = np.array([x,y,z],float)
                for fraction in (.5,.75,1.):
                    basis = orientation(np.array([-fraction*x,-fraction*y,100-z]))
                    depth = np.einsum('ij,j->i',boundary-mid,basis[:,2])
                    if depth.max()>1000 or depth.min()<100:
                        continue
                    margin = min(margins(boundary-mid-r*basis[:,0],basis).min() for r in (-21,21))
                    if margin>=9:
                        yield (mid+center)/1000,basis,float(margin),float(depth.max()),fraction


def evaluate():
    m = mj.MjModel.from_xml_path(str(SCENE))
    d = mj.MjData(m)
    mj.mj_forward(m,d)
    center = d.geom('workbench_top').xpos*1000
    size = m.geom('workbench_top').size*1000
    center[2] += size[2]
    sites = list(candidates(center,size))
    print('Candidates',len(sites),flush=True)
    if not sites:
        raise ValueError('No viable samples')
    counts = np.zeros((len(sites),3,9,2),int)
    for k,color in enumerate(('red','green','blue')):
        target = m.geom(f'vial_{color}_geom')
        pos = d.geom(target.id).xpos.copy()
        radius,half = target.size[:2]
        xx,yy = np.mgrid[-.014:.0141:.002,-.014:.0141:.002]
        inside = xx**2+yy**2 < (radius-1e-8)**2
        points = pos+np.c_[xx[inside],yy[inside],np.full(inside.sum(),half)]
        hover,down = compute_workbench_pick_place_waypoints(tuple(pos),tuple(d.geom('target_tray').xpos))[1:3]
        for i,f in enumerate(np.linspace(0,1,9)):
            pose(m,d,(1-f)*np.array(hover[0])+f*np.array(down[0]),40)
            if i in (0,8):
                np.testing.assert_allclose(d.site('tcp_site').xpos,pos+[0,0,.095 if i==0 else .015],atol=.0015)
            for j,(mid,basis,*_) in enumerate(sites):
                for g,mask in enumerate((None,np.array([1,1,0,0,0,0],np.uint8))):
                    counts[j,k,i,g] = visible(m,d,mid,basis,points,mask,target.id)[0]
        print(color,len(points),flush=True)
    ranking = sorted(range(len(sites)),key=lambda j:(counts[j].min(),sites[j][2]),reverse=True)
    for j in ranking[:10]:
        mid,basis,margin,far,fraction = sites[j]
        print('XYZ mm',mid*1000,'aim fraction',fraction,'forward',basis[:,2],
              'margin px',round(margin,2),'far Z mm',round(far,2),
              'minimum by target',counts[j].min(axis=(1,2)),'last',counts[j,:,-1].min(axis=1))


if __name__=='__main__':
    evaluate()
