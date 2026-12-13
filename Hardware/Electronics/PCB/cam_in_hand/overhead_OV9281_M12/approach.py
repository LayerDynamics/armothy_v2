"""Line-of-sight screening only. Use existing simulated approach poses without sending motion."""
from collections import Counter
import argparse
import sys
import numpy as np
from workspace import SCENE, mj, project

sys.path.insert(0,str(SCENE.parents[3]/'sim'))
from teleop_record import compute_workbench_pick_place_waypoints


def pose(m,d,q,gap):
    for index,name in enumerate(('j1_yaw','j2_pitch','j3_roll','j4_pitch','j5_pitch','j6_yaw','j7_roll')):
        d.joint(name).qpos[0] = np.deg2rad(q[index])
    for name in ('grip_left','grip_right'):
        d.joint(name).qpos[0] = (40-gap)/2000
    mj.mj_forward(m,d)
    jaw = np.linalg.norm(d.geom('jaw_l').xpos-d.geom('jaw_r').xpos)
    np.testing.assert_allclose(jaw-m.geom('jaw_l').size[0]-m.geom('jaw_r').size[0],gap/1000,atol=1e-9)


def orientation(direction):
    forward = direction/np.linalg.norm(direction)
    right = np.cross(forward,[0,1,0])
    right /= np.linalg.norm(right)
    basis = np.column_stack([right,np.cross(forward,right),forward])
    np.testing.assert_allclose(basis.T@basis,np.eye(3),atol=1e-12)
    return basis


def margins(vector,basis):
    local = np.einsum('ij,jk->ik',vector,basis)
    if not np.isfinite(local).all() or np.any(local[:,2]<=0):
        raise ValueError('Target behind camera')
    return [320,240]-abs(project(local[:,:2]/local[:,2:],1.4,'equidistant'))


def visible(m,d,mid,basis,points,groups,target):
    both = np.ones(len(points),bool)
    blocks = Counter()
    for x in (-.021,.021):
        origin = mid + x*basis[:,0]
        vector = points-origin
        distance = np.linalg.norm(vector,axis=1)
        ids = np.empty(len(points),np.int32)
        hit = np.empty(len(points))
        mj.mj_multiRay(m,d,origin,(vector/distance[:,None]).ravel(),groups,True,-1,
                       ids,hit,None,len(points),2.)
        in_frame = (margins(vector,basis)>0).all(axis=1)
        seen = (ids==target) & (abs(hit-distance)<1e-6) & in_frame
        for obj in ids[~seen]:
            blocks[m.body(m.geom_bodyid[obj]).name if obj>=0 else 'miss'] += 1
        both &= seen
    return int(both.sum()),blocks


def screen(vial,refine,height):
    m = mj.MjModel.from_xml_path(str(SCENE))
    d = mj.MjData(m)
    mj.mj_forward(m,d)
    cam = d.camera('overhead_cam').xpos.copy()
    np.testing.assert_allclose(d.camera('overhead_cam').xmat.reshape(3,3),np.eye(3))
    target = m.geom(f'vial_{vial}_geom')
    center = d.geom(target.id).xpos.copy()
    radius,half = target.size[:2]
    xx,yy = np.mgrid[-.014:.0141:.002,-.014:.0141:.002]
    inside = xx**2+yy**2 < (radius-1e-8)**2
    points = center+np.c_[xx[inside],yy[inside],np.full(inside.sum(),half)]
    home,hover,down = compute_workbench_pick_place_waypoints(tuple(center),tuple(d.geom('target_tray').xpos))[:3]
    if not home[1]==hover[1]==down[1]==40:
        raise ValueError('Approach opening changed')
    bench = d.geom('workbench_top').xpos.copy()
    w,h,t = m.geom('workbench_top').size
    # Include edge midpoints. For an equidistant lens corners alone
    # can underestimate sensor-edge clipping.
    field = bench+np.stack(np.meshgrid(np.linspace(-w,w,91),np.linspace(-h,h,71),
                                      [t,t+.05,t+.2]),axis=-1).reshape(-1,3)
    candidates = {}
    for dx in (range(300,451,25) if refine else range(-400,401,100)):
        for dy in (range(-200,51,25) if refine else range(-400,401,100)):
            mid = cam+np.array([dx,dy,0])/1000
            mid[2] = height/1000
            for aim in (('aimed',) if refine else ('vertical','aimed')):
                direction = np.array([0,0,-1]) if aim=='vertical' else bench+[0,0,t+.1]-mid
                basis = orientation(direction)
                margin = min(margins(field-mid-x*basis[:,0],basis).min() for x in (-.021,.021))
                candidates[dx,dy,aim] = mid,basis,margin,[],[]
    print('Disk points',len(points),'center',center,'nominal camera',cam)
    for i in range(10):
        q = home[0] if not i else np.array(hover[0])+(i-1)/8*(np.array(down[0])-hover[0])
        pose(m,d,q,40)
        if i in (1,9):
            np.testing.assert_allclose(d.site('tcp_site').xpos,center+[0,0,.095 if i==1 else .015],atol=.0015)
        for key,(mid,basis,_,meshes,all_geom) in candidates.items():
            n,blocks = visible(m,d,mid,basis,points,np.array([1,1,0,0,0,0],np.uint8),target.id)
            meshes.append(n)
            all_geom.append(visible(m,d,mid,basis,points,None,target.id)[0])
            if key==(0,0,'vertical'):
                print(i,'tcp mm',np.round(d.site('tcp_site').xpos*1000,1),
                      'mesh clear',n,'blocked rays',blocks.most_common(3))
    def rank(key):
        _,_,margin,a,b = candidates[key]
        return margin>0,min(a+b),margin
    for key in sorted(candidates,key=rank,reverse=True):
        mid,basis,margin,meshes,all_geom = candidates[key]
        print('offset mm',key,'field margin px',round(margin,2),
              'tilt deg',round(float(np.rad2deg(np.arccos(-basis[2,2]))),2),
              'mesh',meshes,'all',all_geom,'max disk Z mm',
              round(float(np.max(np.einsum('ij,j->i',points-mid,basis[:,2]))*1000),2))


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--vial',choices=('red','green','blue'),default='red')
    parser.add_argument('--refine',action='store_true')
    parser.add_argument('--height',type=int,default=980)
    options = parser.parse_args()
    screen(options.vial,options.refine,options.height)
