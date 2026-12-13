"""OH3 stereo line-of-sight screen for a provisional gripper LED ring."""
import numpy as np
from approach import SCENE, mj, orientation, pose, compute_workbench_pick_place_waypoints
from workspace import project


def screen(m,d,mid,basis,num,cant,phase=0,limit=60):
    # Housing mesh spans local Y -58.5 to -27.7 mm, OD about 88.6 mm.
    # Test light centers 1.7 mm behind the rear edge, 0.7 mm outside it.
    body = d.body(m.geom('gripper_housing_col').bodyid[0])
    R = body.xmat.reshape(3,3)
    theta = np.arange(num)*2*np.pi/num+np.deg2rad(phase)
    radial = np.c_[np.sin(theta),np.zeros(num),np.cos(theta)]
    centers = (.045*radial+[0,-.026,0])@R.T+body.xpos
    a = np.deg2rad(cant)
    normals = (radial*np.cos(a)+[0,np.sin(a),0])@R.T
    visible = np.ones(num,bool)
    separation = np.full((num,num),np.inf)
    for offset in (-.021,.021):
        origin = mid+basis[:,0]*offset
        delta = centers-origin
        distance = np.linalg.norm(delta,axis=1)
        rays = delta/distance[:,None]
        hit,ids = np.empty(num),np.empty(num,np.int32)
        mj.mj_multiRay(m,d,origin,rays.ravel(),None,True,-1,ids,hit,None,num,2.)
        local = delta@basis
        pixels = project(local[:,:2]/local[:,2:],1.4,'equidistant')
        visible &= (local[:,2]>0)&(abs(pixels)<[317,237]).all(axis=1)
        visible &= (ids<0)|(hit>=distance)
        visible &= (normals*(-rays)).sum(axis=1)>=np.cos(np.deg2rad(limit))
        separation = np.minimum(separation,np.linalg.norm(pixels[:,None]-pixels[None,:],axis=2))
    np.fill_diagonal(separation,np.inf)
    resolved = visible & (separation[:,visible]>=4).all(axis=1)
    return int(resolved.sum())


def study(roll=False):
    m=mj.MjModel.from_xml_path(str(SCENE))
    d=mj.MjData(m)
    mj.mj_forward(m,d)
    mid=np.array([.275,-.180,.875])
    basis=orientation(np.array([.1375,-.180,.100])-mid)
    configs=[(n,c,p) for n in (8,10,12,16) for c in (-20,0,25,40,55)
             for p in np.arange(0,360/n,2.5)]
    if roll:
        configs=[(n,25,0,limit) for n in (8,10,12,16) for limit in (60,75)]
    scores=[]
    for color in ('red','green','blue'):
        p=d.geom('vial_'+color+'_geom').xpos.copy()
        hover,down=compute_workbench_pick_place_waypoints(tuple(p),tuple(d.geom('target_tray').xpos))[1:3]
        for f in np.linspace(0,1,9):
            q=(1-f)*np.array(hover[0])+f*np.array(down[0])
            for angle in (range(-175,180,5) if roll else [q[6]]):
                q[6]=angle
                pose(m,d,q,40)
                scores.append([screen(m,d,mid,basis,*cfg) for cfg in configs])
    print('LEDs cant_deg phase_deg', 'half_angle_deg' if roll else '',
          'minimum median poses_at_least_three_of',len(scores))
    for cfg,counts in zip(configs,np.array(scores).T):
        print(*cfg,counts.min(),np.median(counts),sum(counts>=3))


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser()
    p.add_argument('--roll',action='store_true')
    study(p.parse_args().roll)
