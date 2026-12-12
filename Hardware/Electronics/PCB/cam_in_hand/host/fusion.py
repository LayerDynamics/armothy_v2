"""Calibrated reconstruction in mm. Poses map child coordinates into parent."""
import cv2
import numpy as np
from stream import PRECISION, RANGE_SHAPES, THERMAL, VALID


def rigid(t):
    t = np.asarray(t, np.float64)
    if (t.shape != (4,4) or not np.isfinite(t).all()
        or not np.allclose(t[3],[0,0,0,1])
        or not np.allclose(t[:3,:3].T @ t[:3,:3], np.eye(3), atol=1e-6)
        or not np.isclose(np.linalg.det(t[:3,:3]), 1)):
        raise ValueError('invalid rigid transform')
    return t


def pose(samples, us, max_gap_us):
    times = [s[0] for s in samples]
    if not times or any(b <= a for a,b in zip(times,times[1:])):
        raise ValueError('missing or unordered poses')
    i = np.searchsorted(times,us)
    if i < len(times) and us == times[i]:
        return rigid(samples[i][1])
    if not 0 < i < len(times) or times[i]-times[i-1] > max_gap_us:
        raise ValueError('pose outside validated interval')
    a,b = [rigid(samples[j][1]) for j in (i-1,i)]
    f = (us-times[i-1])/(times[i]-times[i-1])
    result = np.eye(4)
    result[:3,3] = (1-f)*a[:3,3]+f*b[:3,3]
    delta = cv2.Rodrigues(a[:3,:3].T @ b[:3,:3])[0]
    result[:3,:3] = a[:3,:3] @ cv2.Rodrigues(f*delta)[0]
    return result


def hand_eye(base_from_wrist, camera_from_target):
    if len(base_from_wrist) != len(camera_from_target) or len(base_from_wrist)<4:
        raise ValueError('need at least four paired poses')
    g,c = [[rigid(m) for m in group] for group in (base_from_wrist,camera_from_target)]
    axes = [cv2.Rodrigues(g[0][:3,:3].T @ t[:3,:3])[0].ravel() for t in g[1:]]
    if np.linalg.matrix_rank(axes, tol=0.01)<2:
        raise ValueError('insufficient rotational diversity')
    args = [values for group in (g,c) for values in
            ([p[:3,:3] for p in group],[p[:3,3] for p in group])]
    r,t = cv2.calibrateHandEye(*args, method=cv2.CALIB_HAND_EYE_PARK)
    m = np.eye(4)
    m[:3,:3],m[:3,3] = r,t.ravel()
    return rigid(m)


def transform(points,m):
    m = rigid(m)
    return np.einsum('...j,ij->...i',points,m[:3,:3]) + m[:3,3]


class Stereo:
    def __init__(self, cal):
        self.rev = int(cal['revision'])
        self.device = int(cal['device'])
        self.size = tuple(cal['size'])
        self.wrist = rigid(cal['wrist_from_left'])
        rl = rigid(cal['right_from_left'])
        if rl[0,3] >= 0 or self.size not in ((640,480),(1280,800)):
            raise ValueError('camera ordering or resolution')
        k,d = [[np.array(cal[prefix+s],float) for s in ('left','right')] for prefix in ('K_','D_')]
        r1,r2,p1,p2,self.q,*_ = cv2.stereoRectify(k[0],d[0],k[1],d[1],self.size,
                 rl[:3,:3],rl[:3,3], flags=cv2.CALIB_ZERO_DISPARITY,alpha=0)
        self.maps = [cv2.initUndistortRectifyMap(k[i],d[i],r,p,self.size,cv2.CV_32FC1)
                     for i,(r,p) in enumerate(((r1,p1),(r2,p2)))]
        self.left_from_rect = np.eye(4)
        self.left_from_rect[:3,:3] = r1.T
        self.n = int(np.ceil(abs(p2[0,3])/90/16))*16
        if not 0 < self.n < self.size[0]:
            raise ValueError('invalid disparity search domain')
        self.matchers = [cv2.StereoSGBM_create(minDisparity=m,numDisparities=self.n,
                         blockSize=5,P1=200,P2=800,uniquenessRatio=10,speckleWindowSize=50,
                         speckleRange=2,mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY) for m in (0,-self.n)]

    def reconstruct(self, pair, jaw_mask):
        if any(r.calibration!=self.rev or r.device!=self.device
               or bool(r.flags & PRECISION) != (self.size[0]==1280) for r in pair):
            raise ValueError('calibration identity mismatch')
        images = [cv2.remap(np.frombuffer(r.payload,np.uint8).reshape(self.size[::-1]),
                            *maps,cv2.INTER_LINEAR) for r,maps in zip(pair,self.maps)]
        l,r = [m.compute(*im).astype(np.float32)/16 for m,im in
               zip(self.matchers,(images,images[::-1]))]
        y,x = np.indices(l.shape)
        u = np.rint(x-l).astype(int)
        right = r[y,np.clip(u,0,l.shape[1]-1)]
        error = abs(l+right)
        xyz = cv2.reprojectImageTo3D(l,self.q)
        valid = ((l>0)&(u>=0)&(u<l.shape[1])&(right>=-self.n)&(right<0)&(error<=1)
                 & np.isfinite(xyz).all(axis=2)&(xyz[:,:,2]>0)&~jaw_mask)
        xyz[~valid] = np.nan
        return transform(xyz,self.left_from_rect),np.where(valid,1/(1+error),0)


def auxiliary(record):
    if not record.flags & VALID:
        raise ValueError('invalid acquisition')
    if record.kind in RANGE_SHAPES:
        data = np.frombuffer(record.payload,dtype=[('mm','<u2'),('sigma','<u2'),
                            ('count','u1'),('status','u1')]).reshape(RANGE_SHAPES[record.kind])
        valid = (data['count']==1)&(data['status']==5)&(data['mm']>0)&(data['sigma']<65535)
        return data,valid
    if record.kind == THERMAL and record.payload[0] in (0,1):
        y,x = np.indices((24,32))
        data = np.full((24,32),np.nan)
        v = np.frombuffer(record.payload, '<i2',offset=1)
        data[(y+x)%2==record.payload[0]] = np.where(v==-32768,np.nan,v/100)
        return data,np.isfinite(data)
    raise ValueError('unknown sensor encoding')


def associate(base_xyz,record,eye,poses,cal):
    """Project into rectified auxiliary grid at the auxiliary integration time."""
    if ((record.epoch,record.device,record.calibration)!=(eye.epoch,eye.device,eye.calibration)
        or not record.flags & 2 or abs(record.us-eye.us)>cal['max_age_us']):
        raise ValueError('unregistered observation')
    grid,valid = auxiliary(record)
    sensor = pose(poses,record.us,cal['max_gap_us']) @ rigid(cal['wrist_from_sensor'])
    p = transform(base_xyz,np.linalg.inv(sensor))
    q = np.einsum('...j,ij->...i',p,np.asarray(cal['K']))
    visible = np.isfinite(q).all(axis=-1)&(q[...,2]>0)
    xy = np.full(q[...,:2].shape,-1.)
    np.divide(q[...,:2],q[...,2:],out=xy,where=visible[...,None])
    x,y = np.rint(xy).astype(int).transpose(2,0,1)
    visible &= (x>=0)&(y>=0)&(x<valid.shape[1])&(y<valid.shape[0])
    result = np.full(valid.shape,np.nan)
    # No nearest-neighbor filling across surfaces. Report one residual per zone.
    if record.kind in RANGE_SHAPES and tuple(cal.get('grid',[8,8])) != valid.shape[::-1]:
        raise ValueError('range grid does not match calibration')
    # Group once by zone. Sort radii within each zone for exact medians.
    ids = y[visible]*valid.shape[1]+x[visible]
    if not ids.size:
        return result
    radii = np.linalg.norm(p[visible],axis=1)
    order = np.lexsort((radii,ids))
    d = radii[order]
    zones,starts,n = np.unique(ids[order],return_index=True,return_counts=True)
    keep = (valid.flat[zones] & (n>=cal['min_support'])
            & (d[starts+n-1]-d[starts]<=cal['max_spread_mm']))
    if record.kind in RANGE_SHAPES:
        median = (d[starts+n//2]+d[starts+(n-1)//2])/2
        values = grid['mm'].flat[zones]-median
    else:
        values = grid.flat[zones]
    result.flat[zones[keep]] = values[keep]
    return result


def qualification(depth, truth, roi, limit):
    values = depth[roi]
    if not values.size:
        raise ValueError('empty evaluation region')
    mask = np.isfinite(values)&(values>0)
    coverage = float(mask.mean())
    p95 = float(np.percentile(np.abs(values[mask]-truth),95)) if mask.any() else None
    return dict(coverage=coverage,p95_mm=p95,
                passed=coverage>=.9 and p95 is not None and p95<=limit)
