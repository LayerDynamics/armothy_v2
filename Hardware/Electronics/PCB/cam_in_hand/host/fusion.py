"""Calibrated reconstruction in mm. Poses map child coordinates into parent."""
import cv2
import ctypes as ct
import os
from threading import Lock
import numpy as np
from stream import PRECISION, RANGE_SHAPES, THERMAL, VALID, valid_id


def rigid(t):
    t = np.asarray(t, np.float64)
    if (t.shape != (4,4) or not np.isfinite(t).all()
        or not np.allclose(t[3],[0,0,0,1])
        or not np.allclose(t[:3,:3].T @ t[:3,:3], np.eye(3), atol=1e-6)
        or not np.isclose(np.linalg.det(t[:3,:3]), 1)):
        raise ValueError('invalid rigid transform')
    return t


class PoseSeries:
    """Index one replay epoch once, including every interior exposure sample."""
    def __init__(self,samples):
        self.samples = samples
        self.times = np.array([s[0] for s in samples],dtype=np.float64)
        if (self.times.ndim!=1 or not np.isfinite(self.times).all()
                or np.any(np.diff(self.times)<=0)):
            raise ValueError('invalid or unordered poses')

    def __getitem__(self,i):
        return self.samples[i]


def pose(samples, us, max_gap_us):
    if not isinstance(samples,PoseSeries):
        samples = PoseSeries(samples)
    times = samples.times
    if not len(times) or not np.isfinite(us) or not np.isfinite(max_gap_us) or max_gap_us<=0:
        raise ValueError('missing pose or invalid interval')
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
    if points.ndim == 3 and points.shape[-1] == 3 and points.dtype == np.float32:
        return cv2.transform(points.astype(np.float64),m[:3,:])
    return np.einsum('...j,ij->...i',points,m[:3,:3]) + m[:3,3]


class Stereo:
    def __init__(self, cal):
        self.rev = cal['revision']
        self.device = cal['device']
        if not valid_id(self.device) or not valid_id(self.rev):
            raise ValueError('expected nonzero uint32 stereo device and calibration revision')
        self.size = tuple(cal['size'])
        self.fixed = cal.get('mount','overhead') == 'overhead'
        if cal.get('mount','overhead') not in ('overhead','wrist'):
            raise ValueError('unknown mount')
        required, forbidden = ('base_from_left','wrist_from_left') if self.fixed else ('wrist_from_left','base_from_left')
        if required not in cal or forbidden in cal:
            raise ValueError(f'expected only {required} for stereo mount')
        self.mount_from_left = rigid(cal[required])
        rl = rigid(cal['right_from_left'])
        if rl[0,3] >= 0 or self.size not in ((640,480),(1280,800)):
            raise ValueError('camera ordering or resolution')
        k,d = [[np.array(cal[prefix+s],float) for s in ('left','right')] for prefix in ('K_','D_')]
        model = cal.get('projection','pinhole')
        args = (k[0],d[0],k[1],d[1],self.size,rl[:3,:3],rl[:3,3])
        if model == 'fisheye':
            if any(v.size!=4 for v in d):
                raise ValueError('fisheye needs four coefficients per eye')
            r1,r2,p1,p2,self.q = cv2.fisheye.stereoRectify(
                *args,flags=cv2.fisheye.CALIB_ZERO_DISPARITY,balance=0.0)
            mapper = cv2.fisheye.initUndistortRectifyMap
        elif model == 'pinhole':
            r1,r2,p1,p2,self.q,*_ = cv2.stereoRectify(
                *args,flags=cv2.CALIB_ZERO_DISPARITY,alpha=0)
            mapper = cv2.initUndistortRectifyMap
        else:
            raise ValueError('unknown projection')
        self.maps = [mapper(k[i],d[i],r,p,self.size,cv2.CV_32FC1)
                     for i,(r,p) in enumerate(((r1,p1),(r2,p2)))]
        self.support = [((x>=0)&(x<self.size[0]-1)&(y>=0)&(y<self.size[1]-1))
                        for x,y in self.maps]
        self.algorithm = cal.get('matcher','bm' if self.fixed else 'sgbm')
        if self.algorithm not in ('bm','sgbm'):
            raise ValueError('unknown stereo matcher')
        # Include gradient support in each eye.
        shape = (17,17) if self.algorithm=='bm' else (5,7)
        self.support = [cv2.erode(mask.astype(np.uint8),np.ones(shape,np.uint8),
                                  borderType=cv2.BORDER_CONSTANT,borderValue=0).astype(bool)
                        for mask in self.support]
        self.x,self.y = np.meshgrid(np.arange(self.size[0],dtype=np.float32),
                                    np.arange(self.size[1],dtype=np.float32))
        self.left_from_rect = np.eye(4)
        self.left_from_rect[:3,:3] = r1.T
        self.rectified_projection = p1[:,:3] @ r1
        self.left_q = self.left_from_rect @ self.q
        # For zero-disparity horizontal rectification Q has homogeneous
        # denominator disparity / baseline. Precompute XYZ at disparity 1.
        if not np.allclose(self.left_q[3], [0,0,self.q[3,2],0]) or self.q[3,2]<=0:
            raise ValueError("expected horizontal zero-disparity rectification")
        self.unit = cv2.reprojectImageTo3D(np.ones_like(self.x),self.left_q)
        self.n = int(np.ceil(abs(p2[0,3])/90/16))*16
        if not 0 < self.n < self.size[0]:
            raise ValueError('invalid disparity search domain')
        if self.algorithm == 'bm':
            self.block = cv2.StereoBM_create(self.n,15)
            self.block.setUniquenessRatio(12)
            self.block.setTextureThreshold(20)
            # Apply speckle rejection after cropping and reciprocal checks.
            self.block.setSpeckleWindowSize(0)
            self._bm_lock = Lock()
            self._bm_buffers = None
        else:
            self.matchers = [cv2.StereoSGBM_create(minDisparity=m,numDisparities=self.n,
                         blockSize=5,P1=200,P2=800,uniquenessRatio=10,speckleWindowSize=50,
                         speckleRange=2,mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY) for m in (0,-self.n)]

    def reconstruct(self, pair, jaw_mask):
        if any(r.calibration!=self.rev or r.device!=self.device
               or bool(r.flags & PRECISION) != (self.size[0]==1280) for r in pair):
            raise ValueError('calibration identity mismatch')
        if self.algorithm == 'bm':
            # The matcher owns mutable state. Never share scratch images
            # across simultaneous calls or return a view into the workspace.
            with self._bm_lock:
                return self._block_pair(pair, jaw_mask)
        images = [cv2.remap(np.frombuffer(r.payload,np.uint8).reshape(self.size[::-1]),
                            *maps,cv2.INTER_LINEAR) for r,maps in zip(pair,self.maps)]
        # OpenCV otherwise discards n columns from opposite sides of the two
        # disparity maps, sometimes leaving zero common columns. Shift its
        # search margins outside the frame. Only original samples can pass
        # the bilateral coordinate and block-support checks below.
        def match(matcher, views, before, after):
            extended = [cv2.copyMakeBorder(im,0,0,before,after,cv2.BORDER_REPLICATE)
                        for im in views]
            result = matcher.compute(*extended)
            cropped = result[:,before:before+self.size[0]]
            return cropped.astype(np.float32)/16
        l = match(self.matchers[0], images, self.n, 0)
        r = match(self.matchers[1], images[::-1], 0, self.n)
        return self._reference(l,r,images,jaw_mask)

    def _block_pair(self, pair, jaw_mask):
        w,h = self.size
        if len(pair)!=2 or self.unit.shape!=(h,w,3) or any(
                m.shape!=(h,w) for m in (*self.support,jaw_mask)):
            raise ValueError('unexpected stereo geometry')
        if self._bm_buffers is None:
            self._bm_buffers = (np.empty((2,2*h,w+self.n),np.uint8),
                                np.empty((2*h,w+self.n),np.int16))
        padded, matches = self._bm_buffers
        images = padded[:,:h,self.n:]
        for i,(record,maps) in enumerate(zip(pair,self.maps)):
            cv2.remap(np.frombuffer(record.payload,np.uint8).reshape(h,w),
                      *maps,cv2.INTER_LINEAR,dst=images[i])
        # Mirror the reverse view below the forward view. Eroded support
        # excludes the eight rows either side of the seam. Replicate the
        # first column into OpenCV's search margin in both directions.
        for i in (0,1):
            cv2.flip(images[1-i],1,dst=padded[i,h:,self.n:])
            padded[i,:,:self.n] = padded[i,:,self.n:self.n+1]
        result = self.block.compute(*padded,disparity=matches)
        if result.shape != (2*h,w+self.n):
            raise ValueError('unexpected matcher output shape')
        if _native is None:
            scaled = result[:,self.n:].astype(np.float32)/16
            return self._reference(scaled[:h],-cv2.flip(scaled[h:],1),images,jaw_mask)
        u = np.empty((h,w),np.float32)
        confidence = np.empty_like(u)
        support = np.empty((h,w),np.int16)
        check = _native.reciprocal_padded
        if check is None:
            check = _native.reciprocal
            result = np.ascontiguousarray(result[:,self.n:])
        check(result,w,h,self.n,*self.support,np.ascontiguousarray(jaw_mask),u,support,confidence)
        contrast,loss = self._texture(images,u)
        support[(contrast<2)|(loss>contrast)|~self._local_support(images,u)] = 0
        cv2.filterSpeckles(support,0,50,16)
        xyz = np.empty((h,w,3),np.float32)
        _native.xyz(support,self.unit,w*h,xyz,confidence)
        return xyz,confidence

    def _local_support(self,images,u):
        # A window straddling a smooth foreground and textured background
        # can agree in both directions at the background disparity. Require
        # local contrast in both eyes. Expand low-contrast regions beyond
        # their smooth interiors to withhold ambiguous silhouette pixels.
        kernel = np.ones((7,7),np.uint8)
        def detail(im):
            span = cv2.morphologyEx(im,cv2.MORPH_GRADIENT,kernel)
            return cv2.erode(span,np.ones((11,11),np.uint8))
        right = cv2.remap(detail(images[1]),u,self.y,cv2.INTER_NEAREST)
        return cv2.min(detail(images[0]),right)>=9

    def _texture(self,images,u):
        def high(im):
            # Retain slower gradients from nearby magnified textures.
            return cv2.addWeighted(im,.5,cv2.blur(im,(9,9)),-.5,128)
        a = high(images[0])
        b = cv2.remap(high(images[1]),u,self.y,cv2.INTER_LINEAR)
        loss = cv2.blur(cv2.absdiff(a,b),(15,15))
        return cv2.blur(cv2.absdiff(a,128),(15,15)),loss

    def _reference(self,l,r,images,jaw_mask):
        # Reverse matching outside real support yields NaN, including any
        # match that falls in the replicated search margin.
        back = np.rint(self.x-r)
        reverse_ok = (r>=-self.n)&(r<0)&self.support[1]
        reverse_ok &= cv2.remap(self.support[0].view(np.uint8),back,self.y,
                               cv2.INTER_NEAREST).view(bool)
        r[~reverse_ok] = np.nan
        u = self.x-l
        right = cv2.remap(r,u,self.y,cv2.INTER_NEAREST,borderValue=float('nan'))
        error = np.abs(l+right)
        valid = (l>0)&(error<=1)&self.support[0]&~jaw_mask
        valid &= self._local_support(images,u)
        if self.algorithm == 'bm':
            # Check texture agreement independently of disparity consistency.
            contrast,loss = self._texture(images,u)
            valid &= (contrast>=2)&(loss<=contrast)
            # Enforce connected support *after* left/right consistency.
            # A large one-way cluster can have only a few reciprocal pixels.
            support = (l*16).astype(np.int16)
            support[~valid] = 0
            cv2.filterSpeckles(support,0,50,16)
            valid = support>0
        l[~valid] = np.nan
        xyz = np.divide(self.unit,cv2.merge([l,l,l]))
        valid &= (xyz[:,:,2]>0)&(xyz[:,:,2]<np.inf)
        xyz[~valid] = np.nan
        return xyz,np.where(valid,1/(1+error),0)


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


def _projector():
    path = os.environ.get('ARMOTHY_HAND_PROJECTOR')
    if not path:
        return None
    if not os.path.isabs(path):
        raise ValueError('expected absolute hand projector path')
    library = ct.CDLL(path)
    fn = library.project_hand_v1
    def ptr(dtype):
        return np.ctypeslib.ndpointer(dtype, flags=('C_CONTIGUOUS','ALIGNED'))
    f = ptr(np.float64)
    fn.argtypes = [f,ct.c_int32,f,f,f,ct.c_int,ct.c_int,ct.c_int,
                   ptr(np.bool_),ct.c_double,ptr(np.int32),f,f]
    fn.restype = None
    fn.stable = getattr(library,'project_stable_v1',None)
    if fn.stable is not None:
        fn.stable.argtypes = fn.argtypes+[ct.c_int]
        fn.stable.restype = ct.c_int
    fn.grid = library.project_grid_v2
    i = ptr(np.int32)
    fn.grid.argtypes = [f,ct.c_int32,f,f,ct.c_int,ct.c_int,ptr(np.bool_),
                        ct.c_int,i,f,f,i,f,f,f]
    fn.grid.restype = None
    fn.medians = library.zone_medians_v1
    fn.medians.argtypes = [f,ct.c_int,i,ptr(np.bool_),ct.c_int,f]
    fn.medians.restype = ct.c_int
    scalar,short,mask = ptr(np.float32),ptr(np.int16),ptr(np.bool_)
    fn.pack_cloud = getattr(library, 'pack_cloud_v1', None)
    if fn.pack_cloud is not None:
        fn.pack_cloud.argtypes = [ct.c_int,ct.c_int,f,mask,mask,scalar,scalar,i,scalar]
        fn.pack_cloud.restype = ct.c_int
    fn.reciprocal = library.reciprocal_v1
    fn.reciprocal.argtypes = [short,ct.c_int,ct.c_int,ct.c_int,mask,mask,mask,scalar,short,scalar]
    fn.reciprocal.restype = None
    fn.reciprocal_padded = getattr(library,'reciprocal_padded_v1',None)
    if fn.reciprocal_padded is not None:
        fn.reciprocal_padded.argtypes = fn.reciprocal.argtypes
        fn.reciprocal_padded.restype = None
    fn.xyz = library.xyz_v1
    fn.xyz.argtypes = [short,scalar,ct.c_int,scalar,scalar]
    fn.xyz.restype = None
    fn.scene = getattr(library,'scene_update_v1',None)
    if fn.scene is not None:
        fn.scene.argtypes = [ct.c_int,ct.c_double,ct.c_double,f,scalar,f,scalar,f,mask,f,f,scalar]
        fn.scene.restype = None
    fn.rgb = getattr(library,'project_rgb_v1',None)
    if fn.rgb is not None:
        fn.rgb.argtypes = [f,mask,ct.c_int,f,f,i,f]
        fn.rgb.restype = None
    return fn


_native = _projector()


def observation_pose(poses,record,eye,cal,error_us):
    if not isinstance(poses,PoseSeries):
        poses = PoseSeries(poses)
    if (not np.isfinite(error_us) or error_us<0 or not record.exposure>0
            or not np.isfinite(cal['max_age_us']) or cal['max_age_us']<=0):
        raise ValueError('invalid integration window')
    radius = record.exposure/2+error_us
    lo,hi = record.us-radius,record.us+radius
    if lo<=0 or abs(record.us-eye.us)+radius>cal['max_age_us']:
        raise ValueError('unbounded observation age')
    gap = cal['max_gap_us']
    if not np.isfinite(gap) or gap<=0 or not len(poses.times):
        raise ValueError('missing or invalid pose coverage')
    first = poses.times.searchsorted(lo,side='right')-1
    last = poses.times.searchsorted(hi)
    if (first<0 or last>=len(poses.times)
            or np.any(np.diff(poses.times[first:last+1])>gap)):
        raise ValueError('pose gap during integration')
    for i in range(first,last+1):
        rigid(poses[i][1])
    return pose(poses,record.us,gap) @ rigid(cal['wrist_from_sensor'])


def thermal_rays(record, reference, poses, cal, timing, channel):
    """A past thermal subpage expressed in base axes. No range or surface inference."""
    from stream import MIDPOINT
    if (record.kind != THERMAL or len(record.payload) != 769 or not record.flags & MIDPOINT
            or (record.device,record.epoch,record.calibration) !=
               (reference.device,reference.epoch,reference.calibration)
            or cal.get('ray_model') != 'rectified_pinhole'):
        raise ValueError('unregistered thermal page')
    error = channel['uncertainty_us']
    age = reference.us - record.us
    window = record.exposure/2 + error
    speed, budget = timing['residual_mm_s'], timing['budget_mm']
    if (not np.isfinite([age,window,speed,budget]).all() or age < 0 or speed < 0
            or budget <= 0 or window*speed > budget*1e6):
        raise ValueError('thermal acquisition outside motion budget or in future')
    mount = observation_pose(poses,record,reference,cal,error)
    k = np.asarray(cal['K'],float)
    if (k.shape != (3,3) or not np.isfinite(k).all() or min(k[0,0],k[1,1]) <= 0
            or not np.array_equal(k[2],[0,0,1]) or k[1,0] or k[0,1]
            or np.any(cal.get('D',[]))):
        raise ValueError('invalid rectified thermal calibration')
    temp, valid = auxiliary(record)
    y,x = np.indices(temp.shape)
    directions = np.stack(((x-k[0,2])/k[0,0],(y-k[1,2])/k[1,1],np.ones_like(x)),axis=-1)
    directions /= np.linalg.norm(directions,axis=-1,keepdims=True)
    directions = np.einsum('ij,hwj->hwi',mount[:3,:3],directions)
    directions[~valid] = np.nan
    return dict(C=temp,valid=valid,origin_mm=mount[:3,3].copy(),direction=directions,
                base_from_sensor=mount.copy(),
                us=record.us,age_us=age,sequence=record.seq,window_us=window,
                motion_bound_mm=(age+window)*speed/1e6,stereo_time_usable=channel['usable'])


def register_hand(base_xyz,record,eye,poses,cal,mask,error_us):
    """Sparse projection from rectified stereo pixels into a raw wrist image."""
    from stream import HAND_IMAGE, MIDPOINT
    if (record.kind!=HAND_IMAGE or (record.flags & (VALID|MIDPOINT))!=3
            or (record.device,record.epoch,record.calibration)!=(eye.device,eye.epoch,eye.calibration)):
        raise ValueError('unregistered hand image')
    w,h = (1280,800) if record.flags & PRECISION else (640,480)
    if tuple(cal['size'])!=(w,h) or mask.dtype!=bool or mask.shape!=(h,w):
        raise ValueError('hand image, mask or calibration size mismatch')
    limits = [cal[k] for k in ('max_age_us','max_gap_us','max_spread_mm')]
    if not all(type(x) in (int,float) and np.isfinite(x) and x>0 for x in limits):
        raise ValueError('invalid hand registration limits')
    world = observation_pose(poses,record,eye,cal,error_us)
    k = np.asarray(cal['K'],float)
    d = np.asarray(cal['D'],float)
    lens = cal['projection']
    if (k.shape!=(3,3) or not np.isfinite(k).all() or not np.isfinite(d).all()
            or min(k[0,0],k[1,1])<=0 or not np.allclose(k[2],[0,0,1])
            or k[0,1]!=0 or k[1,0]!=0 or d.ndim!=1
            or len(d) not in {'pinhole':(4,5,8,12,14),'fisheye':(4,)}.get(lens,())):
        raise ValueError('invalid hand projection')
    image = np.frombuffer(record.payload,np.uint8).reshape(h,w)
    indices = np.full((h,w),-1,np.int32)
    result = dict(hand_mono8=image,hand_stereo_index=indices,hand_us=record.us,
                  base_from_hand_camera=world)
    inverse = rigid(np.linalg.inv(world))
    stable = cal.get('stable_raster',False)
    if type(stable) is not bool:
        raise ValueError('expected boolean stable_raster')
    if _native is not None and len(d)<=5 and (not stable or _native.stable is not None):
        xyz = np.require(base_xyz,dtype=np.float64,requirements=['C','A'])
        if xyz.ndim!=3 or xyz.shape[-1]!=3 or xyz.size//3>1280*800:
            raise ValueError('invalid stereo point array')
        args = (xyz,xyz.size//3,np.ascontiguousarray(inverse),np.ascontiguousarray(k),
                np.pad(d,(0,5-len(d))),lens=='fisheye',w,h,np.ascontiguousarray(mask),
                cal['max_spread_mm'],indices,np.empty((h,w)),np.empty((h,w)))
        if stable:
            if _native.stable(*args,xyz.shape[1]):
                raise ValueError('stable projection buffer unavailable')
        else:
            _native(*args)
        return result
    xyz = transform(base_xyz,inverse).reshape(-1,3)
    project_indices(xyz,cal,mask,indices,source_shape=base_xyz.shape[:2] if stable else None)
    return result


def _stable_cells(uv,src,depth,shape,mask,spread):
    """Resolve near-half-cell ties consistently on locally 1:1 scan lines.

    A central source and both neighbors must straddle the same grid phase,
    with depths within 1 mm. No interpolated points or duplicated source IDs.
    Protect both original and proposed cells from depth conflicts and masks.
    """
    h,w=mask.shape
    nearest=np.rint(uv)
    valid=((nearest>=0)&(nearest<[w,h])).all(axis=1)
    cells=np.zeros(len(src),int)
    cells[valid]=(nearest[valid,1]*w+nearest[valid,0]).astype(int)
    lo=np.full(h*w,np.inf)
    hi=np.full(h*w,-np.inf)
    np.minimum.at(lo,cells[valid],depth[valid])
    np.maximum.at(hi,cells[valid],depth[valid])
    blocked=mask.ravel()|(hi-lo>spread)
    eligible=valid&~blocked[cells]
    grid=np.full(shape,-1,int)
    grid.flat[src[eligible]]=np.flatnonzero(eligible)
    chosen=nearest.copy()
    for axis,a in enumerate((grid,grid.T)):
        left,middle,right=a[:,:-2],a[:,1:-1],a[:,2:]
        ok=(left>=0)&(middle>=0)&(right>=0)
        mid=middle[ok]
        # A consistent lower-cell tie choice bounds the error to 0.6 px.
        low=np.floor(uv[mid,axis])
        tie=(abs(uv[mid,axis]-low-.5)<=.1)&(low>=0)
        for neighbor,step in ((left[ok],-1),(right[ok],1)):
            tie &= (abs(uv[neighbor,axis]-low-step-.5)<=.1)
            tie &= (abs(uv[neighbor,1-axis]-uv[mid,1-axis])<=.1)
            tie &= (abs(depth[neighbor]-depth[mid])<=min(1.,spread))
        chosen[mid[tie],axis]=low[tie]
    moves=np.flatnonzero((chosen!=nearest).any(axis=1)&eligible)
    dest=(chosen[moves,1]*w+chosen[moves,0]).astype(int)
    reject=blocked[dest]|(depth[moves]-lo[dest]>spread)|(hi[dest]-depth[moves]>spread)
    chosen[moves[reject]]=nearest[moves[reject]]
    return chosen


def project_indices(xyz,cal,mask,indices,*,source_shape=None):
    """Index positive, unambiguous point returns in raw camera coordinates."""
    h,w = mask.shape
    k,d = np.asarray(cal['K'],float),np.asarray(cal['D'],float)
    lens = cal['projection']
    src = np.flatnonzero(np.isfinite(xyz).all(axis=1)&(xyz[:,2]>0))
    if not src.size:
        return
    project = cv2.fisheye.projectPoints if lens=='fisheye' else cv2.projectPoints
    uv = project(xyz[src,None,:],np.zeros(3),np.zeros(3),k,d)[0].reshape(-1,2)
    uv = (np.rint(uv) if source_shape is None else
          _stable_cells(uv,src,xyz[src,2],source_shape,mask,cal['max_spread_mm']))
    inside = ((uv>=0)&(uv<[w,h])).all(axis=1)
    src = src[inside]
    u,v = uv[inside].astype(int).T
    ids = v*w+u
    depth = xyz[src,2]
    order = np.lexsort((depth,ids))
    pixels,starts,n = np.unique(ids[order],return_index=True,return_counts=True)
    spread = depth[order[starts+n-1]]-depth[order[starts]]
    keep = ~mask.flat[pixels] & (spread<=cal['max_spread_mm'])
    indices.flat[pixels[keep]] = src[order[starts[keep]]]


def local_feedback(r,cal,mask):
    """Project measured zone centres only. No dense depth or visibility inference."""
    xyz = transform(r['range_observed_base_mm'],rigid(np.linalg.inv(r['base_from_hand_camera'])))
    xyz[r['range_disagreement']] = np.nan
    xyz = xyz.reshape(-1,3)
    ids = np.full(mask.shape,-1,np.int32)
    project_indices(xyz,cal,mask,ids)
    pixels = np.flatnonzero(ids>=0)
    z = np.full(mask.shape,np.nan,np.float32)
    z.flat[pixels] = xyz[ids.flat[pixels],2]
    return dict(hand_range_index=ids,hand_range_z_mm=z,
                hand_feedback_available=bool(pixels.size),
                hand_range_without_stereo=int(np.count_nonzero(r['hand_stereo_index'].flat[pixels]<0)))


def _grid(base_xyz,inverse,k,grid,valid,ranging,cal,centers):
    xyz = np.require(base_xyz,dtype=np.float64,requirements=['C','A'])
    n = xyz.size//3
    h,w = valid.shape
    if xyz.ndim!=3 or xyz.shape[-1]!=3 or n>1280*800 or w*h>54*42:
        raise ValueError('unexpected grid or stereo size')
    counts = np.zeros(valid.size,np.int32)
    low,high = np.zeros((2,valid.size))
    size = n if ranging else 0
    grouped = np.empty(size)
    sums = np.zeros((valid.size,3))
    _native.grid(xyz,n,np.ascontiguousarray(inverse),k,w,h,np.ascontiguousarray(valid),
                 ranging,counts,low,high,np.empty(size,np.int32),np.empty(size),grouped,sums)
    keep = (counts>=cal['min_support']) & (high-low<=cal['max_spread_mm'])
    if centers is not None:
        centers.reshape(-1,3)[keep] = sums[keep]/counts[keep,None]
    if not ranging:
        return np.where(keep.reshape(h,w),grid,np.nan)
    medians = np.empty((h,w))
    if _native.medians(grouped,size,counts,keep,valid.size,medians):
        raise ValueError('invalid projected zone counts')
    return grid['mm']-medians


def range_observations(record,eye,poses,cal,error_us,max_sigma):
    """Diagnostic observations on rectified zone center rays, independent of stereo."""
    if ((record.epoch,record.device,record.calibration)!=(eye.epoch,eye.device,eye.calibration)
            or not record.flags & 2 or record.kind not in RANGE_SHAPES
            or cal.get('distance_model')!='rectified_radial_mm'
            or type(max_sigma) not in (int,float) or not np.isfinite(max_sigma) or max_sigma<=0):
        raise ValueError('range observation lacks calibrated identity, rays or sigma limit')
    raw,valid = auxiliary(record)
    valid &= raw['sigma']<=max_sigma
    k = np.asarray(cal['K'],dtype=float)
    if (tuple(cal['grid'])!=valid.shape[::-1] or k.shape!=(3,3) or not np.isfinite(k).all()
            or not np.array_equal(k[2],[0,0,1]) or k[1,0]!=0 or min(k[0,0],k[1,1])<=0):
        raise ValueError('invalid rectified range grid')
    world = observation_pose(poses,record,eye,cal,error_us)
    y,x = np.indices(valid.shape)
    rays = np.stack((x,y,np.ones_like(x)),axis=-1) @ np.linalg.inv(k).T
    rays /= np.linalg.norm(rays,axis=-1,keepdims=True)
    xyz = transform(rays*raw['mm'][...,None],world)
    xyz[~valid] = np.nan
    return xyz


def associate(base_xyz,record,eye,poses,cal,error_us=0,*,spatial=False):
    """Optionally retain the centroid of stereo support in the robot base frame."""
    centers = None
    if spatial:
        shape = RANGE_SHAPES.get(record.kind,(24,32))
        centers = np.full((*shape,3),np.nan)
    values = _associate(base_xyz,record,eye,poses,cal,error_us,centers)
    return (values,centers) if spatial else values


def _associate(base_xyz,record,eye,poses,cal,error_us,centers):
    """Project into rectified auxiliary grid at the auxiliary integration time."""
    if ((record.epoch,record.device,record.calibration)!=(eye.epoch,eye.device,eye.calibration)
        or not record.flags & 2 or abs(record.us-eye.us)>cal['max_age_us']):
        raise ValueError('unregistered observation')
    grid,valid = auxiliary(record)
    sensor = observation_pose(poses,record,eye,cal,error_us)
    inverse = rigid(np.linalg.inv(sensor))
    k = np.require(cal['K'],dtype=np.float64,requirements=['C','A'])
    if (k.shape!=(3,3) or not np.isfinite(k).all() or not np.array_equal(k[2],[0,0,1])
            or min(k[0,0],k[1,1])<=0 or type(cal['min_support'])!=int or cal['min_support']<1
            or not np.isfinite(cal['max_spread_mm']) or cal['max_spread_mm']<0):
        raise ValueError('invalid grid calibration')
    ranging = record.kind in RANGE_SHAPES
    if ranging and tuple(cal.get('grid',[8,8])) != valid.shape[::-1]:
        raise ValueError('range grid does not match calibration')
    if _native is not None and base_xyz.dtype==np.float64:
        return _grid(base_xyz,inverse,k,grid,valid,ranging,cal,centers)
    p = transform(base_xyz,inverse)
    q = np.einsum('...j,ij->...i',p,k)
    visible = np.isfinite(q).all(axis=-1)&(q[...,2]>0)
    xy = np.full(q[...,:2].shape,-1.)
    np.divide(q[...,:2],q[...,2:],out=xy,where=visible[...,None])
    x,y = np.rint(xy).astype(int).transpose(2,0,1)
    visible &= (x>=0)&(y>=0)&(x<valid.shape[1])&(y<valid.shape[0])
    result = np.full(valid.shape,np.nan)
    # No nearest-neighbor filling across surfaces. Report one residual per zone.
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
    if centers is not None:
        points = base_xyz[visible]
        for axis in range(3):
            sums = np.bincount(ids,weights=points[:,axis],minlength=valid.size)
            centers.reshape(-1,3)[zones[keep],axis] = sums[zones[keep]]/n[keep]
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


def thermal_visibility(stereo, tof, rays, ranges, sensor, k, clearance_mm):
    """Screen downward thermal rays against a time-matched ToF depth grid.

    Tabletop simulation only. Test the final clearance_mm of vertical approach
    at 1 mm height intervals, excluding the last 6 mm surface tolerance.
    Unknown or occluded samples veto the association. This cannot establish
    visibility outside the sampled segment or within a finite sensor pixel.
    """
    if not np.isfinite(clearance_mm) or not 7 <= clearance_mm <= 200:
        raise ValueError('invalid vertical visibility interval')
    direction = rays['direction']
    origin = rays['origin_mm']
    valid = (rays['valid'] & np.isfinite(direction).all(-1) & (direction[...,2] < -.2)
             & np.isfinite(stereo).all(-1) & np.isfinite(tof).all(-1)
             & (np.linalg.norm(stereo-tof,axis=-1) <= 8)
             & (origin[2]-tof[...,2] > clearance_mm))
    if not valid.any():
        return valid
    height = np.linspace(6,clearance_mm,int(np.ceil(clearance_mm))-5)
    dirs = direction[valid]
    travel = (tof[valid,2,None]+height-origin[2])/dirs[:,2,None]
    xyz = origin + travel[...,None]*dirs[:,None,:]
    local = np.einsum('...i,ij->...j',xyz-sensor[:3,3],sensor[:3,:3])
    q = np.einsum('...j,ij->...i',local,k)
    inside = np.isfinite(q).all(-1) & (q[...,2] > 0)
    uv = np.full_like(q[...,:2],-1.)
    np.divide(q[...,:2],q[...,2:],out=uv,where=inside[...,None])
    x,y = np.rint(uv).astype(int).transpose(2,0,1)
    rows,cols = ranges.shape[:2]
    inside &= (x>=0)&(x<cols)&(y>=0)&(y<rows)
    depth = np.full(inside.shape,np.nan)
    depth[inside] = np.linalg.norm(ranges[y[inside],x[inside]]-sensor[:3,3],axis=1)
    valid[valid] = (inside & np.isfinite(depth) &
                    (np.linalg.norm(local,axis=2)+2 < depth)).all(axis=1)
    return valid
