"""Independent monochrome stereo marker observation. No actuator interface."""
from itertools import permutations
import cv2
import numpy as np
from fusion import rigid, observation_pose


def centroids(image, threshold):
    """Require three isolated, unsaturated light spots in the complete image."""
    count,labels,stats,_ = cv2.connectedComponentsWithStats((image>threshold).astype('uint8'))
    if count!=4:
        return None
    centers = []
    for label,(x,y,w,h,n) in enumerate(stats[1:],1):
        if (n<4 or max(w,h)>16 or x<1 or y<1 or x+w>=image.shape[1]
                or y+h>=image.shape[0] or max(w,h)>2*min(w,h)):
            return None
        area = np.s_[y:y+h,x:x+w]
        if np.any(image[area]==255):
            return None
        weights = np.where(labels[area]==label,image[area].astype(float)-threshold,0.)
        m = cv2.moments(weights)
        centers.append((x+m['m10']/m['m00'],y+m['m01']/m['m00']))
    return np.asarray(centers)


def _edges(points):
    return np.linalg.norm(points-np.roll(points,1,axis=0),axis=1)


class MarkerRig:
    """Match an asymmetric, calibrated rigid triangle without a pose prior."""
    def __init__(self,cal):
        cfg = cal['markers']
        self.target = np.asarray(cfg['wrist_mm'],float)
        self.threshold = cfg['threshold']
        self.edge = cfg['edge_tolerance_mm']
        self.pixel = cfg['reprojection_px']
        self.limit = cfg['pose_error_px']
        self.window = dict(max_age_us=cfg['max_age_us'],max_gap_us=cal['max_gap_us'],
                           wrist_from_sensor=np.eye(4))
        if (self.target.shape!=(3,3) or not np.isfinite(self.target).all()
                or type(self.threshold)!=int or not 0<self.threshold<254
                or not all(type(v) in (int,float) and np.isfinite(v) and v>0
                           for v in (self.edge,self.pixel,self.limit,self.window['max_age_us']))):
            raise ValueError('invalid marker calibration')
        self.lengths = _edges(self.target)
        if (np.min(np.diff(np.sort(self.lengths)))<=2*self.edge
                or np.linalg.matrix_rank(self.target-self.target.mean(axis=0),tol=self.edge)<2):
            raise ValueError('marker geometry cannot uniquely identify orientation')
        self.right = rigid(cal['right_from_left'])
        self.base = rigid(cal['base_from_left'])
        self.size = tuple(cal['size'])
        self.lenses = [(np.asarray(cal['K_'+eye],float),np.asarray(cal['D_'+eye],float))
                       for eye in ('left','right')]
        self.model = cv2.fisheye if cal.get('projection')=='fisheye' else cv2

    def _project(self,fit):
        pixels = []
        for transform,(k,d) in zip((fit,self.right@fit),self.lenses):
            points = self.target@transform[:3,:3].T+transform[:3,3]
            if (points[:,2]<=0).any():
                raise ValueError('marker behind camera')
            pixels.append(self.model.projectPoints(points[:,None,:],np.zeros(3),np.zeros(3),k,d)[0][:,0])
        return np.stack(pixels)

    def _refine(self,fit,observed):
        # Minimize the error in both images. Treating triangulated XYZ errors
        # as isotropic overweights the poorly resolved depth coordinate.
        def increment(model,step):
            trial = model.copy()
            trial[:3,:3] = cv2.Rodrigues(step[:3])[0] @ model[:3,:3]
            trial[:3,3] += step[3:]
            return trial
        offsets = np.diag([1e-6]*3+[1e-4]*3)
        residual = self._project(fit)-observed
        for _ in range(8):
            jac = np.column_stack([((self._project(increment(fit,s))-observed-residual)/s[i]).ravel()
                                   for i,s in enumerate(offsets)])
            step,_,rank,_ = np.linalg.lstsq(jac,-residual.ravel(),rcond=None)
            if rank<6 or not np.isfinite(step).all():
                raise ValueError('degenerate marker projection')
            for scale in (1.,.5,.25,.125):
                trial = increment(fit,scale*step)
                error = self._project(trial)-observed
                if np.linalg.norm(error)<np.linalg.norm(residual):
                    fit,residual = trial,error
                    break
            else:
                break
            if np.linalg.norm(step)<1e-6:
                break
        return fit,float(np.linalg.norm(residual,axis=2).max())

    def estimate(self,pair):
        """Caller supplies a synchronized, calibrated pair from the receiver."""
        rays,spots = [],[]
        for record,(k,d) in zip(pair,self.lenses):
            image = np.frombuffer(record.payload,np.uint8).reshape(self.size[::-1])
            uv = centroids(image,self.threshold)
            if uv is None:
                return None
            spots.append(uv)
            rays.append(self.model.undistortPoints(uv[:,None,:],k,d).reshape(3,2))
        matches = []
        for order in permutations(range(3)):
            ids = list(order)
            p = cv2.triangulatePoints(np.eye(3,4),self.right[:3],rays[0].T,rays[1][ids].T)
            if np.any(abs(p[3])<1e-10):
                continue
            xyz = (p[:3]/p[3]).T
            if not np.isfinite(xyz).all() or (xyz[:,2]<=0).any():
                continue
            for labels in permutations(range(3)):
                idx = list(labels)
                cloud = xyz[idx]
                if np.max(abs(_edges(cloud)-self.lengths))>self.edge:
                    continue
                center = self.target.mean(axis=0)
                u,_,vt = np.linalg.svd((cloud-cloud.mean(axis=0)).T @ (self.target-center))
                u[:,-1] *= np.linalg.det(u@vt)
                fit = np.eye(4)
                fit[:3,:3] = u@vt
                fit[:3,3] = cloud.mean(axis=0)-fit[:3,:3]@center
                observed = np.stack((spots[0][idx],spots[1][ids][idx]))
                try:
                    fit,error = self._refine(fit,observed)
                except (ValueError,np.linalg.LinAlgError):
                    continue
                if error<=self.pixel:
                    matches.append((self.base@fit,error,observed))
        return matches[0] if len(matches)==1 else None

    def compare(self,pair,samples,errors):
        """Project the reported wrist pose only after independent identification."""
        measured = self.estimate(pair)
        if measured is None:
            return dict(marker_status='unidentified')
        fit,error,spots = measured
        result = dict(diagnostic_marker_base_from_wrist=fit,marker_fit_px=error,
                      marker_pixels=np.stack(spots),marker_status='missing_pose')
        residuals = []
        for i,side in enumerate(('left','right')):
            try:
                wrist = observation_pose(samples,pair[i],pair[i],self.window,errors[side])
            except ValueError:
                return result
            view = np.linalg.inv(self.base) @ wrist
            if i:
                view = self.right @ view
            xyz = self.target @ view[:3,:3].T + view[:3,3]
            if (xyz[:,2]<=0).any():
                return dict(result,marker_status='behind_camera')
            uv = self.model.projectPoints(xyz[:,None,:],np.zeros(3),np.zeros(3),*self.lenses[i])[0]
            residuals.append(np.linalg.norm(uv[:,0]-spots[i],axis=1))
        worst = float(np.max(residuals))
        return dict(result,marker_pose_error_px=worst,
                    marker_status='projection_only' if worst<=self.limit else 'disagreement')
