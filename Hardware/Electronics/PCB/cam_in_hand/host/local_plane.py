"""Local camera-axis diagnostic on a flat surface. Never a grasp authorization."""
import numpy as np
import cv2
from fusion import rigid


def axis_intersection(points,base_from_camera,mask,principal,*,max_residual_mm,
                      max_neighbor_mm,min_cosine):
    """Fit nine measured zone centers and intersect the hand optical axis.

    Caller supplies motion-compensated, time-gated points with invalid,
    multi-target and high-sigma zones set to NaN. Return None for insufficient
    evidence. The result contains no absolute accuracy or visibility guarantee.
    """
    points = np.asarray(points,dtype=np.float64)
    camera = rigid(base_from_camera)
    if (points.shape!=(42,54,3) or mask.dtype!=bool or mask.ndim!=2
            or np.shape(principal)!=(2,) or not np.isfinite(principal).all()
            or not all(type(v) in (float,int) and np.isfinite(v) and v>0
                       for v in (max_residual_mm,max_neighbor_mm,min_cosine)) or min_cosine>1):
        raise ValueError('invalid axis test geometry or limits')
    x,y = np.rint(principal).astype(int)
    if not (0<=y<mask.shape[0] and 0<=x<mask.shape[1]) or mask[y,x]:
        return None
    with np.errstate(invalid='ignore'):
        q = (points-camera[:3,3]) @ camera[:3,:3]
    valid = np.isfinite(q).all(axis=-1)&(q[:,:,2]>0)
    if not valid.any():
        return None
    # Angular distance to the optical axis, measured in the hand camera.
    uv = np.full((42,54,2),np.inf)
    np.divide(q[:,:,:2],q[:,:,2,None],out=uv,where=valid[:,:,None])
    distances = np.hypot(uv[:,:,0],uv[:,:,1])
    j,i = np.unravel_index(np.argmin(distances),valid.shape)
    if not (0<j<41 and 0<i<53 and valid[j-1:j+2,i-1:i+2].all()):
        return None
    patch = q[j-1:j+2,i-1:i+2]
    if any(np.max(np.linalg.norm(np.diff(patch,axis=a),axis=2))>max_neighbor_mm
           for a in (0,1)):
        return None
    # The four surrounding cells must enclose the ray. Never extrapolate.
    corners = uv[[j-1,j-1,j+1,j+1],[i-1,i+1,i+1,i-1]].astype(np.float32)
    if not cv2.isContourConvex(corners) or cv2.pointPolygonTest(corners,(0.,0.),False)<=0:
        return None
    data = patch.reshape(-1,3)
    center = data.mean(axis=0)
    _,singular,axes = np.linalg.svd(data-center,full_matrices=False)
    normal = axes[-1]
    residual = float(np.max(abs((data-center)@normal)))
    if singular[1]<=1e-6 or residual>max_residual_mm or abs(normal[2])<min_cosine:
        return None
    depth = (center@normal)/normal[2]
    if not np.isfinite(depth) or depth<=0:
        return None
    if normal[2]>0:
        normal = -normal
    return dict(base_mm=camera[:3,3]+camera[:3,2]*depth,
                normal_base=camera[:3,:3]@normal,center_zone=(int(i),int(j)),
                max_residual_mm=residual)
