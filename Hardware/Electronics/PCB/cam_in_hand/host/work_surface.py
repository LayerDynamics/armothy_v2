"""Experimental fixed overhead reconstruction for a dominant, near-level bench.

Fit stereo measurements only. Keep fitted samples separate from raw depth.
No robot actions, configured bench height or ground-truth object identities.
"""
import cv2
import numpy as np


def fit_surface(base, blocked):
    """Estimate z=ax+by+c and identify contiguous measured interior support."""
    valid = np.isfinite(base).all(axis=2) & ~blocked
    # Stratified subsample for a bounded solve. Reject undersampled scenes.
    points = base[::4,::4][valid[::4,::4]]
    if len(points) < 500:
        return None
    x = np.column_stack((points[:,:2], np.ones(len(points))))
    z = points[:,2]
    beta = np.array([0.,0.,np.median(z)])
    for _ in range(5):
        keep = abs(z-np.einsum('ij,j->i',x,beta)) < 20
        if keep.mean() < .70:
            return None
        design = x[keep]
        if np.linalg.svd(design[:,:2]-design[:,:2].mean(0),compute_uv=False)[-1] < 40*np.sqrt(len(design)):
            return None
        beta = np.linalg.lstsq(design,z[keep],rcond=None)[0]
    if np.linalg.norm(beta[:2]) > .05:
        return None
    normal = np.array([-beta[0],-beta[1],1.])
    delta = np.einsum('...i,i->...',base,normal)-beta[2]
    # Require local support. Do not extend the surface into holes, jaws
    # or coherent height steps inside the global robust-fit cutoff.
    near = valid & (abs(delta)<25)
    def avg(a,k):
        return cv2.boxFilter(a.astype('f'),-1,(k,k),borderType=cv2.BORDER_CONSTANT)
    density = avg(near,51)
    mean = avg(np.where(near,delta,0),51)/np.maximum(density,1/2601)
    count = avg(valid,7)
    values = np.where(valid,delta,0)
    center = avg(values,7)/np.maximum(count,1/49)
    variance = avg(values**2,7)/np.maximum(count,1/49)-center**2
    # A locally flat raised patch can be smaller than the broad fit window.
    distinct = (abs(center)>6) & (variance<4)
    interior = near & (density>=.25) & (abs(mean)<6) & (avg(near,7)>=.70) & ~distinct
    separate = valid & (count>=.70) & (variance<4) & (abs(delta-center)<4) & distinct
    return beta, interior, separate


def plane_samples(base, interior, eye, normal, offset, sensor, calibration, shape):
    """Intersect only measured stereo rays. Count support in the actual ToF grid."""
    ids = np.flatnonzero(interior)
    rays = base.reshape(-1,3)[ids]-eye
    denom = np.einsum('ij,j->i',rays,normal)
    scale = np.zeros_like(denom)
    np.divide(offset-np.dot(eye,normal),denom,out=scale,where=abs(denom)>1e-6)
    points = eye+rays*scale[:,None]
    local = np.einsum('ij,jk->ik',points-sensor[:3,3],sensor[:3,:3])
    uvw = np.einsum('ij,kj->ik',local,np.asarray(calibration['K']))
    good = (scale>0) & (uvw[:,2]>0)
    uv = np.rint(uvw[good,:2]/uvw[good,2:])
    inside = ((uv>=0)&(uv<shape[::-1])).all(axis=1)
    u,v = uv[inside].astype(int).T
    zones = v*shape[1]+u
    radii = np.linalg.norm(local[good][inside],axis=1)
    size = int(np.prod(shape))
    counts = np.bincount(zones,minlength=size)
    lo,hi = np.full(size,np.inf), np.full(size,-np.inf)
    np.minimum.at(lo,zones,radii)
    np.maximum.at(hi,zones,radii)
    supported = (counts>=calibration['min_support']) & (hi-lo<=calibration['max_spread_mm'])
    return supported.reshape(shape),counts.reshape(shape)


def reciprocal_surface(base, blocked, observed, origin, projection, residual, support,
                       *, forward=None):
    """Check the ToF ray and its observed endpoint against rectified stereo.

    projection maps base homogeneous coordinates to rectified left pixels.
    The range endpoint selects a viewing ray only, never the plane fit.
    """
    h,w = blocked.shape
    valid = ~blocked & np.isfinite(base).all(axis=2)
    def project(points, mask):
        q = np.einsum('...i,ji->...j',points,projection[:,:3])+projection[:,3]
        good = np.isfinite(q).all(axis=2) & (q[...,2]>0)
        uv = np.full_like(q[...,:2],-1.)
        np.divide(q[...,:2],q[...,2:],out=uv,where=good[...,None])
        uv = np.rint(uv)
        inside = good & (uv>=0).all(axis=2) & (uv<[w,h]).all(axis=2)
        x,y = uv[inside].astype(int).T
        inside[inside] = mask[y,x]
        return inside
    visible = project(observed,valid)
    result = dict(range_raw_residual_mm=residual, range_raw_support_base_mm=support,
                  range_reciprocal=visible, range_plane_used=np.zeros_like(visible),
                  range_residual_mm=np.where(visible,residual,np.nan),
                  range_support_base_mm=np.where(visible[...,None],support,np.nan))
    fit = fit_surface(base,blocked)
    if fit is None:
        return result
    beta,interior,separate = fit
    normal = np.array([-beta[0],-beta[1],1.])
    vec = observed-origin
    measured = np.linalg.norm(vec,axis=2)
    direction = np.zeros_like(vec)
    np.divide(vec,measured[...,None],out=direction,where=(measured>0)[...,None])
    incidence = np.einsum('...i,i->...',direction,normal)
    distance = np.full_like(measured,np.nan)
    np.divide(beta[2]-np.dot(origin,normal),incidence,out=distance,where=incidence<-.35)
    hit = origin+direction*distance[...,None]
    use = (distance>0) & project(observed,interior) & project(hit,interior)
    if forward is not None:
        eye,sensor,calibration = forward
        supported,counts = plane_samples(base,interior,eye,normal,beta[2],sensor,
                                         calibration,measured.shape)
        result['range_plane_count'] = counts
        use &= supported
    # A zone median near a silhouette may combine different surfaces.
    # Only retain a raw comparison on a separately resolved patch.
    raw = project(observed,separate) & project(support,separate)
    result['range_residual_mm'][~raw] = np.nan
    result['range_support_base_mm'][~raw] = np.nan
    result['range_residual_mm'][use] = (measured-distance)[use]
    result['range_support_base_mm'][use] = hit[use]
    result.update(range_plane_used=use, stereo_plane_coefficients=beta, stereo_plane_interior=interior)
    return result
