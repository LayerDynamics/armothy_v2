"""Independent visual check of the camera axis on stationary textured surfaces."""
from collections import deque

import cv2
import numpy as np

from fusion import rigid


def _patch(image, mask, x, y):
    if x<8 or y<8 or x+8>=image.shape[1] or y+8>=image.shape[0]:
        return None
    region = np.s_[y-8:y+9,x-8:x+9]
    if mask[region].any() or image[region].std()<8:
        return None
    return image[region]


def _match(template, image, mask, ends):
    """Unique peak in a depth-independent corridor, with subpixel refinement."""
    lo = np.maximum(0,np.floor(ends.min(axis=0))-16).astype(int)
    hi = np.minimum(image.shape[::-1],np.ceil(ends.max(axis=0))+17).astype(int)
    if np.any(hi-lo<19):
        return None
    roi = image[lo[1]:hi[1],lo[0]:hi[0]]
    score = cv2.matchTemplate(roi,template,cv2.TM_CCOEFF_NORMED)
    _,peak,_,(x,y) = cv2.minMaxLoc(score)
    if peak<.9 or not (0<x<score.shape[1]-1 and 0<y<score.shape[0]-1):
        return None
    center = lo+[x+8,y+8]
    if _patch(image,mask,*center) is None:
        return None
    neighbors = np.array([[score[y,x-1],score[y,x+1]],[score[y-1,x],score[y+1,x]]])
    curvature = 2*peak-neighbors.sum(axis=1)
    if np.any(curvature<.02):
        return None
    score[max(y-3,0):y+4,max(x-3,0):x+4] = -1
    if score.max()>peak-.1:
        return None
    return center+.5*(neighbors[:,1]-neighbors[:,0])/curvature


class AxisCheck:
    """Ordered replay only. History belongs to a single uninterrupted epoch."""
    def __init__(self):
        self.frames = deque(maxlen=12)
        self.last = None

    def observe(self,image,mask,pose,us,camera,window_us,*,max_age_us,min_baseline_mm):
        if not all(type(v) in (int,float) and np.isfinite(v) and v>0
                   for v in (max_age_us,min_baseline_mm,us,window_us)):
            raise ValueError('invalid visual timing or baseline')
        pose = rigid(pose)
        k,d = np.asarray(camera['K'],float),np.asarray(camera['D'],float)
        if camera['projection']!='pinhole' or np.any(d) or np.any(k[:2,2]!=np.rint(k[:2,2])):
            raise ValueError('axis check requires rectified pinhole and integral principal point')
        if self.frames and us==self.frames[-1][0]:
            _,window,old,view,hidden = self.frames[-1]
            if (window_us==window and np.array_equal(pose,old)
                    and np.array_equal(image,view) and np.array_equal(mask,hidden)):
                return self._copy()
            return None
        if self.frames and us<self.frames[-1][0]:
            return None
        self.last = None
        current = (us,window_us,pose.copy(),image.copy(),mask.copy())
        while self.frames and us-self.frames[0][0]>max_age_us:
            self.frames.popleft()
        candidates = []
        for stamp,window,old,view,hidden in self.frames:
            if us-stamp+window+window_us>max_age_us:
                continue
            relative = old[:3,:3].T @ pose[:3,:3]
            origin = old[:3,:3].T @ (pose[:3,3]-old[:3,3])
            baseline = np.linalg.norm(np.cross(origin,relative[:,2]))
            if baseline>=min_baseline_mm:
                candidates.append((baseline,stamp,view,hidden,origin,relative[:,2]))
        self.frames.append(current)
        patch = _patch(image,mask,*k[:2,2].astype(int))
        if not candidates or patch is None:
            return None
        baseline,stamp,view,hidden,origin,axis = max(candidates,key=lambda row:row[:2])
        # Search the complete local interval without using the ToF estimate.
        ends = (origin+np.array([[100.],[350.]])*axis) @ k.T
        if (ends[:,2]<=0).any():
            return None
        pixel = _match(patch,view,hidden,ends[:,:2]/ends[:,2:])
        if pixel is None:
            return None
        ray = np.linalg.solve(k,np.r_[pixel,1.])
        matrix = np.column_stack((axis,-ray))
        depth,other = np.linalg.lstsq(matrix,-origin,rcond=None)[0]
        miss = np.linalg.norm(origin+depth*axis-other*ray)
        if not (100<=depth<=350 and other>0 and miss<=.5 and baseline/depth>=.15):
            return None
        self.last = dict(base_mm=pose[:3,3]+pose[:3,2]*depth,previous_us=stamp,
                         baseline_mm=float(baseline),ray_miss_mm=float(miss))
        return self._copy()

    def _copy(self):
        if self.last is not None:
            return dict(self.last,base_mm=self.last['base_mm'].copy())
