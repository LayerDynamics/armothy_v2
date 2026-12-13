"""OH4 optical trial. Classify diffuse colors only at projected candidate points."""
import numpy as np


def dominance(primary, competitor):
    """Relative channel margin with a dark-pixel noise floor."""
    value = primary.astype(np.float32)
    return np.where(value >= 32, (value-competitor)/np.maximum(value, 1), 0.)


def hue_match(image, reference, tolerance=.055):
    """Compare normalized chromaticity. Reject dark or nearly neutral pixels."""
    x = image.astype(np.float32)
    ref = np.asarray(reference, np.float32)
    norm = x/np.maximum(x.sum(axis=-1, keepdims=True), 1)
    return ((x.max(axis=-1) >= 32) & (np.ptp(norm, axis=-1) > .12)
            & (np.max(abs(norm-ref/ref.sum()), axis=-1) <= tolerance))


def reflected_paint(samples, reference):
    """Separate diffuse paint color from a bounded achromatic reflection."""
    paint = np.asarray(reference, float)
    chroma = paint - paint.mean()
    gain = samples @ chroma / (chroma @ chroma)
    glare = samples.mean(axis=1) - gain * paint.mean()
    residual = samples - gain[:, None]*paint - glare[:, None]
    valid = ((gain >= .35) & (gain <= 1.5) & (glare >= -6) & (glare <= 40)
             & (abs(residual) <= 5).all(axis=1))
    return valid, gain, glare


def classify(image, mask, calibration, xyz):
    pose = calibration['base_from_rgb']
    point = pose[:3,:3].T @ (np.asarray(xyz) - pose[:3,3])
    if not np.isfinite(point).all() or point[2] <= 0:
        return None
    uv = np.asarray(calibration['K']) @ point
    x, y = np.rint(uv[:2]/uv[2]).astype(int)
    if not (2 <= x < image.shape[1]-2 and 2 <= y < image.shape[0]-2):
        return None
    roi = np.s_[y-2:y+3, x-2:x+3]
    if mask[roi].any():
        return None
    samples = image[roi].astype(float).reshape(-1,3)
    best = np.argmax(samples, axis=1)
    ranked = np.sort(samples, axis=1)
    valid = dominance(ranked[:,2], ranked[:,1]) >= .35
    votes = np.bincount(best[valid], minlength=3)
    if votes.max() >= 20:
        return ('red','green','blue')[votes.argmax()]


def inspect_station(bench, tray=False, target=(220,-240)):
    """Stereo silhouettes and RGB taken at a single frozen physics step."""
    from vial_stereo import vial_stereo
    left, mask = bench.cast('overhead_cam')
    right, _ = bench.cast('overhead_right_cam')
    rgb, blocked = bench.cast('oh4_rgb')
    pose = bench.cal['base_from_left'].copy()
    height = 8 if tray else 0
    pose[2,3] -= height
    fit = vial_stereo(left, right, mask, dict(bench.cal, base_from_left=pose))
    xyz = fit['scene_vial_centers_base_mm'] + [0,0,height]
    if tray:
        xyz = xyz[np.linalg.norm(xyz[:,:2]-target,axis=1) <= 5]
    else:
        xyz = xyz[np.linalg.norm(xyz[:,:2]-getattr(bench,'pick_xy',(-160,-240)),axis=1) <= 12]
    color = classify(rgb, blocked, bench.cal['rgb'], xyz[0]) if len(xyz)==1 else None
    return color, rgb, bench.plant.data.time, xyz


def locate_red(image, expected, *, held=False):
    return locate_color(image, expected, 'red', held=held)


def locate_color(image, expected, color, *, held=False, bounds=None):
    """One vial of the requested color. Return image evidence only."""
    import cv2
    r, g, b = image.astype(np.int16).transpose(2, 0, 1)
    channel = {'red':r, 'green':g}[color]
    competitor = np.maximum(g if color=='red' else r,b)
    pixels = (dominance(channel, competitor) >= .35).astype(np.uint8)
    _, _, stats, centers = cv2.connectedComponentsWithStats(pixels, connectivity=8)
    indices = np.flatnonzero(stats[1:, cv2.CC_STAT_AREA] >= 20) + 1
    fragments = indices
    if held and bounds is not None and len(indices) == 1:
        # A jaw can split off a narrow edge. A small component can only
        # supplement a full detection inside its predicted silhouette.
        extra = np.flatnonzero((stats[1:, 4] < 20) & (stats[1:, 4] >= 8)) + 1
        extra = [i for i in extra if np.all(stats[i,:2] >= bounds[0])
                 and np.all(stats[i,:2]+stats[i,2:4]-1 <= bounds[1])]
        if len(extra) == 1:
            fragments = np.append(indices, extra)
    if held and len(fragments) == 2:
        # Only accept fragments within one projected vial and separated
        # by the simulated yellow jaw. Never count the occluder as vial area.
        parts = stats[fragments]
        low = parts[:, :2].min(axis=0)
        high = (parts[:, :2]+parts[:, 2:4]).max(axis=0)
        points = centers[fragments]
        compact = max(high-low) <= 22 if bounds is None else (
            np.all(low >= bounds[0]) and np.all(high-1 <= bounds[1]))
        if (np.all(low > 0) and np.all(high < image.shape[1::-1])
                and compact and np.linalg.norm(points-expected, axis=1).max() <= 14):
            samples = np.rint(np.linspace(*points, 17)).astype(int)
            u, v = np.unique(samples, axis=0).T
            paint = [234,186,22]
            jaw = hue_match(image[v,u], paint, .075) | reflected_paint(image[v,u], paint)[0]
            if jaw.sum() >= 2:
                center = np.average(points, weights=parts[:,4], axis=0)
                error = float(np.linalg.norm(center-expected))
                return ('matched' if error <= 9 else 'displaced', center.tolist(),
                        int(parts[:,4].sum()), error)
    if len(indices) != 1:
        return ('missing' if not len(indices) else 'ambiguous'), None, 0, None
    i = indices[0]
    x, y, w, h, area = stats[i]
    if x == 0 or y == 0 or x+w == image.shape[1] or y+h == image.shape[0] or max(w,h) > 48:
        return 'unsupported', None, int(area), None
    error = float(np.linalg.norm(centers[i] - expected))
    if not np.isfinite(error):
        return 'unsupported', None, int(area), None
    # Trial tolerance accounts for a partial silhouette. This is a bearing
    # consistency check, never a triangulated center or grasp accuracy bound.
    return 'matched' if error <= 9 else 'displaced', centers[i].tolist(), int(area), error


class ColorTrack:
    """Frame-synchronous observation of a known upright vial, independent of scoring."""
    def __init__(self, bench):
        import copy
        self.view = copy.copy(bench)
        self.view.rays = bench.rays.copy()
        self.view.rays['oh4_rgb'] = bench.rays['oh4_rgb'][120:360, 160:480]
        self.view.visibility = {}
        self.cal = bench.cal['rgb']
        self.events = []
        self.images = []
        self.color = 'red'
        self.half_extent_mm = None

    def capture(self, phase, predicted_mm, *, filter_detection=None):
        stamp = float(self.view.plant.data.time)
        if self.events and not np.isclose(stamp-self.events[-1]['time_s'], .05, atol=1e-8, rtol=0):
            raise ValueError("Broken OH4 observation cadence")
        pose = self.cal['base_from_rgb']
        point = pose[:3,:3].T @ (np.asarray(predicted_mm)-pose[:3,3])
        if not np.isfinite(point).all() or point[2] <= 0:
            raise ValueError("Invalid OH4 prediction")
        uv = self.cal['K'] @ point
        expected = uv[:2]/uv[2] - [160,120]
        original, _ = self.view.cast('oh4_rgb')
        image = original.copy()
        if filter_detection is not None:
            filter_detection(image)
        if self.color is None:
            choices = [c for c in ('red','green') if locate_color(image,expected,c)[0]=='matched']
            if len(choices)==1:
                self.color = choices[0]
        bounds = None
        if self.half_extent_mm is not None:
            corners = np.mgrid[-1:2:2, -1:2:2, -1:2:2].reshape(3, -1).T
            xyz = point + (corners*self.half_extent_mm) @ pose[:3, :3]
            projected = xyz @ np.asarray(self.cal['K']).T
            pixels = projected[:, :2]/projected[:, 2:] - [160, 120]
            bounds = np.floor(pixels.min(axis=0)), np.ceil(pixels.max(axis=0))
        state, center, area, error = (locate_color(image, expected, self.color, held=4 <= phase <= 8, bounds=bounds)
                                      if self.color else ('ambiguous',None,0,None))
        # Only use earlier bearings to check continuity. An absent observation
        # cannot be filled from a prediction. Scores are not probabilities.
        score = 0.
        if state == 'matched':
            residual = np.asarray(center)-expected
            previous = self.events[-1] if self.events else None
            jump = 0.
            if previous and previous['state']=='matched' and previous['color']==self.color:
                prior = np.subtract(previous['observed_px'],previous['expected_px'])
                jump = float(np.linalg.norm(residual-prior))
            score = float(np.exp(-.5*((error/7)**2+(jump/8)**2)))
            if score < .25:
                state = 'inconsistent'
        self.images.append(original)
        self.events.append(dict(time_s=stamp, phase=int(phase), color=self.color, expected_px=expected.tolist(),
                                observed_px=center, area_px=area, error_px=error, state=state,
                                bearing_score=score))
        return state


def release_ready(now, colors, wrist):
    """Three fresh RGB confirmations plus the latest independent H4 observation."""
    if len(colors) < 3 or not wrist or not np.isfinite(now):
        return False
    recent = colors[-3:]
    return (all(c['phase'] == 8 and c['state'] == 'matched' for c in recent)
            and np.allclose([c['time_s'] for c in recent], now-np.array([.1,.05,0]),
                            rtol=0, atol=1e-8)
            and wrist[-1]['state'] == 'consistent'
            and 0 <= now-wrist[-1]['time_s'] <= .069)
