"""Conservative co-registration at the binocular exposure midpoint.

Requires calibrated integration windows and a bound on unmodelled relative
scene motion after device/robot pose compensation, including angular effects.
"""
import math
from stream import RANGE_L9
from stream import LEFT, RIGHT, RANGE_SHAPES, RANGE, THERMAL, VALID, MIDPOINT, HAND_IMAGE


H4 = 'H4-optical-v1'


def h4_optical(cal):
    """Explicit revision boundary. Absent channels can never select H4."""
    profile = cal.get('sensor_profile')
    if profile is None:
        return False
    if profile != H4:
        raise ValueError('unknown sensor profile')
    hand = cal.get('hand') or {}
    revision = hand.get('revision')
    if (type(revision) is not int or not 0x48040001 <= revision <= 0x4804ffff
            or not hand.get('camera') or not cal.get('range')
            or not cal.get('timing') or not cal.get('snapshot')
            or 'thermal' in cal or 'thermal' in cal['timing'].get('uncertainty_us', {})
            or {'min_thermal_cells_per_half','max_subpage_gap_us'} & cal['snapshot'].keys()):
        raise ValueError('inconsistent H4 optical calibration')
    return True


def timing(pair, observations, timing_cal, residual_mm_s, budget_mm, *, split=False, h4=False):
    l,r = pair
    def identified(a):
        return (a.device,a.epoch,a.calibration)==(l.device,l.epoch,l.calibration)
    def measured(a):
        return (a.flags & (VALID|MIDPOINT))==3 and a.us>0 and a.exposure>0
    if ((l.kind,r.kind)!=(LEFT,RIGHT) or not identified(r) or not l.calibration
        or l.pair!=r.pair or not measured(l) or not measured(r)
        or abs(l.us-r.us)>100 or l.flags!=r.flags):
        raise ValueError('no measured stereo reference')
    if not (math.isfinite(residual_mm_s) and residual_mm_s>=0 and
            math.isfinite(budget_mm) and budget_mm>0):
        raise ValueError('missing motion bound or spatial budget')
    ref=(l.us+r.us)/2
    report={'reference_us':ref,'skew_us':abs(l.us-r.us),'channels':{}}
    sources={'left':l,'right':r}
    for a in observations:
        if not identified(a) or (a.kind not in RANGE_SHAPES and a.kind not in (THERMAL,HAND_IMAGE)):
            continue
        if a.kind==THERMAL and a.payload[0] not in (0,1):
            continue
        key='hand_camera' if a.kind==HAND_IMAGE else ('range' if a.kind in RANGE_SHAPES else f'thermal_{a.payload[0]}')
        if key not in sources or abs(a.us-ref)<abs(sources[key].us-ref):
            sources[key]=a
    if h4 and not split:
        raise ValueError('H4 requires a separate wrist')
    channels = ('left','right','range') + (() if h4 else ('thermal_0','thermal_1'))
    for key in channels + (('hand_camera',) if split else ()):
        a=sources.get(key)
        err=timing_cal.get('thermal' if key.startswith('thermal') else key)
        status=report['channels'][key]={'usable':False}
        if a is None:
            status['reason']='missing'
            continue
        status.update(offset_us=a.us-ref, duration_us=a.exposure, sequence=a.seq)
        if not measured(a) or err is None or not math.isfinite(err) or err<0:
            status['reason']='unknown window or timing uncertainty'
            continue
        bound=abs(a.us-ref)+a.exposure/2+err
        mm=bound*residual_mm_s/1e6
        status.update(uncertainty_us=err,worst_time_us=bound,motion_bound_mm=mm,usable=mm<=budget_mm)
        if not status['usable']:
            status['reason']='motion budget exceeded'
    if all(report['channels'][k]['usable'] for k in ('left','right')):
        skew = report['skew_us'] + timing_cal['left'] + timing_cal['right']
        report['worst_skew_us'] = skew
        if skew > 100:
            for k in ('left','right'):
                report['channels'][k].update(usable=False,reason='uncertain stereo alignment')
    halves = ('thermal_0','thermal_1')
    if not h4 and all('uncertainty_us' in report['channels'][k] for k in halves):
        gap = abs(sources['thermal_0'].us-sources['thermal_1'].us)
        report['subpage_gap_us'] = gap
        report['worst_subpage_gap_us'] = gap + sum(report['channels'][k]['uncertainty_us']
                                                  for k in halves)
    report['timing_complete']=all(c['usable'] for c in report['channels'].values())
    return report


def evaluate(result, aux, report, policy, consumed, *, split=False, h4=False):
    """Classify an observation. Keep raw residuals even for rejected data."""
    import numpy as np
    from fusion import auxiliary
    reasons = []
    fresh = {}
    required = [((RANGE, 0), 'range'), ((THERMAL, 0), 'thermal_0'),
                ((THERMAL, 1), 'thermal_1')]
    if h4:
        if not split:
            raise ValueError('H4 requires a separate wrist')
        required = [((RANGE, 0), 'range')]
    if split:
        required.append(((HAND_IMAGE,0),'hand_camera'))
    for key, name in required:
        a = aux.get(key)
        fresh[name] = a is not None and a.us > consumed.get(key, -1)
        if a is None:
            reasons.append('missing_' + name)
        elif not fresh[name]:
            reasons.append('reused_' + name)
    if not report or not report['timing_complete']:
        reasons.append('timing')
    def limit(name, maximum=None):
        v = policy.get(name) if isinstance(policy, dict) else None
        if type(v) not in (float, int) or not math.isfinite(v) or v <= 0:
            return None
        if maximum is not None and (type(v) is not int or v > maximum):
            return None
        return v
    sigma = limit('max_sigma_mm')
    disagreement = limit('max_residual_mm')
    source = aux.get((RANGE, 0))
    if split and source is not None and source.kind!=RANGE_L9:
        reasons.append('wrong_range_profile')
    zones = limit('min_range_zones', len(source.payload)//6 if source else 2268)
    cells = limit('min_thermal_cells_per_half', 384)
    spacing = limit('max_subpage_gap_us')
    if split:
        minimum = limit('min_hand_pixels',1280*800)
        indices = result.get('hand_stereo_index')
        if not minimum or indices is None or np.count_nonzero(indices>=0)<minimum:
            reasons.append('hand_camera_coverage')
    if None in (sigma, disagreement, zones) or (not h4 and None in (cells, spacing)):
        reasons.append('missing_or_invalid_policy')
    a = aux.get((RANGE, 0))
    residual = result.get('range_residual_mm')
    if a is not None and residual is not None:
        raw, valid = auxiliary(a)
        seen = np.isfinite(residual) & valid
        result['range_sigma_mm'] = raw['sigma'].copy()
        result['range_status'] = raw['status'].copy()
        result['range_target_count'] = raw['count'].copy()
        uncertain = seen & (raw['sigma'] > sigma) if sigma else np.zeros_like(seen)
        conflict = seen & (np.abs(residual) > disagreement) if disagreement else np.zeros_like(seen)
        usable = seen & ~uncertain & ~conflict
        if not sigma or not disagreement:
            usable[:] = False
        result['range_usable'] = usable
        result['range_disagreement'] = conflict
        if uncertain.any():
            reasons.append('uncertain_range')
        if conflict.any():
            reasons.append('range_disagreement')
        if not zones or int(usable.sum()) < zones:
            reasons.append('range_coverage')
    else:
        reasons.append('no_range_association')
    for half in (() if h4 else (0, 1)):
        data = result.get(f'thermal_{half}_C')
        if data is None or not cells or np.isfinite(data).sum() < cells:
            reasons.append(f'thermal_{half}_coverage')
    if not h4 and spacing and all((THERMAL, h) in aux for h in (0, 1)):
        gap = (report or {}).get('worst_subpage_gap_us')
        if gap is None or not math.isfinite(gap) or gap > spacing:
            reasons.append('subpage_gap')
    if not reasons:
        consumed.update({k: a.us for k, a in aux.items()})
    return dict(complete=not reasons, reasons=reasons, fresh=fresh)


def thermal_observation(result):
    """Include validated chess pages inline at their own poses, without changing eligibility."""
    import numpy as np

    if result.get('scene_hand_veto'):
        return None
    pages = []
    for half in (0, 1):
        prefix = f'async_thermal_{half}_'
        if prefix+'C' not in result:
            continue
        def field(key):
            return result[prefix+key]
        cells = np.indices((24, 32)).sum(axis=0) % 2 == half
        values = field('C')[cells]
        valid = field('valid')[cells] & np.isfinite(values)
        encoded = np.full(384, None, dtype=object)
        encoded[valid] = np.rint(values[valid]*100).astype(int)
        pages.append(dict(half=half, source=field('source').tolist(),
                          midpoint_us=int(field('us')), age_us=float(field('age_us')),
                          window_radius_us=float(field('window_us')),
                          motion_bound_mm=float(field('motion_bound_mm')),
                          stereo_time_usable=bool(field('stereo_time_usable')),
                          base_from_sensor=field('base_from_sensor').tolist(),
                          valid_cells=int(valid.sum()), centiC=encoded.tolist()))
    if not pages:
        return None
    return dict(layout='row_major_chess_xy_sum_mod_2', width=32, height=24,
                reference_us=float(result['reference_us']), pages=pages)
