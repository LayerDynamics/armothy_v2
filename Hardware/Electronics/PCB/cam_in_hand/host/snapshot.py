"""Conservative co-registration at the binocular exposure midpoint.

Requires calibrated integration windows and a bound on unmodelled relative
scene motion after device/robot pose compensation, including angular effects.
"""
import math
from stream import LEFT, RIGHT, RANGE_SHAPES, RANGE, THERMAL, VALID, MIDPOINT


def timing(pair, observations, timing_cal, residual_mm_s, budget_mm):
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
        if not identified(a) or (a.kind not in RANGE_SHAPES and a.kind != THERMAL):
            continue
        if a.kind==THERMAL and a.payload[0] not in (0,1):
            continue
        key='range' if a.kind in RANGE_SHAPES else f'thermal_{a.payload[0]}'
        if key not in sources or abs(a.us-ref)<abs(sources[key].us-ref):
            sources[key]=a
    for key in ('left','right','range','thermal_0','thermal_1'):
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
        status.update(worst_time_us=bound,motion_bound_mm=mm,usable=mm<=budget_mm)
        if not status['usable']:
            status['reason']='motion budget exceeded'
    if all(report['channels'][k]['usable'] for k in ('left','right')):
        skew = report['skew_us'] + timing_cal['left'] + timing_cal['right']
        report['worst_skew_us'] = skew
        if skew > 100:
            for k in ('left','right'):
                report['channels'][k].update(usable=False,reason='uncertain stereo alignment')
    report['timing_complete']=all(c['usable'] for c in report['channels'].values())
    return report


def evaluate(result, aux, report, policy, consumed):
    """Classify an observation. Keep raw residuals even for rejected data."""
    import numpy as np
    from fusion import auxiliary
    reasons = []
    fresh = {}
    for key, name in [((RANGE, 0), 'range'), ((THERMAL, 0), 'thermal_0'),
                      ((THERMAL, 1), 'thermal_1')]:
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
    zones = limit('min_range_zones', len(source.payload)//6 if source else 2268)
    cells = limit('min_thermal_cells_per_half', 384)
    spacing = limit('max_subpage_gap_us')
    if None in (sigma, disagreement, zones, cells, spacing):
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
    for half in (0, 1):
        data = result.get(f'thermal_{half}_C')
        if data is None or not cells or np.isfinite(data).sum() < cells:
            reasons.append(f'thermal_{half}_coverage')
    if spacing and all((THERMAL, h) in aux for h in (0, 1)):
        gap = abs(aux[THERMAL, 0].us - aux[THERMAL, 1].us)
        if gap > spacing:
            reasons.append('subpage_gap')
    if not reasons:
        consumed.update({k: a.us for k, a in aux.items()})
    return dict(complete=not reasons, reasons=reasons, fresh=fresh)
