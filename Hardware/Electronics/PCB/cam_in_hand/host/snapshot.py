"""Conservative co-registration at the binocular exposure midpoint.

Requires calibrated integration windows and a bound on unmodelled relative
scene motion after device/robot pose compensation, including angular effects.
"""
import math
from stream import LEFT, RIGHT, RANGE, THERMAL, VALID, MIDPOINT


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
        if not identified(a) or a.kind not in (RANGE,THERMAL):
            continue
        if a.kind==THERMAL and a.payload[0] not in (0,1):
            continue
        key='range' if a.kind==RANGE else f'thermal_{a.payload[0]}'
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
