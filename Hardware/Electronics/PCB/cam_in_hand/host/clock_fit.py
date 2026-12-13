"""Fit one hand-to-overhead epoch from paired common-event timestamps."""
import argparse
import json
import math
from fractions import Fraction
from stream import valid_id

MAX_CLOCK_ERROR_US = 1000


def fit(data):
    """Use endpoint slope and bound every interval under a relative rate limit."""
    fields = ('hand_device','overhead_device','hand_epoch','overhead_epoch',
              'event','hand_us','overhead_us')
    events = data['events']
    if not isinstance(events,list) or len(events)<3:
        raise ValueError('need endpoints and an independent interior event')
    rows = [tuple(e[k] for k in fields) for e in events]
    session = rows[0][:4]
    if not all(map(valid_id,session)) or session[0]==session[1] or any(
            row[:4]!=session or any(type(v)!=int or not 0<v<2**48 for v in row)
            for row in rows):
        raise ValueError('invalid or mixed clock sessions')
    ppm,edge = data['relative_rate_ppm'],data['event_error_us']
    if type(ppm)!=int or not 0<ppm<1000000 or type(edge)!=int or not 0<edge<=MAX_CLOCK_ERROR_US:
        raise ValueError('missing bounded relative drift or event uncertainty')
    rate = Fraction(ppm,1000000)
    h0,o0 = rows[0][-2:]
    hn,on = rows[-1][-2:]
    largest = 0
    for a,b in zip(rows,rows[1:]):
        dh,do = b[-2]-a[-2],b[-1]-a[-1]
        if b[4]!=a[4]+1 or min(dh,do)<=0 or abs(do-dh)>rate*dh+2*edge:
            raise ValueError('event gap, clock discontinuity or rate violation')
        largest = max(largest,dh)
    scale = Fraction(on-o0,hn-h0)
    residual = max(abs(o-o0-(h-h0)*scale) for *_,h,o in rows)
    # At each observation, error <= residual + edge. Anywhere between
    # observations the nearest event is at most half the largest gap away.
    bound = math.ceil(residual+edge+(rate+abs(scale-1))*largest/2)+1
    if bound>MAX_CLOCK_ERROR_US:
        raise ValueError('clock uncertainty exceeds registration budget')
    hand,overhead,he,oe = session
    model = dict(valid_us=[h0,hn],overhead_start_us=o0,scale=float(scale),
                 uncertainty_us=bound,hand_device=hand,overhead_device=overhead,
                 hand_epoch=he,overhead_epoch=oe)
    return {f'{he}/{oe}':model}


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input',type=str)
    with open(parser.parse_args().input) as f:
        print(json.dumps(fit(json.load(f)),indent=2))
