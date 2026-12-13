"""Validate one continuous OH3 capture against independently observed exposure intervals."""
import csv
import hashlib
import json
import sys
import re
import struct
from pathlib import Path
from main.mode import generate
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'host'))
from stream import Decoder, Pairs

EYES = ('left','right')
FIELDS = ['profile_sha256','device','revision','epoch','trigger','edge_us'] + [
    f'{eye}_{field}_us' for eye in EYES for field in ('open','close','error','eof')]


def electronics(log, digest):
    profiles = 0
    for line in log:
        if 'profile=' in line:
            profiles += 1
            if profiles != 1 or f'profile={digest} PSRAM=' not in line:
                raise ValueError('Unexpected boot or profile')
        if 'OH3TIME' not in line:
            continue
        match = re.search(r'OH3TIME,((?:[0-9]+,){7}0),END',line)
        if not profiles or not match or line.count('OH3TIME') != 1:
            raise ValueError('Malformed timing row, missing profile or trace loss')
        yield tuple(map(int,match[1].split(',')[:-1]))


def wire_records(source):
    decoder = Decoder()
    previous = None
    while block := source.read(65536):
        for r in decoder.feed(block,report_loss=True):
            if r is None or (previous is not None and r.seq != (previous+1)&0xffffffff):
                raise ValueError('Damaged USB stream or sequence gap')
            previous = r.seq
            yield r
    if decoder.buf:
        raise ValueError('Truncated USB stream')


def check_batch(records, profile, digest, v, verified, pairs):
    timing = profile['timing']
    tag, left, right = (next(records,None) for _ in range(3))
    for r,kind in zip((tag,left,right),(5,1,2)):
        if r is None or (r.device,r.epoch,r.kind,r.pair)!=(v['device'],v['epoch'],kind,v['trigger']):
            raise ValueError('USB trigger, eye or session mismatch')
    if (tag.flags,tag.us,tag.exposure,tag.calibration)!=(1,0,0,0) or len(tag.payload)!=180:
        raise ValueError('Invalid timing record')
    if struct.unpack_from('<4s64sQQ',tag.payload)!=(b'TIM1',digest.encode(),v['left_eof_us'],v['right_eof_us']):
        raise ValueError('USB profile or completion mismatch')
    history = [(i,t) for i,t in struct.iter_unpack('<IQ',tag.payload[84:]) if i]
    if len(set(i for i,t in history))!=len(history):
        raise ValueError('Duplicated event')
    pairs.accept(tag)
    for eye,r in zip(EYES,(left,right)):
        w = timing[eye]
        eof = v[eye+'_eof_us']
        hits = [(i,t) for i,t in history if w['min_eof_us']<=eof-t<=w['max_eof_us']]
        if hits!=[(v['trigger'],v['edge_us'])]:
            raise ValueError('USB exposure lacks a unique common edge')
        flags = 1 | (4 if profile['width']==1280 else 0)
        expected = (flags|2,v['edge_us']+w['midpoint_offset_us'],w['duration_us'],timing['revision']) if verified else (flags,eof,0,0)
        if (r.flags,r.us,r.exposure,r.calibration)!=expected:
            raise ValueError('Incorrect exposure metadata')
        accepted = pairs.accept(r)
        if bool(accepted) != (verified and eye=='right'):
            raise ValueError('Host admission mismatch')


def assess(raw, stream, uart, usb=None, verified=False):
    generate(raw, 'OH3')
    profile = json.loads(raw)
    timing = profile.get('timing')
    if not timing:
        raise ValueError('Calibrated profile required')
    digest = hashlib.sha256(raw).hexdigest()
    observed = electronics(uart,digest)
    rows = csv.DictReader(stream, strict=True)
    if rows.fieldnames != FIELDS:
        raise ValueError(f'Expected columns {FIELDS}')
    previous = None
    worst = 0
    count = 0
    records = wire_records(usb) if usb is not None else None
    pairs = Pairs()
    for row in rows:
        def reject(reason):
            raise ValueError(f'Line {rows.line_num} - {reason}')
        if None in row or row['profile_sha256'] != digest:
            reject('wrong profile or extra fields')
        values = {}
        for k in FIELDS[1:]:
            cell = row[k]
            if not cell or not cell.isascii() or not cell.isdecimal() or not 0<int(cell)<2**63:
                reject(f'invalid {k}')
            values[k] = int(cell)
        v = values
        if next(observed,None) != tuple(v[k] for k in (
                'device','revision','epoch','trigger','edge_us','left_eof_us','right_eof_us')):
            reject('optical and UART records disagree')
        if any(v[k]!=timing[k] for k in ('device','revision')) or max(v['epoch'],v['trigger'])>0xffffffff:
            reject('device, revision or counter mismatch')
        edge = v['edge_us']
        if previous is not None:
            if v['epoch']!=previous['epoch'] or v['trigger']!=previous['trigger']+1:
                reject('epoch change or trigger discontinuity')
            if abs((edge-previous['edge_us'])*profile['fps']-1000000)>=500000:
                reject('ambiguous frame interval')
            if min(v[e+'_eof_us'] for e in EYES)<=max(previous[e+'_eof_us'] for e in EYES):
                reject('pair completion interleaving')
        else:
            first = edge
        mids = []
        errors = []
        for eye in EYES:
            t = timing[eye]
            start,end,error,eof = (v[f'{eye}_{k}_us'] for k in ('open','close','error','eof'))
            if end-start<=2*error or end+error>eof:
                reject(f'{eye} impossible optical interval')
            if previous and start-error<=previous[eye+'_close_us']+previous[eye+'_error_us']:
                reject(f'{eye} overlapping exposures')
            if not t['min_eof_us']<=eof-edge<=t['max_eof_us']:
                reject(f'{eye} completion outside calibrated window')
            if abs(end-start-t['duration_us'])>2*error:
                reject(f'{eye} inconsistent fixed exposure')
            # Work in half microseconds, including conservative endpoint bounds.
            mid2 = start+end
            if abs(mid2-2*(edge+t['midpoint_offset_us']))+2*error>2*t['uncertainty_us']:
                reject(f'{eye} midpoint outside calibrated uncertainty')
            mids.append(mid2)
            errors.append(error)
        worst = max(worst,abs(mids[0]-mids[1])+2*sum(errors))
        if worst>200:
            reject('skew bound exceeds 100 us')
        if records is not None:
            check_batch(records,profile,digest,v,verified,pairs)
        previous = v
        count += 1
    if next(observed,None) is not None:
        raise ValueError('Unmatched UART measurements')
    if count<2:
        raise ValueError('Need consecutive observations')
    if records is not None and next(records,None) is not None:
        raise ValueError('Extra USB records')
    return dict(scope='observed timing only' if records is None else 'optical, UART and USB',
                verified_headers=verified if records is not None else None,
                profile_sha256=digest,device=v['device'],
                revision=v['revision'],epoch=v['epoch'],pairs=count,
                worst_skew_bound_us=worst/2,observed_edge_hz=(count-1)*1e6/(edge-first),
                target_hz=profile['fps'])


def inspect_run(raw, folder, verified=False):
    with (folder/'optical.csv').open(newline='') as stream, (folder/'uart.log').open() as log, \
            (folder/'overhead.avis').open('rb') as wire:
        return assess(raw,stream,log,wire,verified)


def build(source,dest,board,evidence):
    raw = Path(source).read_bytes() if source else None
    header = generate(raw,board)
    if evidence:
        if not raw or board != 'OH3':
            raise ValueError('OH3 evidence requires a matching profile')
        report = inspect_run(raw,Path(evidence))
        if report['pairs'] < report['target_hz']:
            raise ValueError('Need at least one nominal second of consecutive timing evidence')
        print(json.dumps(report))
    Path(dest).write_text(header+'\nconst bool timing_verified = '+('true' if evidence else 'false')+';\n')


if __name__=='__main__':
    if sys.argv[1]=='--build':
        build(*sys.argv[2:])
    elif sys.argv[1] in ('--diagnostic','--verified'):
        print(json.dumps(inspect_run(Path(sys.argv[2]).read_bytes(),Path(sys.argv[3]),
                                     sys.argv[1]=='--verified'),indent=2))
    else:
        profile,trace,uart = map(Path,sys.argv[1:])
        with trace.open(newline='') as stream, uart.open() as log:
            print(json.dumps(assess(profile.read_bytes(),stream,log),indent=2))
