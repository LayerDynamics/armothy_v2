"""An expired observation must never reach the caller as a fresh pair."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest
import reconstruct as pipeline
from optics_replay import scene
from stream import encode


def test_moving_split_recovery(monkeypatch):
    import benchmark_split
    now = [1_000_000_000]
    def sleep(seconds):
        now[0] += round(seconds*1e9)
    clock = SimpleNamespace(perf_counter_ns=lambda:now[0], sleep=sleep)
    monkeypatch.setattr(pipeline,'time',clock)
    monkeypatch.setattr(benchmark_split,'time',clock)
    result = benchmark_split.benchmark(640,1,500,h4=True,oh4=True,moving=True,
                                       paced=True,drop_expired=True,stall_ms=250)
    assert result['stall_injected'] and result['stall_pair'] == 31
    assert result['delivered_ids'] == list(range(1,31))+list(range(43,61))
    assert result['complete_ids'] == list(range(4,31,4))+list(range(44,61,4))
    assert result['local_images'] == 30
    assert result['dropped'] == 12 and result['late_outputs'] == 0
    assert result['complete'] == result['color_frames'] == 12
    assert result['stats']['expired_before_registration'] == 1
    assert result['stats']['expired_before_stereo'] == 11


@pytest.mark.parametrize('overlap', [False, True])
def test_deadline_recovery(monkeypatch, overlap):
    cal, _, pair, _, _ = scene('CIL914',640,480,930,'bm',seed=231)
    cal['base_from_left'] = np.eye(4)
    mask = np.zeros((480,640),bool)
    masks, packets = {}, []
    for i in range(1,6):
        masks[f'42-1-{i}'] = mask
        packets.append(b''.join(encode(replace(r, pair=i, seq=2*i-1+j, us=i*17000))
                                for j,r in enumerate(pair)))
    now = [100]
    monkeypatch.setattr(pipeline, 'time', SimpleNamespace(perf_counter_ns=lambda:now[0]))
    def trace(name, stage):
        if name == '42-1-3' and stage == 'stereo':
            now[0] = 200
    evaluate = pipeline.evaluate
    def slow(*args, **kw):
        decision = evaluate(*args, **kw)
        if args[0]['reference_us'] == 68000:
            now[0] = 300
        return decision
    monkeypatch.setattr(pipeline, 'evaluate', slow)
    seen = []
    def deadline(left, right):
        assert left.pair == right.pair
        return [None,99,150,250,400][left.pair-1]
    stats = pipeline.reconstruct(packets,cal,{},masks,
        lambda name,r: seen.append((name,r['deadline_ns'])), trace=trace,
        overlap=overlap, deadline_ns=deadline)
    assert seen == [('42-1-5',400)]
    for key in ('unmapped_deadline','expired_before_stereo','expired_before_registration',
                'expired_at_delivery','products'):
        assert stats[key] == 1
    assert stats['unpaired'] == 0
