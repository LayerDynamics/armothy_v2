import os
import subprocess
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import reconstruct
import usb_clock as clock
from optics_replay import scene
from stream import encode


def test_wire(monkeypatch):
    if not os.getenv('VISION_FIXTURE'):
        pytest.skip('external VISION_FIXTURE path required')
    binary = os.environ['VISION_FIXTURE']+'-clock'
    subprocess.run(['cc','-std=c99','-Werror','-I',Path(__file__).resolve().parents[1]/'protocol',
                    '-x','c','-','-o',binary],input=b'''
#include "vision.h"
#include <stdio.h>
int main(void) {
    uint8_t packet[VISION_CLOCK_BYTES];
    vision_clock_reply(packet, 0xfabc0011, 42, 7, 8589934612ULL);
    return fwrite(packet, 1, sizeof(packet), stdout) != sizeof(packet);
}
''',check=True)
    packet = subprocess.check_output([binary])
    monkeypatch.setattr(clock.secrets,'randbits',lambda n:0xfabc0011)
    def transfer(*args, timeout):
        assert args == (192,67,17,0xfabc,28) and timeout == 20
        return reply
    port = SimpleNamespace(ctrl_transfer=transfer)
    reply = packet
    assert clock.probe(port,42).tick_us == 8589934612
    with pytest.raises(ValueError):
        clock.probe(port,43)
    for reply in (packet[:-1],bytes(28),packet[:20]+bytes(8)):
        with pytest.raises(ValueError):
            clock.probe(port,42)


def samples(delay=100000):
    return [clock.Probe(i,42,1,t,t*1000-delay,t*1000+delay)
            for i,t in enumerate((10000,260000,510000))]


def model(points):
    return clock.LiveDeadline(points,rate_ppm=100,max_age_us=300000,exposure_error_us=5)


def test_clock_failures():
    a,b,c = samples()
    for bad in ([a,b],[a,b,replace(c,epoch=2)],[a,b,replace(c,device=1)],
                [a,b,replace(c,token=1)],[a,b,replace(c,tick_us=520000)],[a,c,b]):
        with pytest.raises(ValueError):
            model(bad)


def test_deadline_pipeline(monkeypatch):
    now = [530000000]
    fake = SimpleNamespace(perf_counter_ns=lambda:now[0])
    for module in (clock,reconstruct):
        monkeypatch.setattr(module,'time',fake)
    cal, _, pair, _, _ = scene('CIL914',640,480,930,'bm',seed=231)
    cal['base_from_left'] = np.eye(4)
    l,r = [replace(x,us=520000) for x in pair]
    deadline = model(samples())
    limit = deadline(l,r)
    assert 569800000 < limit < 570000000
    assert deadline(replace(l,flags=7),replace(r,flags=7)) == limit+50000000
    for changes in (dict(epoch=2),dict(calibration=4),dict(flags=1),dict(us=520091),
                    dict(exposure=0),dict(pair=2)):
        assert deadline(l,replace(r,**changes)) is None
    assert model(samples(2000000))(l,r) is None
    for stamp, key in [(530000000,'products'),(580000000,'expired_before_stereo'),
                       (900000000,'unmapped_deadline')]:
        now[0] = stamp
        stats = reconstruct.reconstruct([encode(l)+encode(r)], cal, {},
            {'42-1-1':np.zeros((480,640),bool)}, lambda *args:None, deadline_ns=deadline)
        assert stats[key] == 1
