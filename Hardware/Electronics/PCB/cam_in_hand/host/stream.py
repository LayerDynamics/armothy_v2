"""Incremental AVIS bulk receiver. Device timestamps are in microseconds."""
import argparse
from collections import Counter, OrderedDict
from dataclasses import dataclass
import json
from pathlib import Path
import struct
import time
import zlib

HEADER = struct.Struct('<4sBBHIIIIQIIIIII')
VALID, MIDPOINT, PRECISION = 1, 2, 4
LEFT, RIGHT, RANGE, THERMAL, CALIBRATION, HEALTH, RANGE_L9 = range(1, 8)
RANGE_SHAPES = {RANGE: (8,8), RANGE_L9: (42,54)}


@dataclass(frozen=True)
class Record:
    kind: int
    flags: int
    device: int
    epoch: int
    seq: int
    pair: int
    us: int
    exposure: int
    calibration: int
    payload: bytes


def encode(r):
    h = HEADER.pack(b'AVIS', 1, r.kind, r.flags, r.device, r.epoch, r.seq,
                    r.pair, r.us, r.exposure, r.calibration, len(r.payload),
                    zlib.crc32(r.payload), 0, 0)
    return h[:52] + struct.pack('<I', zlib.crc32(h[:52])) + r.payload


class Decoder:
    def __init__(self):
        self.buf = bytearray()
        self.stats = Counter()

    def feed(self, chunk):
        self.buf.extend(chunk)
        while len(self.buf) >= HEADER.size:
            if not self.buf.startswith(b'AVIS'):
                k = self.buf.find(b'AVIS')
                k = k if k >= 0 else len(self.buf)-3
                self.stats['discarded_bytes'] += k
                del self.buf[:k]
                continue
            magic, ver, kind, flags, *fields = HEADER.unpack_from(self.buf)
            size, crc, reserved, check = fields[-4:]
            image_size = 1280*800 if flags & PRECISION else 640*480
            sizes = {LEFT: image_size, RIGHT: image_size, RANGE: 384, RANGE_L9: 13608, THERMAL: 769}
            if (ver != 1 or reserved or kind not in range(1,8) or flags & ~7
                or not 0 < size <= sizes.get(kind,65536)
                or size != sizes.get(kind,size) or zlib.crc32(self.buf[:52]) != check):
                self.stats['bad_header'] += 1
                del self.buf[:4]
                continue
            if len(self.buf) < size+56:
                return
            payload = bytes(self.buf[56:56+size])
            if zlib.crc32(payload) != crc:
                self.stats['bad_payload'] += 1
                del self.buf[:4]
                continue
            del self.buf[:56+size]
            self.stats['records'] += 1
            yield Record(kind, flags, *fields[:-4], payload)


class Pairs:
    """A single connected device. The producer assigns one global sequence."""
    def __init__(self):
        self.session = None
        self.retired = set()
        self.pending = OrderedDict()
        self.stats = Counter()
        self.last = None
        self.completed = -1
        self.times = (0,0)

    def accept(self, r):
        key = r.device, r.epoch
        if key in self.retired:
            self.stats['retired'] += 1
            return
        if key != self.session:
            if self.session:
                self.retired.add(self.session)
                self.stats['orphan'] += len(self.pending)
            self.pending.clear()
            self.session, self.last, self.completed = key, None, -1
            self.times = (0,0)
        if self.last is not None:
            delta = (r.seq-self.last) & 0xffffffff
            if not 0 < delta < 2**31:
                self.stats['replayed'] += 1
                return
            if delta > 1:
                self.stats['lost_records'] += delta-1
                self.stats['orphan'] += len(self.pending)
                self.pending.clear()
        self.last = r.seq
        if r.kind not in (LEFT, RIGHT):
            self.stats['auxiliary'] += 1
            return
        if r.pair <= self.completed:
            self.stats['late'] += 1
            return
        other = self.pending.pop(r.pair, None)
        if other is None:
            if len(self.pending) >= 4:
                self.pending.popitem(last=False)
                self.stats['orphan'] += 1
            self.pending[r.pair] = r
            return
        if self.completed >= 0:
            self.stats["missing_pairs"] += r.pair-self.completed-1
        self.completed = r.pair
        for p in list(self.pending):
            if p < r.pair:
                self.pending.pop(p)
                self.stats['orphan'] += 1
        if (r.kind == other.kind or r.flags != other.flags
            or (r.flags & 3) != 3 or not r.calibration
            or r.calibration != other.calibration or not min(r.exposure,other.exposure)
            or abs(r.us-other.us) > 100):
            self.stats['rejected'] += 1
            return
        pair = (r,other) if r.kind == LEFT else (other,r)
        if any(eye.us <= prev for eye,prev in zip(pair,self.times)):
            self.stats['clock_faults'] += 1
            return
        self.times = (pair[0].us,pair[1].us)
        self.stats['pairs'] += 1
        return pair


def chunks(args):
    if args.replay:
        with args.replay.open('rb') as f:
            yield from iter(lambda: f.read(65536), b'')
    else:
        import usb.core
        vid,pid = (int(v,16) for v in args.usb.split(':'))
        dev = usb.core.find(idVendor=vid,idProduct=pid)
        if dev is None:
            raise SystemExit('USB device absent')
        cfg = dev.get_active_configuration()
        endpoints = [ep for intf in cfg if intf.bInterfaceClass == 255
                     for ep in intf if ep.bEndpointAddress & 128 and ep.bmAttributes & 3 == 2]
        if len(endpoints) != 1:
            raise SystemExit('Expected exactly one vendor bulk IN endpoint')
        while True:
            yield bytes(endpoints[0].read(65536, timeout=2000))


def main():
    p = argparse.ArgumentParser()
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument('--replay',type=Path)
    group.add_argument('--usb',help='VID:PID in hex')
    p.add_argument('--archive',type=Path,required=True)
    args = p.parse_args()
    decoder, pairs = Decoder(), Pairs()
    start = last = time.monotonic()
    with args.archive.open('xb') as out:
        try:
            for chunk in chunks(args):
                out.write(chunk)
                for r in decoder.feed(chunk):
                    pair = pairs.accept(r)
                    if pair:
                        pairs.stats['max_skew_us'] = max(pairs.stats['max_skew_us'],
                                                          abs(pair[0].us-pair[1].us))
                now = time.monotonic()
                if now-last >= 1:
                    print(json.dumps(dict(decoder.stats | pairs.stats,
                          received_pairs_per_s=pairs.stats['pairs']/(now-start))),flush=True)
                    last = now
        finally:
            print(json.dumps(dict(decoder.stats | pairs.stats,
                             trailing_bytes=len(decoder.buf),unpaired=len(pairs.pending))))


if __name__ == '__main__':
    main()
