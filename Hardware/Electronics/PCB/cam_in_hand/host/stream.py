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
LEFT, RIGHT, RANGE, THERMAL, CALIBRATION, HEALTH, RANGE_L9, HAND_IMAGE = range(1, 9)
RANGE_SHAPES = {RANGE: (8,8), RANGE_L9: (42,54)}
DISCONNECT = 9  # Host archive only. Never accept this type from USB.
STREAM_GAP = 10  # Host-only decoder loss, without a confirmed disconnect.
OH4_RGB = 11  # VGA centre crop, RGB888, independent exposure window


def valid_id(value):
    return type(value) is int and 1 <= value <= 0xffffffff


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
    def __init__(self, *, archive=False):
        self.archive = archive
        self.buf = bytearray()
        self.stats = Counter()
        self.recovering = False

    def feed(self, chunk, *, report_loss=False):
        """Optionally yield None at the start of each damaged byte region."""
        self.buf.extend(chunk)
        while len(self.buf) >= 4:
            if not self.buf.startswith(b'AVIS'):
                k = self.buf.find(b'AVIS')
                k = k if k >= 0 else len(self.buf)-3
                self.stats['discarded_bytes'] += k
                del self.buf[:k]
                if report_loss and not self.recovering:
                    self.recovering = True
                    yield None
                continue
            if len(self.buf) < HEADER.size:
                return
            magic, ver, kind, flags, *fields = HEADER.unpack_from(self.buf)
            size, crc, reserved, check = fields[-4:]
            image_size = 1280*800 if flags & PRECISION else 640*480
            sizes = {LEFT: image_size, RIGHT: image_size, HAND_IMAGE: image_size,
                     RANGE: 384, RANGE_L9: 13608, THERMAL: 769, OH4_RGB: 320*240*3}
            if self.archive:
                sizes[DISCONNECT] = 1
                sizes[STREAM_GAP] = 1
            if (ver != 1 or reserved or kind not in (*sizes, CALIBRATION, HEALTH) or flags & ~7
                or (kind in (HAND_IMAGE, OH4_RGB) and fields[3]!=0)
                or (kind==OH4_RGB and flags & PRECISION)
                or not 0 < size <= sizes.get(kind,65536)
                or size != sizes.get(kind,size) or zlib.crc32(self.buf[:52]) != check):
                self.stats['bad_header'] += 1
                del self.buf[:4]
                if report_loss and not self.recovering:
                    self.recovering = True
                    yield None
                continue
            if len(self.buf) < size+56:
                return
            payload = bytes(self.buf[56:56+size])
            if zlib.crc32(payload) != crc:
                self.stats['bad_payload'] += 1
                # A CRC-checked header bounds this payload. Its image bytes
                # must never be reinterpreted as an embedded AVIS record.
                del self.buf[:56+size]
                if report_loss and not self.recovering:
                    self.recovering = True
                    yield None
                continue
            del self.buf[:56+size]
            self.recovering = False
            self.stats['records'] += 1
            yield Record(kind, flags, *fields[:-4], payload)


class Pairs:
    """One sequence and retirement history per physical device."""
    def __init__(self):
        self.devices = {}
        self.stats = Counter()

    def state(self, device):
        if device not in self.devices:
            self.devices[device] = DevicePairs(self.stats)
        return self.devices[device]

    @property
    def pending(self):
        return {(dev,k):v for dev,state in self.devices.items()
                for k,v in state.pending.items()}

    def accept(self, r):
        invalid = r is not None and (not valid_id(r.device) or
                                    (r.kind != STREAM_GAP and not valid_id(r.epoch)))
        if invalid:
            self.stats['invalid_identity'] += 1
        if invalid or r is None or r.kind == STREAM_GAP:
            self.stats['stream_gaps'] += 1
            # Never retire a working session on an unidentified record.
            affected = (self.devices.values() if r is None or not valid_id(r.device)
                        else (self.state(r.device),))
            for state in affected:
                self.stats['orphan'] += len(state.pending)
                state.pending.clear()
            return
        return self.state(r.device).accept(r)


class DevicePairs:
    """A single connected device. The producer assigns one global sequence."""
    def __init__(self, stats):
        self.session = None
        self.retired = set()
        self.pending = OrderedDict()
        self.stats = stats
        self.last = None
        self.completed = -1
        self.times = (0,0)

    def accept(self, r):
        key = r.device, r.epoch
        if r.kind==DISCONNECT:
            self.stats['disconnects'] += 1
            self.retired.add(key)
            if self.session is not None:
                self.retired.add(self.session)
                self.stats['orphan'] += len(self.pending)
            self.pending.clear()
            self.session = self.last = None
            return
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
    decoder, pairs = Decoder(archive=bool(args.replay)), Pairs()
    start = last = time.monotonic()
    with args.archive.open('xb') as out:
        try:
            for chunk in chunks(args):
                out.write(chunk)
                for r in decoder.feed(chunk, report_loss=True):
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
