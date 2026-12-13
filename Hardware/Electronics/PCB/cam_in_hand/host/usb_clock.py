"""EP0 probe and conservative device-to-host clock bounds for live AVIS."""
from dataclasses import dataclass
import secrets
import struct
import time
import zlib

from stream import LEFT, RIGHT, VALID, MIDPOINT, PRECISION, valid_id

WIRE = struct.Struct('<4sIIIQI')


@dataclass(frozen=True)
class Probe:
    token: int
    device: int
    epoch: int
    tick_us: int
    before_ns: int
    after_ns: int


def probe(port, expected):
    token = secrets.randbits(32)
    before = time.perf_counter_ns()
    packet = bytes(port.ctrl_transfer(0xc0, 0x43, token & 65535, token >> 16,
                                      WIRE.size, timeout=20))
    after = time.perf_counter_ns()
    if len(packet) != WIRE.size:
        raise ValueError('short clock reply')
    magic, echo, device, epoch, tick, crc = WIRE.unpack(packet)
    if (magic != b'CLK1' or echo != token or device != expected or not valid_id(device)
            or not epoch or not tick or crc != zlib.crc32(packet[:-4])):
        raise ValueError('invalid clock reply')
    return Probe(token, device, epoch, tick, before, after)


class LiveDeadline:
    """Immutable snapshot of recent probes from one connection, one host boot."""

    def __init__(self, samples, *, rate_ppm, max_age_us, exposure_error_us):
        self.samples = tuple(samples)
        if (len(self.samples) < 3 or any(type(x) is not int or x <= 0 for x in
                (rate_ppm, max_age_us, exposure_error_us)) or rate_ppm >= 1000000):
            raise ValueError('missing clock or exposure bounds')
        self.rate = rate_ppm
        self.age = max_age_us
        self.error = exposure_error_us
        first = self.samples[0]
        tokens = set()
        previous = None
        for p in self.samples:
            if (not valid_id(p.device) or not valid_id(p.epoch)
                    or (p.device,p.epoch) != (first.device,first.epoch)
                    or p.token in tokens or not 0 < p.before_ns <= p.after_ns
                    or p.tick_us <= 0 or (previous and (p.tick_us <= previous.tick_us
                    or p.before_ns < previous.after_ns))):
                raise ValueError('inconsistent clock session')
            tokens.add(p.token)
            previous = p
        for p in self.samples:
            lo, hi = self._bounds(p.tick_us)
            if lo > hi:
                raise ValueError('clock drift exceeds bound')

    def _bounds(self, tick_us):
        lows, highs = [], []
        for p in self.samples:
            delta = (tick_us - p.tick_us)*1000
            margin = 1001 + (abs(delta)*self.rate + 999999)//1000000
            lows.append(p.before_ns + delta - margin)
            highs.append(p.after_ns + delta + margin)
        return max(lows), min(highs)

    def __call__(self, left, right):
        last = self.samples[-1]
        now = time.perf_counter_ns()
        if (not last.after_ns <= now <= last.after_ns + self.age*1000
                or (left.kind,right.kind) != (LEFT,RIGHT)
                or not valid_id(left.pair) or left.pair != right.pair
                or not valid_id(left.calibration) or left.calibration != right.calibration
                or left.flags != right.flags or left.flags not in
                (VALID|MIDPOINT, VALID|MIDPOINT|PRECISION)
                or abs(left.us-right.us) + 2*self.error > 100):
            return None
        starts = []
        for r in (left,right):
            if ((r.device,r.epoch) != (last.device,last.epoch) or r.exposure <= 0
                    or not self.samples[0].tick_us <= r.us <= last.tick_us + self.age):
                return None
            lo, hi = self._bounds(r.us)
            half = (r.exposure*500 + self.error*1000)
            half += (half*self.rate + 999999)//1000000
            if lo > hi or hi-lo > 2_000_000 or hi+half > now:
                return None
            starts.append(lo-half)
        return min(starts) + (100_000_000 if left.flags & PRECISION else 50_000_000)
