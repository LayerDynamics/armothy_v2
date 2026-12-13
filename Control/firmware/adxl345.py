"""ADXL345 vibration acquisition; no motor control or joint-angle estimates.

Uses the SMBus-compatible methods supplied by smbus2. All data are read from
stream FIFO in coherent six-byte bursts. Timestamps bracket host retrieval,
not the sensor's unexposed sample time. Source: Analog Devices ADXL345 Rev G.
"""
from dataclasses import dataclass
import struct
import time


class SensorFault(RuntimeError):
    pass


@dataclass(frozen=True)
class AccelerationBatch:
    address: int
    read_start_ns: int
    read_end_ns: int
    output_rate_hz: int
    raw_xyz: tuple[tuple[int, int, int], ...]
    acceleration_m_s2: tuple[tuple[float, float, float], ...]


class ADXL345:
    """100 Hz, full resolution, +/-4g, stream FIFO; nominal uncalibrated scale.

    A full FIFO, overrun, ID/configuration error or bus error faults this
    acquisition. Recovery is explicit configure(), never automatic. Two
    addresses are supported; an I2C bus cannot distinguish identical addresses.
    This is a commissioning reader, not a verified real-time capture backend.
    """
    CONFIG = {0x2D: 0x08, 0x2C: 0x0A, 0x31: 0x09,
              0x38: 0x90, 0x2E: 0x00}
    SCALE = 9.80665 / 256.0

    def __init__(self, bus, address=0x53, clock=time.monotonic_ns):
        if address not in (0x53, 0x1D):
            raise ValueError('ADXL345 address must be 0x53 or 0x1D')
        self.bus, self.address, self.clock = bus, address, clock
        self.ready = False

    def configure(self):
        self.ready = False
        try:
            if self.bus.read_byte_data(self.address, 0x00) != 0xE5:
                raise SensorFault('ADXL345 identity mismatch')
            self.bus.write_byte_data(self.address, 0x2D, 0x00)
            self.bus.write_byte_data(self.address, 0x38, 0x00)  # Flush FIFO.
            for register in (0x2E, 0x31, 0x2C, 0x38, 0x2D):
                self.bus.write_byte_data(self.address, register, self.CONFIG[register])
            self._verify_configuration()
        except OSError as exc:
            raise SensorFault(f'I2C configuration failed: {exc}') from exc
        self.ready = True

    def _verify_configuration(self):
        for register, expected in self.CONFIG.items():
            if self.bus.read_byte_data(self.address, register) != expected:
                raise SensorFault(f'ADXL345 configuration changed at 0x{register:02x}')

    def read_batch(self, verify_config: bool = False):
        if not self.ready:
            raise SensorFault('Explicit configure() required before acquisition')
        start = self.clock()
        try:
            # Detect reset or an unexpected other writer; no fabricated zero samples.
            if verify_config:
                self._verify_configuration()
            interrupt = self.bus.read_byte_data(self.address, 0x30)
            count = self.bus.read_byte_data(self.address, 0x39) & 0x3F
            if interrupt & 1 or count >= 32:
                raise SensorFault('ADXL FIFO full/overrun: acquisition continuity lost')
            samples = []
            for _ in range(count):
                data = self.bus.read_i2c_block_data(self.address, 0x32, 6)
                if len(data) != 6:
                    raise SensorFault('Incomplete acceleration sample')
                samples.append(struct.unpack('<hhh', bytes(data)))
            # Catch a backlog that grew while this batch was being drained.
            if (self.bus.read_byte_data(self.address, 0x30) & 1 or
                    (self.bus.read_byte_data(self.address, 0x39) & 0x3F) >= 32):
                raise SensorFault('ADXL FIFO overflow during retrieval')
            end = self.clock()
            if end < start:
                raise SensorFault('Host monotonic clock moved backwards')
            raw = tuple(samples)
            return AccelerationBatch(self.address, start, end, 100, raw,
                                     tuple(tuple(v*self.SCALE for v in xyz) for xyz in raw))
        except (OSError, SensorFault, ValueError) as exc:
            self.ready = False
            if isinstance(exc, SensorFault):
                raise
            raise SensorFault(f'ADXL retrieval failed: {exc}') from exc

    def standby(self):
        self.ready = False
        self.bus.write_byte_data(self.address, 0x2D, 0x00)
