"""Output-encoder decoding, independent of GPIO or motor-control hardware.

Feed EVERY timestamped A/B edge from two phase-offset optical sensors.
This module never generates motor pulses. Counts remain unreferenced until
the caller supplies a physically established home position. Sensor polarity,
direction, optical phase, capture bandwidth and slot count need bench checks.
"""
from __future__ import annotations

from dataclasses import dataclass
import math


class EncoderFault(RuntimeError):
    """The count can no longer be trusted; a new physical reference is needed."""


@dataclass(frozen=True)
class EncoderReading:
    count: int
    position_rad: float | None
    last_edge_ns: int | None
    referenced: bool
    fault: str | None


class QuadratureEncoder:
    """x4 decoder: 00 -> 01 -> 11 -> 10 -> 00 is positive.

    Slot count is optical cycles per OUTPUT revolution, not motor steps.
    Arbitrary startup A/B phase does not establish an absolute joint angle.
    Invalid two-bit jumps and reversed timestamps latch a fault. Re-homing
    is explicit; subsequent valid edges never silently clear that fault.
    """

    _CYCLE = (0b00, 0b01, 0b11, 0b10)

    def __init__(self, slots: int, direction: int = 1):
        if type(slots) is not int or slots < 1:
            raise ValueError("slots must be a positive integer")
        if type(direction) is not int or direction not in (-1, 1):
            raise ValueError("direction must be -1 or +1")
        self.slots = slots
        self.direction = direction
        self.count = 0
        self._phase = None
        self._timestamp = None
        self._last_edge = None
        self._reference = None
        self._fault = None

    @property
    def counts_per_revolution(self) -> int:
        return 4 * self.slots

    @property
    def radians_per_count(self) -> float:
        return math.tau / self.counts_per_revolution

    @staticmethod
    def _input(a: int, b: int, timestamp_ns: int) -> int:
        if type(a) not in (int, bool) or a not in (0, 1):
            raise ValueError("A must be a digital 0 or 1")
        if type(b) not in (int, bool) or b not in (0, 1):
            raise ValueError("B must be a digital 0 or 1")
        if type(timestamp_ns) is not int or timestamp_ns < 0:
            raise ValueError("timestamp_ns must be a nonnegative monotonic integer")
        return (int(a) << 1) | int(b)

    def _fail(self, message: str):
        self._fault = message
        self._reference = None
        raise EncoderFault(message)

    def update(self, a: int, b: int, timestamp_ns: int) -> EncoderReading:
        phase = self._input(a, b, timestamp_ns)
        if self._fault:
            raise EncoderFault(self._fault)
        if self._timestamp is not None and timestamp_ns < self._timestamp:
            self._fail("encoder events arrived out of timestamp order")
        if self._phase is None:
            self._phase = phase
            self._timestamp = timestamp_ns
            return self.reading()
        if phase == self._phase:
            self._timestamp = timestamp_ns
            return self.reading()
        if self._timestamp is not None and timestamp_ns == self._timestamp:
            self._fail("distinct encoder edges have indistinguishable timestamps")
        delta = (self._CYCLE.index(phase) - self._CYCLE.index(self._phase)) % 4
        if delta not in (1, 3):
            self._fail("both encoder bits changed: lost edge or invalid phase")
        self.count += self.direction * (1 if delta == 1 else -1)
        self._phase = phase
        self._timestamp = timestamp_ns
        self._last_edge = timestamp_ns
        return self.reading()

    def reference(self, position_rad: float, a: int, b: int,
                  timestamp_ns: int) -> EncoderReading:
        """Call only after a real, repeatable reference has been established.

        The integration must perform the homing sequence and stop first. A
        switch level alone, or an arbitrary software zero, does not prove home.
        This explicit operation also clears a previously latched count fault.
        """
        phase = self._input(a, b, timestamp_ns)
        if isinstance(position_rad, bool) or not math.isfinite(position_rad):
            raise ValueError("reference position must be finite radians")
        self._phase = phase
        self._timestamp = timestamp_ns
        self._last_edge = None
        self.count = 0
        self._reference = position_rad
        self._fault = None
        return self.reading()

    @property
    def phase(self) -> int | None:
        return self._phase

    def reset(self) -> None:
        """Zero count and clear fault/reference while preserving the current A/B phase."""
        self.count = 0
        self._last_edge = None
        self._reference = None
        self._fault = None

    def reading(self) -> EncoderReading:
        referenced = self._reference is not None and self._fault is None
        position = (self._reference + self.count * self.radians_per_count
                    if referenced else None)
        return EncoderReading(self.count, position, self._last_edge,
                              referenced, self._fault)
