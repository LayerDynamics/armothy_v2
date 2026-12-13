"""Pi 5 RP1 encoder capture using a single libgpiod v2 kernel event queue.

Python scheduling delays consumption, not electrical sampling. The bounded kernel
queue can still overflow: sequence gaps and reader failures invalidate all axes.
"""
from datetime import timedelta
from glob import glob
import os
import logging
import threading


DEFAULT_ENCODER_DEBOUNCE_US = 250


class GpiodEncoderEvents:
    def __init__(self, pins, on_edge, on_failure, *, gpiod_module=None, debounce_us=None):
        if gpiod_module is None:
            import gpiod as gpiod_module
        gpiod = gpiod_module
        self._gpiod = gpiod
        self._pins = tuple(pins)
        self._on_edge = on_edge
        self._on_failure = on_failure
        if debounce_us is None:
            raw_env = os.environ.get("ARMOTHY_ENCODER_GLITCH_US")
            debounce_us = DEFAULT_ENCODER_DEBOUNCE_US if raw_env is None else int(raw_env)
        if debounce_us < 0 or debounce_us > 10000:
            raise ValueError("debounce_us must be between 0 and 10000")
        self.debounce_us = int(debounce_us)
        self._stop = threading.Event()
        self._thread = None
        self._seq = 0
        self._timestamp = 0
        self._failed = False
        # Chip numbering differs across Pi kernels; identify RP1 by label.
        path = os.environ.get("ARMOTHY_GPIOCHIP")
        if not path:
            for candidate in sorted(glob("/dev/gpiochip*")):
                with gpiod.Chip(candidate) as chip:
                    if chip.get_info().label == "pinctrl-rp1":
                        path = candidate
                        break
        if not path:
            raise RuntimeError("RP1 GPIO chip not found (ARMOTHY_GPIOCHIP may override)")
        settings_kwargs = dict(
            direction=gpiod.line.Direction.INPUT,
            edge_detection=gpiod.line.Edge.BOTH,
            bias=gpiod.line.Bias.DISABLED,
            event_clock=gpiod.line.Clock.MONOTONIC,
        )
        if self.debounce_us > 0:
            settings_kwargs["debounce_period"] = timedelta(microseconds=self.debounce_us)
        self._request = gpiod.request_lines(
            path, consumer="armothy-encoders",
            config={self._pins: gpiod.LineSettings(**settings_kwargs)},
            event_buffer_size=1024,
        )
        try:
            self.initial_levels = dict(zip(self._pins, (
                int(v == gpiod.line.Value.ACTIVE)
                for v in self._request.get_values(self._pins))))
            # A level snapshot cannot be aligned atomically with queued edges.
            # Require stationary initialization rather than inventing a phase.
            if self._request.wait_edge_events(timedelta(0)):
                raise RuntimeError("Encoders moved during initialization; stop motion and retry")
        except Exception:
            self._request.release()
            raise

    def start(self):
        self._thread = threading.Thread(target=self._run, name="pi5-encoder-events", daemon=True)
        self._thread.start()

    def poll(self):
        """Consume one ordered batch. Also used by the deterministic queue harness."""
        for event in self._request.read_edge_events(max_events=256):
            # global_seqno is shared by all ten lines; first event must be 1.
            if (event.global_seqno != ((self._seq + 1) & 0xffffffff)
                    or event.timestamp_ns < self._timestamp):
                raise RuntimeError("Encoder event queue lost ordering or overflowed")
            self._seq = event.global_seqno
            self._timestamp = event.timestamp_ns
            self._on_edge(event.line_offset,
                          int(event.event_type == self._gpiod.EdgeEvent.Type.RISING_EDGE),
                          event.timestamp_ns)

    def _run(self):
        try:
            while not self._stop.is_set():
                if self._request.wait_edge_events(timedelta(milliseconds=50)):
                    self.poll()
        except Exception:
            logging.getLogger(__name__).exception("Pi 5 encoder capture failed; restart required")
            self._failed = True
            self._on_failure()

    @property
    def failed(self):
        return self._failed

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join()
        self._request.release()
