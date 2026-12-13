"""Exercise the production controller and libgpiod queue adapter with delayed events."""
from datetime import timedelta
from pathlib import Path
from types import SimpleNamespace as NS
import sys
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pi5_encoder_events import GpiodEncoderEvents
from pi5_gpio import GpioZeroBackend, Pi5GpioController, PI5_ENCODER_PINS
from test_pi5_gpio import _FakeGpioZeroInput, _FakeGpioZeroOutput


class QueueTests(unittest.TestCase):
    def make_controller(self, initial=0):
        self.events = []
        self.request = Mock()
        self.request.get_values.return_value = [initial] * 10
        self.request.wait_edge_events.side_effect = lambda timeout: bool(self.events)
        def read(max_events):
            batch = self.events[:max_events]
            del self.events[:max_events]
            return batch
        self.request.read_edge_events.side_effect = read
        self.gpiod = NS(
            request_lines=Mock(return_value=self.request), LineSettings=lambda **kw: kw,
            line=NS(Direction=NS(INPUT=1), Edge=NS(BOTH=3), Bias=NS(DISABLED=1),
                    Clock=NS(MONOTONIC=1), Value=NS(ACTIVE=1)),
            EdgeEvent=NS(Type=NS(RISING_EDGE=1, FALLING_EDGE=2)))
        self.seq = 0
        def factory(pins, on_edge, on_failure):
            self.source = GpiodEncoderEvents(pins, on_edge, on_failure, gpiod_module=self.gpiod)
            self.source.start = Mock()  # hold consumer while edges accumulate
            return self.source
        backend = GpioZeroBackend(input_cls=_FakeGpioZeroInput, output_cls=_FakeGpioZeroOutput)
        with patch.dict('os.environ', ARMOTHY_GPIOCHIP='/dev/gpiochip-test'), patch(
                'pi5_encoder_events.GpiodEncoderEvents', side_effect=factory):
            ctrl = Pi5GpioController(backend=backend, start_worker=False)
        self.addCleanup(ctrl.close)
        self.ctrl = ctrl
        self.backend = backend
        return ctrl

    def edge(self, pin, level):
        self.seq += 1
        self.events.append(NS(line_offset=pin, event_type=1 if level else 2,
                              timestamp_ns=time.monotonic_ns(), global_seqno=self.seq))

    def drain(self):
        while self.events:
            self.source.poll()

    def test_delayed_interleaved_queue_counts_every_edge_without_live_reads(self):
        ctrl = self.make_controller()
        # Final electrical state equals starting state. Sampling now would lose all cycles.
        for _ in range(1000):
            for channel, level in ((1, 1), (0, 1), (1, 0), (0, 0)):
                for pair in PI5_ENCODER_PINS.values():
                    self.edge(pair[channel], level)
        # No electrical read is permitted during decoding, including resets.
        with patch.object(self.backend, 'read', side_effect=AssertionError('live read')):
            self.drain()
            for axis in PI5_ENCODER_PINS:
                self.assertEqual(ctrl._encoders[axis].count, 4000)
                self.assertEqual(ctrl._encoder_faults[axis], 0)
                ctrl.reset_encoder(axis)
        # Reverse all four axes from zero, preserving phase after reset.
        for channel, level in ((0, 1), (1, 1), (0, 0), (1, 0)):
            for pair in PI5_ENCODER_PINS.values():
                self.edge(pair[channel], level)
        self.drain()
        self.assertEqual(ctrl.snapshot().encoders, dict.fromkeys(PI5_ENCODER_PINS, -4))
        kwargs = self.gpiod.request_lines.call_args.kwargs
        self.assertEqual(kwargs['event_buffer_size'], 1024)
        self.assertEqual(len(next(iter(kwargs['config']))), 10)
        line_settings = next(iter(kwargs['config'].values()))
        self.assertEqual(line_settings['debounce_period'], timedelta(microseconds=250))
        self.request.get_values.assert_called_once()

    def test_reset_excludes_queued_pre_datum_edges_but_preserves_phase(self):
        ctrl = self.make_controller()
        self.edge(6, 1)
        self.edge(5, 1)
        ctrl.reset_encoder('J4')
        self.edge(6, 0)
        self.edge(5, 0)
        self.drain()
        self.assertEqual(ctrl.snapshot().encoders['J4'], 2)
        self.assertEqual(ctrl.snapshot().encoder_ab['J4'], 0)

    def test_duplicate_level_latches_capture_failure(self):
        ctrl = self.make_controller()
        self.edge(6, 1)
        self.edge(6, 1)
        self.source._run()
        self.assertTrue(self.source.failed)
        self.assertTrue(all(v > 0 for v in ctrl.snapshot().encoder_faults.values()))

    def test_gap_reader_failure_and_unclearable_fault(self):
        ctrl = self.make_controller()
        self.edge(6, 1)
        self.edge(5, 1)
        self.events.pop(0)  # kernel overflow drops event 1
        self.source._run()
        self.assertTrue(self.source.failed)
        self.assertEqual(ctrl.snapshot().encoders['J3'], 0)
        self.assertTrue(all(v > 0 for v in ctrl.snapshot().encoder_faults.values()))
        ctrl.clear_encoder_faults()
        ctrl.reset_encoder('J4')
        self.assertTrue(all(v > 0 for v in ctrl.snapshot().encoder_faults.values()))

    def test_io_failure_faults_all_axes_and_releases_on_close(self):
        ctrl = self.make_controller()
        self.request.wait_edge_events.side_effect = OSError('device gone')
        self.source._run()
        self.assertTrue(all(v > 0 for v in ctrl.snapshot().encoder_faults.values()))

    def test_nonzero_initial_phase_and_direction_sign(self):
        ctrl = self.make_controller(initial=1)
        ctrl._encoders['J3'].direction = -1
        # Forward from 11: 11 -> 10 -> 00 -> 01 -> 11
        for pin, level in ((6, 0), (5, 0), (6, 1), (5, 1)):
            self.edge(pin, level)
        self.drain()
        self.assertEqual(ctrl.snapshot().encoders['J4'], 4)
        self.assertEqual(ctrl.snapshot().encoder_ab['J3'], 3)

    def test_timestamp_reversal_rejected(self):
        self.make_controller()
        self.edge(6, 1)
        self.edge(5, 1)
        self.events[-1].timestamp_ns = 0
        self.source._run()
        self.assertTrue(self.source.failed)

    def test_startup_motion_releases_request_and_fails(self):
        self.make_controller()
        self.request.wait_edge_events.side_effect = None
        self.request.wait_edge_events.return_value = True
        with patch.dict('os.environ', ARMOTHY_GPIOCHIP='/dev/gpiochip-test'):
            with self.assertRaisesRegex(RuntimeError, 'moved during initialization'):
                GpiodEncoderEvents([5, 6], Mock(), Mock(), gpiod_module=self.gpiod)
        self.request.release.assert_called_once()

    def test_close_stops_worker_before_releasing_request(self):
        self.make_controller()
        self.source._thread = Mock()
        self.source.close()
        self.source._thread.join.assert_called_once()
        self.request.release.assert_called_once()


if __name__ == '__main__':
    unittest.main()
