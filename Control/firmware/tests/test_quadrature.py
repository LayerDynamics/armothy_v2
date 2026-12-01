import math
import unittest

from quadrature import EncoderFault, QuadratureEncoder


class QuadratureTests(unittest.TestCase):
    def feed(self, encoder, phases, start=1):
        for timestamp, (a, b) in enumerate(phases, start):
            encoder.update(a, b, timestamp)

    def test_forward_full_output_revolution(self):
        encoder = QuadratureEncoder(180)
        encoder.reference(0.0, 0, 0, 0)
        self.feed(encoder, [(0, 1), (1, 1), (1, 0), (0, 0)] * 180)
        self.assertEqual(encoder.count, 720)
        self.assertAlmostEqual(encoder.reading().position_rad, math.tau)

    def test_reverse_and_return_preserve_reference(self):
        encoder = QuadratureEncoder(120)
        encoder.reference(-0.3, 0, 0, 0)
        self.feed(encoder, [(1, 0), (1, 1), (0, 1), (0, 0)] * 120)
        self.assertAlmostEqual(encoder.reading().position_rad, -0.3 - math.tau)
        self.feed(encoder, [(0, 1), (1, 1), (1, 0), (0, 0)] * 120, 481)
        self.assertEqual(encoder.count, 0)
        self.assertAlmostEqual(encoder.reading().position_rad, -0.3)

    def test_every_startup_phase_and_direction(self):
        cycle = [(0, 0), (0, 1), (1, 1), (1, 0)]
        for first in range(4):
            for direction in (-1, 1):
                with self.subTest(first=first, direction=direction):
                    encoder = QuadratureEncoder(10, direction)
                    encoder.reference(0, *cycle[first], 0)
                    self.feed(encoder, [cycle[(first + k) % 4] for k in range(1, 5)])
                    self.assertEqual(encoder.count, 4 * direction)

    def test_reversal_at_partial_cycle(self):
        encoder = QuadratureEncoder(20)
        encoder.reference(0, 0, 0, 0)
        self.feed(encoder, [(0, 1), (1, 1), (0, 1), (0, 0)])
        self.assertEqual(encoder.count, 0)

    def test_repeated_level_does_not_count(self):
        encoder = QuadratureEncoder(20)
        encoder.reference(0, 0, 0, 0)
        self.feed(encoder, [(0, 0)] * 100)
        self.assertEqual(encoder.count, 0)
        self.assertIsNone(encoder.reading().last_edge_ns)

    def test_unreferenced_edges_never_become_absolute_position(self):
        encoder = QuadratureEncoder(20)
        self.feed(encoder, [(0, 0), (0, 1), (1, 1)])
        self.assertEqual(encoder.count, 2)
        self.assertIsNone(encoder.reading().position_rad)
        self.assertFalse(encoder.reading().referenced)

    def test_lost_transition_invalidates_and_latches(self):
        encoder = QuadratureEncoder(20)
        encoder.reference(0, 0, 0, 0)
        with self.assertRaises(EncoderFault):
            encoder.update(1, 1, 1)
        self.assertIsNone(encoder.reading().position_rad)
        with self.assertRaises(EncoderFault):
            encoder.update(1, 0, 2)
        encoder.reference(0.5, 1, 0, 3)
        self.assertTrue(encoder.reading().referenced)
        self.assertEqual(encoder.reading().position_rad, 0.5)

    def test_all_two_bit_jumps_fault(self):
        for phase in range(4):
            encoder = QuadratureEncoder(20)
            encoder.reference(0, phase >> 1, phase & 1, 0)
            other = phase ^ 3
            with self.assertRaises(EncoderFault):
                encoder.update(other >> 1, other & 1, 1)

    def test_reversed_clock_invalidates_reference(self):
        encoder = QuadratureEncoder(20)
        encoder.reference(0, 0, 0, 100)
        with self.assertRaises(EncoderFault):
            encoder.update(0, 1, 99)
        self.assertFalse(encoder.reading().referenced)

    def test_equal_timestamp_for_distinct_edges_is_rejected(self):
        encoder = QuadratureEncoder(20)
        encoder.reference(0, 0, 0, 100)
        with self.assertRaises(EncoderFault):
            encoder.update(0, 1, 100)

    def test_six_counters_do_not_share_state(self):
        encoders = [QuadratureEncoder(180) for _ in range(6)]
        for encoder in encoders:
            encoder.reference(0, 0, 0, 0)
        for index, encoder in enumerate(encoders):
            self.feed(encoder, [(0, 1), (1, 1), (1, 0), (0, 0)] * index)
        self.assertEqual([e.count for e in encoders], [0, 4, 8, 12, 16, 20])

    def test_resolution_is_output_counts_not_motor_microsteps(self):
        encoder = QuadratureEncoder(180)
        self.assertEqual(encoder.counts_per_revolution, 720)
        self.assertAlmostEqual(math.degrees(encoder.radians_per_count), 0.5)

    def test_invalid_configuration_and_input(self):
        for slots in (0, -1, 2.5, True):
            with self.assertRaises(ValueError):
                QuadratureEncoder(slots)
        for direction in (0, 2, True):
            with self.assertRaises(ValueError):
                QuadratureEncoder(20, direction)
        for args in ((2, 0, 1), (0, -1, 1), (0, 0, -1), (0, 0, 1.5)):
            with self.assertRaises(ValueError):
                QuadratureEncoder(20).update(*args)
        for angle in (float('nan'), float('inf'), True):
            with self.assertRaises(ValueError):
                QuadratureEncoder(20).reference(angle, 0, 0, 0)


if __name__ == '__main__':
    unittest.main()
