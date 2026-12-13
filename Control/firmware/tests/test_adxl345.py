import struct
import unittest
from adxl345 import ADXL345, SensorFault


class Bus:
    def __init__(self):
        self.registers = {0: 0xE5}
        self.samples = []
        self.interrupt = 0
        self.writes = []
        self.short = False
        self.error = False
        self.block_reads = []

    def read_byte_data(self, addr, register):
        if self.error: raise OSError('disconnected')
        if register == 0x30: return self.interrupt
        if register == 0x39: return len(self.samples)
        return self.registers.get(register, 0)

    def write_byte_data(self, addr, register, value):
        self.writes.append((addr, register, value))
        self.registers[register] = value
        if register == 0x38 and value == 0: self.samples.clear()

    def read_i2c_block_data(self, addr, register, count):
        self.block_reads.append((addr, register, count))
        data = list(struct.pack('<hhh', *self.samples.pop(0)))
        return data[:-1] if self.short else data


class ADXLTests(unittest.TestCase):
    def setUp(self):
        self.bus = Bus()
        self.reader = ADXL345(self.bus, clock=iter((100, 200, 300, 400)).__next__)
        self.reader.configure()

    def test_identity_must_match_before_writes(self):
        bus = Bus(); bus.registers[0] = 0
        with self.assertRaises(SensorFault): ADXL345(bus).configure()
        self.assertEqual(bus.writes, [])

    def test_signed_xyz_and_nominal_units(self):
        self.bus.samples = [(256, -256, 0), (-1024, 1023, 1)]
        batch = self.reader.read_batch()
        self.assertEqual(batch.raw_xyz, ((256, -256, 0), (-1024, 1023, 1)))
        self.assertAlmostEqual(batch.acceleration_m_s2[0][0], 9.80665)
        self.assertAlmostEqual(batch.acceleration_m_s2[0][1], -9.80665)
        self.assertEqual((batch.read_start_ns, batch.read_end_ns), (100, 200))
        self.assertEqual(self.bus.block_reads, [(0x53, 0x32, 6)]*2)

    def test_empty_fifo_does_not_fabricate_measurements(self):
        self.assertEqual(self.reader.read_batch().raw_xyz, ())
        self.assertEqual(self.bus.block_reads, [])

    def test_overrun_fault_latches_until_reconfigure(self):
        self.bus.interrupt = 1
        with self.assertRaises(SensorFault): self.reader.read_batch()
        self.bus.interrupt = 0
        with self.assertRaises(SensorFault): self.reader.read_batch()
        self.reader.configure()
        self.assertTrue(self.reader.ready)

    def test_full_fifo_rejected_even_without_overrun_bit(self):
        self.bus.samples = [(0, 0, 256)]*32
        with self.assertRaises(SensorFault): self.reader.read_batch()
        self.assertEqual(self.bus.block_reads, [])

    def test_reset_detected(self):
        self.bus.registers[0x31] = 0
        with self.assertRaises(SensorFault): self.reader.read_batch(verify_config=True)
        self.assertFalse(self.reader.ready)

    def test_read_batch_skips_redundant_config_reads_by_default(self):
        reads = []
        orig_read = self.bus.read_byte_data
        def tracked_read(addr, reg):
            reads.append(reg)
            return orig_read(addr, reg)
        self.bus.read_byte_data = tracked_read
        self.bus.samples = [(256, 0, 0)]
        self.reader.read_batch()
        for cfg_reg in ADXL345.CONFIG:
            self.assertNotIn(cfg_reg, reads)

    def test_short_sample_rejected(self):
        self.bus.samples = [(0, 0, 256)]; self.bus.short = True
        with self.assertRaises(SensorFault): self.reader.read_batch()

    def test_disconnect_faults(self):
        self.bus.error = True
        with self.assertRaises(SensorFault): self.reader.read_batch()
        self.assertFalse(self.reader.ready)

    def test_second_address_is_used_for_all_transactions(self):
        bus = Bus(); reader = ADXL345(bus, 0x1D); reader.configure()
        bus.samples = [(1, 2, 3)]; reader.read_batch()
        self.assertTrue(all(row[0] == 0x1D for row in bus.writes + bus.block_reads))

    def test_explicit_standby_stops_acquisition(self):
        self.reader.standby()
        self.assertEqual(self.bus.registers[0x2D], 0)
        with self.assertRaises(SensorFault): self.reader.read_batch()


class CaptureTests(unittest.TestCase):
    def test_wrong_device_is_not_written_by_cleanup(self):
        import sys, types
        from unittest.mock import patch
        import capture_adxl345
        bus = Bus(); bus.registers[0] = 0
        class Context:
            def __enter__(self): return bus
            def __exit__(self, *args): return False
        with patch.dict(sys.modules, {'smbus2': types.SimpleNamespace(SMBus=lambda _: Context())}), patch.object(sys, 'argv', ['capture_adxl345.py', '--bus', '1']):
            with self.assertRaises(SensorFault): capture_adxl345.main()
        self.assertEqual(bus.writes, [])

    def test_two_address_capture_outputs_data_and_stops_sensors(self):
        import contextlib, io, json, sys, types
        from unittest.mock import patch
        import capture_adxl345
        class StreamingBus(Bus):
            def read_byte_data(self, address, register):
                if register == 0x39 and not self.samples:
                    self.samples.append((0, 0, 256))
                return super().read_byte_data(address, register)
        bus = StreamingBus()
        class Context:
            def __enter__(self): return bus
            def __exit__(self, *args): return False
        ticks = iter(n * 0.01 for n in range(1000))
        output = io.StringIO(); error = io.StringIO()
        with patch.dict(sys.modules, {'smbus2': types.SimpleNamespace(SMBus=lambda _: Context())}), patch.object(sys, 'argv', ['capture_adxl345.py', '--bus', '1', '--seconds', '0.2']), patch.object(capture_adxl345.time, 'monotonic', ticks.__next__), patch.object(capture_adxl345.time, 'sleep'), contextlib.redirect_stdout(output), contextlib.redirect_stderr(error):
            capture_adxl345.main()
        rows = [json.loads(line) for line in output.getvalue().splitlines()]
        self.assertEqual({row['address'] for row in rows}, {0x53, 0x1D})
        self.assertTrue(all(row['raw_xyz'] == [[0, 0, 256]] for row in rows))
        self.assertEqual(bus.writes[-2:], [(0x53, 0x2D, 0), (0x1D, 0x2D, 0)])
        self.assertTrue(all(json.loads(error.getvalue())['sample_counts'].values()))


if __name__ == '__main__': unittest.main()
