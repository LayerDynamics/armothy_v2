"""Deterministic command regressions through the compiled firmware entry point."""
import json
from concurrent.futures import ThreadPoolExecutor
from threading import Barrier
import unittest

from run_sil import NativeFirmware, encode_command


class FirmwareSafetyTest(unittest.TestCase):
    def setUp(self):
        self.fw = NativeFirmware()
        self.addCleanup(self.fw.close)
        self.fw.pop_tx_line()

    def command(self, text, ms=0):
        self.fw.rx_line(text, ms, ms * 1000)
        return json.loads(self.fw.pop_tx_line())

    def test_corrupt_commands_neither_change_enables_nor_feed_watchdog(self):
        self.command("ENABLE 1 1")
        frame = encode_command("ENABLE 0 0")
        for damaged in (frame.replace(b"0 0", b"0 1"), frame[1:], b"ENABLE 0 0\n",
                        frame.replace(b" ", b"\x00", 1), frame.replace(b"ENABLE", b"EN\rABLE")):
            self.fw.rx_bytes(damaged, 900, 900000)
            self.assertEqual(json.loads(self.fw.pop_tx_line())["msg"], "invalid_command_checksum")
            self.assertEqual(self.fw.get_state()[1:], (True, True, False))
        self.fw.tick(1001, 1001000)
        self.assertTrue(self.fw.get_state()[3])
        self.assertEqual(json.loads(self.fw.pop_tx_line())["type"], "telem")
        self.assertEqual(self.command("PING", 1002)["type"], "pong")

    def test_fault_blocks_enable_and_zero_until_clear(self):
        self.command('ENABLE 1 1')
        self.command('ESTOP')
        for command in ('ENABLE 0 0', 'ENABLE 1 1', 'ZERO 0', 'ZERO 2'):
            self.assertEqual(self.command(command)['msg'], 'fault_hold_active')
            self.assertEqual(self.fw.get_state()[1:], (True, False, True))
        self.command('CLEAR_FAULT')
        self.assertEqual(self.command('ZERO 2')['type'], 'ack')

    def test_rejected_input_does_not_feed_watchdog(self):
        self.command('ENABLE 1 1')
        for text in ('garbage', 'MOVE bad', 'HOME 2 -1 100 50'):
            self.assertEqual(self.command(text, 900)['type'], 'err')
        self.fw.tick(1001, 1001000)
        self.assertEqual(self.fw.get_state()[1:], (True, False, True))

    def test_ping_feeds_watchdog(self):
        self.command('ENABLE 1 1')
        self.command('PING', 900)
        self.fw.tick(1001, 1001000)
        self.assertFalse(self.fw.get_state()[3])

    def test_disabled_homing_rejected(self):
        for text in ('HOME 0 -1 100 50', 'HOME_JOG 2 -1 100 1000'):
            self.assertEqual(self.command(text)['msg'], 'axis_disabled')

    def test_asserted_home_switch_backs_off_from_first_tick(self):
        self.command('ENABLE 1 1')
        self.fw.set_home_switch(0, True)
        self.command('HOME 0 -1 100 50')
        for us in range(100, 40100, 100):
            self.fw.tick(us // 1000, us)
            self.assertGreaterEqual(self.fw.consume_step_deltas()[0], 0)
        self.assertGreater(self.fw.get_state()[0][0], 0)

    def test_dds_reaches_6400_steps_per_second(self):
        self.command('ENABLE 1 1')
        self.command('ZERO 3')
        self.command('MOVE 3 14000 6400 12800')
        count = 0
        for us in range(100, 900001, 100):
            self.fw.tick(us // 1000, us)
            delta = self.fw.consume_step_deltas()[3]
            if us > 700000:
                count += delta
        self.assertAlmostEqual(count, 1280, delta=2)

    def test_concurrent_ticks_and_readers_account_for_every_step(self):
        self.command("ENABLE 1 1")
        self.command("ZERO 3")
        self.command("MOVE 3 1500 6400 12800")
        ready = Barrier(3)

        def drive():
            ready.wait()
            for us in range(100, 900001, 100):
                self.fw.tick(us // 1000, us)

        def sample():
            ready.wait()
            total = 0
            previous_steps = 0
            for _ in range(2000):
                total += self.fw.consume_step_deltas()[3]
                steps, gravity, other, fault = self.fw.get_state()
                self.assertTrue(gravity and other)
                self.assertFalse(fault)
                self.assertLessEqual(previous_steps, steps[3])
                previous_steps = steps[3]
            return total

        with ThreadPoolExecutor(max_workers=3) as pool:
            motion = pool.submit(drive)
            first = pool.submit(sample)
            second = pool.submit(sample)
            motion.result()
            observed = first.result() + second.result()
        self.assertEqual(self.fw.get_state()[0][3], 1500)
        self.assertEqual(observed + self.fw.consume_step_deltas()[3], 1500)

    def test_retarget_brakes_before_reversing(self):
        self.command('ENABLE 1 1')
        self.command('ZERO 2')
        self.command('MOVE 2 14000 1000 2000')
        for us in range(100, 500001, 100):
            self.fw.tick(us // 1000, us)
        self.fw.consume_step_deltas()
        self.command('MOVE 2 -1000 1000 2000', 500)
        self.fw.tick(501, 501000)
        self.assertGreaterEqual(self.fw.consume_step_deltas()[2], 0)
        for us in range(501100, 1200001, 100):
            if us == 1000000:
                self.command('PING', 1000)
            self.fw.tick(us // 1000, us)
        self.fw.consume_step_deltas()
        for us in range(1200100, 1300001, 100):
            self.fw.tick(us // 1000, us)
        self.assertLess(self.fw.consume_step_deltas()[2], 0)

    def test_move_all_rejects_duration_atomically(self):
        self.command('ENABLE 1 1')
        for axis in range(7):
            self.command(f'ZERO {axis}')
        self.assertEqual(self.command('MOVE_ALL 1000 1000 1000 1000 1000 1000 1000 50')['msg'],
                         'duration_exceeds_axis_limits')
        for us in range(100, 100001, 100):
            self.fw.tick(us // 1000, us)
        self.assertEqual(self.fw.get_state()[0], (0,) * 7)

    def test_home_jog_stop_zero_waits_for_deceleration(self):
        self.command('ENABLE 1 1')
        self.command('HOME_JOG 2 -1 400 2000')
        for us in range(100, 300001, 100):
            self.fw.tick(us // 1000, us)
        self.fw.consume_step_deltas()
        self.command('STOP 2', 300)
        self.command('ZERO 2', 300)
        self.fw.tick(301, 301000)
        self.assertLess(self.fw.get_state()[0][2], 0)
        for us in range(301100, 600001, 100):
            self.fw.tick(us // 1000, us)
        self.assertEqual(self.fw.get_state()[0][2], 0)
        self.assertLess(self.fw.consume_step_deltas()[2], 0)
        self.fw.tick(650, 650000)
        self.assertEqual(self.fw.consume_step_deltas()[2], 0)

    def test_home_jog_backoff_queues_behind_stop(self):
        self.command('ENABLE 1 1')
        self.command('HOME_JOG 2 -1 400 2000')
        for us in range(100, 300001, 100):
            self.fw.tick(us // 1000, us)
        self.command('STOP 2', 300)
        self.command('HOME_JOG 2 1 100 2000 1', 300)
        self.fw.consume_step_deltas()
        for us in range(300100, 400001, 100):
            self.fw.tick(us // 1000, us)
        self.assertLess(self.fw.consume_step_deltas()[2], 0)
        for us in range(400100, 700001, 100):
            self.fw.tick(us // 1000, us)
        self.fw.consume_step_deltas()
        for us in range(700100, 800001, 100):
            self.fw.tick(us // 1000, us)
        self.assertGreater(self.fw.consume_step_deltas()[2], 0)

    def test_home_jog_backoff_uses_original_approach_direction(self):
        self.command('ENABLE 1 1')
        self.command('HOME_JOG 2 -1 400 2000')
        for us in range(100, 300001, 100):
            self.fw.tick(us // 1000, us)
        self.command('STOP 2', 300)
        self.command('HOME_JOG 2 -1 100 2000 2', 300)
        self.fw.consume_step_deltas()
        for us in range(300100, 400001, 100):
            self.fw.tick(us // 1000, us)
        self.assertLess(self.fw.consume_step_deltas()[2], 0)
        for us in range(400100, 700001, 100):
            self.fw.tick(us // 1000, us)
        self.fw.consume_step_deltas()
        for us in range(700100, 800001, 100):
            self.fw.tick(us // 1000, us)
        self.assertGreater(self.fw.consume_step_deltas()[2], 0)

    def test_trailing_garbage_does_not_execute_or_feed_watchdog(self):
        self.command('ENABLE 1 1')
        for command in ('ENABLE 0 0 junk', 'ZERO 2x', 'LIMIT 2 -100 100 junk',
                        'FERR 0 100 junk', 'HOME_LIMIT 0 100 50 junk',
                        'HOME 0 -1 100 50 junk', 'HOME_JOG 2 -1 100 1000 junk',
                        'HOME_JOG 2 -1 100 1000 1 junk', 'STOP 0 junk',
                        'MOVE 2 100 100 200 junk', 'MOVE_SYNC 0 100 200 0 100 200 junk',
                        'MOVE_ALL 0 0 0 0 0 0 1000 junk', 'GRIP 20 junk'):
            self.assertEqual(self.command(command, 900)['type'], 'err', command)
        self.assertEqual(self.fw.get_state()[1:], (True, True, False))
        self.fw.tick(1001, 1001000)
        self.assertTrue(self.fw.get_state()[3])

    def test_move_all_one_step_and_long_axis_finish_together(self):
        self.command('ENABLE 1 1')
        for axis in range(7):
            self.command(f'ZERO {axis}')
        self.assertEqual(self.command('MOVE_ALL 0 0 0 1000 -1 0 0 1000')['type'], 'ack')
        for us in range(100, 1000000, 100):
            self.fw.tick(us // 1000, us)
        self.assertEqual(self.fw.get_state()[0][3:5], (999, 0))
        self.fw.tick(1000, 1000000)
        self.assertEqual(self.fw.get_state()[0][3:5], (1000, -1))

    def test_encoder_sign_and_glitch_filter(self):
        self.assertEqual(self.command('ENC_SIGN 0 -1')['type'], 'ack')
        self.assertEqual(self.command('ENC_GLITCH 250')['type'], 'ack')
        self.assertEqual(self.command('ENC_SIGN 2 1')['type'], 'err')
        self.assertEqual(self.command('ENC_SIGN 0 0')['type'], 'err')
        # First valid forward edge (00 -> 01) with sign=-1 yields enc=-1
        self.fw.set_encoder_pins(0, 0, 1, 1000)
        # Spurious bounce within 250 us glitch window is ignored
        self.fw.set_encoder_pins(0, 1, 1, 1100)
        # Valid edge after glitch window (01 -> 11) yields enc=-2
        self.fw.set_encoder_pins(0, 1, 1, 1400)
        self.fw.tick(100, 100000)
        telem = json.loads(self.fw.pop_tx_line())
        self.assertEqual(telem['enc'][0], -2)
        self.assertFalse(telem['enc_fault'][0])
