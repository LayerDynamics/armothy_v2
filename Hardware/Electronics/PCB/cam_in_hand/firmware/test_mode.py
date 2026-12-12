"""Offline profile validation. Dummy operations below must never run on hardware."""
import json
import unittest
from main.mode import generate


class ModeTests(unittest.TestCase):
    def setUp(self):
        self.data = dict(module="KLT-E4MPF-OV9281 V8.0", xclk_hz=24000000, width=640,
                         height=480, fps=60, lane_mbps=400, rail_ms=10, reset_release_ms=10,
                         left_dvp8_vsync=[[0,0,0]], right_csi2_raw8_fsin=[[0,0,0]],
                         arm_right=[[0,0,0]], start_left=[[0,0,0]])

    def test_disarmed(self):
        self.assertIn("mode = {0}", generate(None))

    def test_profiles_and_budget(self):
        for w, h, fps in [(640,480,60), (1280,800,15)]:
            self.data.update(width=w, height=h, fps=fps)
            self.assertIn(f"{w},{h},{fps},", generate(json.dumps(self.data).encode()))
            print(w, h, fps, "payload bit/s", w*h*fps*16,
                  "camera memory bytes with IDF backups", 12*w*h)

    def test_invalid(self):
        for key, value in [('module','other'), ('xclk_hz',100), ('fps',30),
                           ('lane_mbps',1), ('arm_right',[]), ('rail_ms',False),
                           ('start_left',[[65536,0,0]]), ('left_dvp8_vsync',[[0,256,0]])]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                generate(json.dumps({**self.data, key:value}).encode())


if __name__ == '__main__':
    unittest.main()
