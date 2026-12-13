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

    @staticmethod
    def synthetic_scripts(data):
        w,h = data["width"],data["height"]
        dims = [[0x3808+i,b,0] for i,b in enumerate([w>>8,w&255,h>>8,h&255])]
        for right,key in enumerate(["left_dvp8_vsync","right_csi2_raw8_fsin"]):
            data[key] = [[0x100,0,0],[0x3006,0 if right else 2,0],
                         [0x3027,0,0],[0x3823,32 if right else 0,0]] + dims
        data.update(arm_right=[[0x100,1,0]],start_left=[[0x100,1,0]])

    def test_b5_contention_and_stale_setup(self):
        d = dict(self.data, board="OH3", module="OV09281-H64A", sccb_7bit=[96,16],
                 sync="U10_VSYNC_TO_U11_FSIN")
        self.synthetic_scripts(d)
        key = "right_csi2_raw8_fsin"
        for addr,val,reason in [(0x3006,2,"never drive"),(0x3027,2,"override"),
                                (0x100,1,"standby"),(0x3208,0,"Grouped")]:
            with self.subTest(addr=addr), self.assertRaisesRegex(ValueError,reason):
                generate(json.dumps({**d,key:[[addr,val,0]]+d[key]}).encode(),"OH3")
        for key,op in [("left_dvp8_vsync",[0x3006,0,0]),
                       ("right_csi2_raw8_fsin",[0x3823,0,0]),
                       ("right_csi2_raw8_fsin",[0x3808,5,0]),
                       ("left_dvp8_vsync",[0x0103,1,0]),
                       ("arm_right",[0x3006,2,0]),("start_left",[0x100,0,0])]:
            with self.subTest(key=key,op=op), self.assertRaises(ValueError):
                generate(json.dumps({**d,key:d[key]+[op]}).encode(),"OH3")

    def test_standby_transport(self):
        import os
        import subprocess
        from pathlib import Path
        import tempfile
        root = Path(__file__).resolve().parent
        target = Path.home()/".codex/artifacts/armothy-v2"
        target.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="standby-", dir=target) as tmp:
            data = dict(self.data, board="OH3", module="OV09281-H64A", sccb_7bit=[96,16],
                        sync="U10_VSYNC_TO_U11_FSIN")
            for w,h,hz in [(640,480,60),(1280,800,15)]:
                data.update(width=w,height=h,fps=hz)
                self.synthetic_scripts(data)
                Path(tmp,"mode.h").write_text(generate(json.dumps(data).encode(),"OH3"))
                binary = Path(tmp,"check")
                subprocess.run([os.getenv("CC","cc"),"-std=c11","-Wall","-Wextra","-Werror",
                                "-I",tmp,"-I",root/"main",root/"standby_fixture.c",
                                "-o",binary],check=True)
                subprocess.run([binary],check=True)

    def test_oh3(self):
        data = dict(self.data, board="OH3", module="OV09281-H64A", sccb_7bit=[96,16],
                    sync="U10_VSYNC_TO_U11_FSIN")
        for w,h,hz in [(640,480,60),(1280,800,15)]:
            data.update(width=w,height=h,fps=hz)
            self.synthetic_scripts(data)
            self.assertIn(f"{w},{h},{hz},", generate(json.dumps(data).encode(), "OH3"))
        self.assertIn("mode = {0}", generate(None, "OH3"))
        with self.assertRaises(ValueError):
            generate(json.dumps(data).encode(), "A4")
        for k,v in [("board","A4"),("module",self.data["module"]),("sync","software"),
                    ("sccb_7bit",[16,96]),("xclk_hz",12000000)]:
            with self.subTest(key=k), self.assertRaises(ValueError):
                generate(json.dumps({**data,k:v}).encode(), "OH3")

    def timed_profile(self):
        import hashlib
        data = dict(self.data, board="OH3", module="OV09281-H64A", sccb_7bit=[96,16],
                    sync="U10_VSYNC_TO_U11_FSIN")
        self.synthetic_scripts(data)
        digest = hashlib.sha256(json.dumps(data,sort_keys=True,separators=(",",":")).encode()).hexdigest()
        window = dict(midpoint_offset_us=-1000,duration_us=500,min_eof_us=4000,
                      max_eof_us=4500,uncertainty_us=5)
        data["timing"] = dict(device=42,revision=3,fixed_exposure=True,profile_sha256=digest,
                              left=window,right=dict(window,midpoint_offset_us=-910))
        return data

    def test_optical_observations(self):
        from check_exposure import assess, FIELDS
        from io import StringIO
        import hashlib
        raw = json.dumps(self.timed_profile()).encode()
        digest = hashlib.sha256(raw).hexdigest()
        def observe(drop=0,extra=False,**updates):
            lines = [','.join(FIELDS)]
            log = [f'VISION-M1: profile={digest} PSRAM=1234']
            for i,edge in enumerate([20000,36667,53333]):
                row = dict(zip(FIELDS,[digest,42,3,99,i+1,edge,
                                       edge-1250,edge-750,5,edge+4000,
                                       edge-1160,edge-660,5,edge+4500],strict=True))
                if i==1:
                    row.update(updates)
                lines.append(','.join(str(row[k]) for k in FIELDS))
                log.append(f'OH3TIME,42,3,99,{i+1},{edge},{edge+4000},{edge+4500},{drop},END')
            if extra:
                log.append(log[-1])
            return assess(raw,StringIO('\n'.join(lines)),log)
        result = observe()
        self.assertEqual(result['worst_skew_bound_us'],100)
        self.assertEqual(result['pairs'],3)
        for key,bad in [('device',43),('revision',4),('trigger',3),('edge_us',20001),
                        ('epoch',1),('profile_sha256','0'*64),('right_eof_us',41168),
                        ('left_open_us',35416),('left_error_us',6),('right_close_us',36667),
                        ('right_error_us',0),('right_open_us','nan'),('extra',True),('drop',1)]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                observe(**{key:bad})

    def test_measured_windows(self):
        data = self.timed_profile()
        window = data["timing"]["left"]
        self.assertIn("{42,3,",generate(json.dumps(data).encode(),"OH3"))
        for eye in ("left","right"):
            for high in (20666,22500):
                late = dict(data["timing"][eye],min_eof_us=high-500,max_eof_us=high)
                altered = dict(data["timing"],**{eye:late})
                with self.subTest(eye=eye,high=high), self.assertRaisesRegex(ValueError,"overwrite"):
                    generate(json.dumps(dict(data,timing=altered)).encode(),"OH3")
        for field,bad in [("midpoint_offset_us",-909),("max_eof_us",16000),("duration_us",0)]:
            altered = dict(data["timing"], right=dict(window,**{field:bad}))
            with self.assertRaises(ValueError):
                generate(json.dumps(dict(data,timing=altered)).encode(),"OH3")
        data["lane_mbps"] += 1
        with self.assertRaises(ValueError):
            generate(json.dumps(data).encode(),"OH3")

    def test_invalid(self):
        for key, value in [('module','other'), ('xclk_hz',100), ('fps',30),
                           ('lane_mbps',1), ('arm_right',[]), ('rail_ms',False),
                           ('start_left',[[65536,0,0]]), ('left_dvp8_vsync',[[0,256,0]])]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                generate(json.dumps({**self.data, key:value}).encode())


if __name__ == '__main__':
    unittest.main()
