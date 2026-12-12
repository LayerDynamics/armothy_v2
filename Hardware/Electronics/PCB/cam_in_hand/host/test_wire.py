import subprocess
import unittest
from pathlib import Path
from stream import Decoder, Record

class Wire(unittest.TestCase):
    def test_c_header(self):
        exe=Path(__file__).resolve().parent.parent/'protocol'/'wire_fixture.c'
        import os
        binary=os.environ.get('VISION_FIXTURE')
        if not binary:
            self.skipTest('set VISION_FIXTURE to an external output path')
        subprocess.run(['cc','-std=c99','-Wall','-Wextra','-Werror',exe,'-o',binary],check=True)
        record=subprocess.check_output([binary])
        self.assertEqual(list(Decoder().feed(record)),[Record(6,1,42,6,7,8,2**33+44,100,3,b'{}')])
