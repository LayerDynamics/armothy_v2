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
        self.assertEqual(list(Decoder().feed(record[:58])),[Record(6,1,42,6,7,8,2**33+44,100,3,b'{}')])
        decoder = Decoder()
        received = [r for pos in range(58,len(record),113)
                    for r in decoder.feed(record[pos:pos+113])]
        self.assertEqual(received,[Record(7,3,42,6,8,8,1234,500,3,bytes(13607)+bytes([5]))])
        corrupt = Decoder()
        self.assertEqual(list(corrupt.feed(record[58:-1]+bytes([0]))),[])
        self.assertEqual(corrupt.stats['bad_payload'],1)
