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
        self.assertEqual(received,[Record(7,3,42,6,8,8,1234,500,3,bytes(13607)+bytes([5])),
                                   Record(8,3,43,7,1,0,6000,50,8,bytes(640*480-1)+bytes([99])),
                                   Record(11,3,42,6,9,0,7000,500,5,bytes([224,56,51])+bytes(320*240*3-4)+bytes([99]))])
        corrupt = Decoder()
        self.assertEqual(list(corrupt.feed(record[58:-1]+bytes([0]))),received[:-1])
        self.assertEqual(corrupt.stats['bad_payload'],1)

    def test_exposure(self):
        import os
        from stream import Pairs
        exe = Path(__file__).resolve().parent.parent/'protocol'/'exposure_fixture.c'
        if not os.getenv('VISION_FIXTURE'):
            self.skipTest('set VISION_FIXTURE to an external output path')
        binary = os.environ['VISION_FIXTURE'] + '-exposure'
        subprocess.run(['cc','-std=c99','-Wall','-Wextra','-Werror',exe,'-o',binary],check=True)
        pairs = Pairs()
        records = list(Decoder().feed(subprocess.check_output([binary])))
        self.assertEqual(len(records),4)
        accepted = [pair for r in records if (pair:=pairs.accept(r))]
        self.assertEqual([(l.flags,l.us,r.us,l.exposure,l.calibration) for l,r in accepted],
                         [(3,10000,10030,500,3),(7,60000,60030,500,3)])
