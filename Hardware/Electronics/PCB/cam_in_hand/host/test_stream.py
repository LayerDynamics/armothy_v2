import unittest
from dataclasses import replace
from stream import *

class Transport(unittest.TestCase):
    def setUp(self):
        self.l = Record(LEFT,3,42,1,1,1,1000,50,3,bytes(640*480))
        self.r = replace(self.l, kind=RIGHT, seq=2, us=1100)

    def test_split(self):
        d = Decoder()
        packet = encode(self.l)
        self.assertEqual(list(d.feed(packet[:43])),[])
        self.assertEqual(list(d.feed(packet[43:]+encode(self.r))),[self.l,self.r])
        p = Pairs()
        self.assertIsNone(p.accept(self.l))
        self.assertEqual(p.accept(self.r),(self.l,self.r))

    def test_corruption(self):
        d = Decoder()
        packet = bytearray(encode(self.l))
        packet[-1] ^= 2
        self.assertEqual(list(d.feed(packet+encode(self.r))),[self.r])
        self.assertEqual(d.stats['bad_payload'],1)

    def test_reject(self):
        for change in [dict(epoch=2),dict(seq=3),dict(device=3),dict(us=1101),
                       dict(flags=1),dict(calibration=7),dict(pair=3),dict(kind=LEFT)]:
            p = Pairs()
            p.accept(self.l)
            self.assertIsNone(p.accept(replace(self.r,**change)))

    def test_gap_and_clock_rollback(self):
        p=Pairs()
        accepted=[]
        for i,(key,us) in enumerate([(1,40000),(5,30000),(6,0),(7,50000)]):
            p.accept(replace(self.l,seq=2*i,pair=key,us=us))
            if p.accept(replace(self.r,seq=2*i+1,pair=key,us=us)):
                accepted.append(key)
        self.assertEqual(accepted,[1,7])
        self.assertEqual(p.stats['missing_pairs'],3)
        self.assertEqual(p.stats['clock_faults'],2)
