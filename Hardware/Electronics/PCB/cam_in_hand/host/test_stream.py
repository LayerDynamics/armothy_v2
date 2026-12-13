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

    def test_invalid_identity_cannot_count_as_a_pair(self):
        for fields in (dict(device=0), dict(epoch=0)):
            p = Pairs()
            for eye in (self.l,self.r):
                self.assertIsNone(p.accept(replace(eye,**fields)))
            self.assertEqual(p.stats['invalid_identity'],2)
            self.assertFalse(p.pending)
            self.assertEqual(p.stats['pairs'],0)

    def test_bad_epoch_drops_only_affected_pending_eye(self):
        p = Pairs()
        p.accept(self.l)
        p.accept(replace(self.l,device=43))
        p.accept(replace(self.l,epoch=0))
        self.assertEqual(set(p.pending),{(43,1)})
        self.assertIsNone(p.accept(self.r))
        self.assertIsNotNone(p.accept(replace(self.r,device=43)))
        p.accept(replace(self.l,device=0))
        self.assertFalse(p.pending)
        p.accept(replace(self.l,kind=STREAM_GAP,epoch=0))
        self.assertEqual(p.stats['invalid_identity'],2)
        self.assertEqual(p.stats['stream_gaps'],3)
        p.accept(replace(self.l,pair=2,seq=3))
        self.assertIsNotNone(p.accept(replace(self.r,pair=2,seq=4)))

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

    def test_corrupt_image_cannot_inject_record(self):
        d = Decoder()
        packet = bytearray(encode(self.l))
        nested = encode(replace(self.r,kind=HEALTH,payload=b'{}'))
        packet[80:80+len(nested)] = nested
        self.assertEqual(list(d.feed(packet+encode(self.r),report_loss=True)),[None,self.r])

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
