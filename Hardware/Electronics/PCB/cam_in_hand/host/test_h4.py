"""H4 optical replay through AVIS decoding, registration and snapshot checks."""
import json
from dataclasses import replace
from itertools import islice
from unittest import TestCase
from unittest.mock import patch

from benchmark_split import benchmark
from reconstruct import reconstruct
from snapshot import H4
from stream import Decoder, encode, RANGE_L9, HAND_IMAGE, THERMAL


class H4Replay(TestCase):
    def setUp(self):
        class Captured(Exception):
            pass

        def capture(chunks, cal, poses, masks, *args, **kwargs):
            self.cal, self.poses, self.masks = cal, poses, masks
            self.records = list(Decoder().feed(b''.join(islice(chunks, 4))))
            raise Captured

        with patch('benchmark_split.reconstruct', capture), self.assertRaises(Captured):
            benchmark(640, 1, 500, moving=True, h4=True)
        self.cal['scene_history_us'] = 150000
        self.cal['range']['distance_model'] = 'rectified_radial_mm'

    def replay(self, change=lambda r: r):
        out = {}
        wire = b''.join(encode(record) for r in self.records if (record := change(r)))
        reconstruct([wire[:123], wire[123:]], self.cal, self.poses, self.masks, out.__setitem__)
        self.assertFalse(any(x['snapshot_complete'] for k,x in out.items() if k != '42-1-4'))
        return out['42-1-4']

    def test_fresh(self):
        result = self.replay()
        self.assertTrue(result['snapshot_complete'], result['snapshot_json'])
        self.assertEqual(json.loads(result['snapshot_json'])['sensor_profile'], H4)
        self.assertEqual(set(json.loads(result['timing_json'])['channels']),
                         {'left','right','range','hand_camera'})
        self.assertFalse(any('thermal' in k for k in result))
        self.assertTrue(result['scene_range_new'])
        self.assertEqual(result['scene_vial_centers_base_mm'].shape, (0, 3))

    def test_missing_stale_and_wrong_source(self):
        for fields in (None, dict(us=255000), dict(calibration=18), dict(device=44)):
            with self.subTest(fields=fields):
                def change(r):
                    if r.kind != RANGE_L9:
                        return r
                    return None if fields is None else replace(r, **fields)
                self.assertFalse(self.replay(change)['snapshot_complete'])
        self.assertFalse(self.replay(lambda r: None if r.kind == HAND_IMAGE else r)['snapshot_complete'])

    def test_incompatible_profile(self):
        with self.assertRaisesRegex(ValueError, 'unexpected thermal'):
            self.replay(lambda r: replace(r, kind=THERMAL, payload=bytes(769))
                        if r.kind == RANGE_L9 else r)
        self.cal['hand']['revision'] = 18
        with self.assertRaisesRegex(ValueError, 'inconsistent H4'):
            self.replay()
        self.cal['sensor_profile'] = 'H4-typo'
        with self.assertRaisesRegex(ValueError, 'unknown sensor'):
            self.replay()
