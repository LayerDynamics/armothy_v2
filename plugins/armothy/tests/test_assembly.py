import copy
import unittest
from assembly import assembly_digest

class AssemblyFingerprintTests(unittest.TestCase):
    def setUp(self):
        self.state={'components':[{'name':'A','bodies':[{'name':'one','volume':1},{'name':'two','volume':2}]},{'name':'B','bodies':[]}],
                    'joints':[{'name':'joint A','value':1},{'name':'joint B','value':2}],
                    'occurrences':[{'path':'A:1','transform':[1,2,3]}], 'timeline_marker':4}

    def test_reordered_collections_preserve_fingerprint(self):
        other=copy.deepcopy(self.state)
        other['components'][0]['bodies'].reverse()
        other['components'].reverse();other['joints'].reverse()
        self.assertEqual(assembly_digest(self.state),assembly_digest(other))

    def test_changed_geometry_pose_joint_or_timeline_is_detected(self):
        for change in (lambda s:s['components'][0]['bodies'][0].update(volume=1.00001),
                       lambda s:s['occurrences'][0]['transform'].reverse(),
                       lambda s:s['joints'][0].update(value=3),
                       lambda s:s.update(timeline_marker=3)):
            other=copy.deepcopy(self.state);change(other)
            self.assertNotEqual(assembly_digest(self.state),assembly_digest(other))

    def test_duplicate_and_missing_records_are_detected(self):
        for duplicate in (False,True):
            other=copy.deepcopy(self.state)
            if duplicate:other['joints'].append(copy.deepcopy(other['joints'][0]))
            else:other['joints'].pop()
            self.assertNotEqual(assembly_digest(self.state),assembly_digest(other))
