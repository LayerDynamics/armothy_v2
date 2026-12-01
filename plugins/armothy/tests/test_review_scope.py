import unittest

from review_geometry import in_occurrence_scope


class ReviewScopeTests(unittest.TestCase):
    def test_scoped_diagnostics_exclude_unrelated_instances(self):
        self.assertTrue(in_occurrence_scope('Base:1+axis:1+bearing:1',['Base:1+axis:1']))
        self.assertTrue(in_occurrence_scope('Base:1+axis:1',['Base:1+axis:1']))
        self.assertFalse(in_occurrence_scope('Base:1+axis:10',['Base:1+axis:1']))
        self.assertFalse(in_occurrence_scope('Segment:1+bearing:1',['Base:1']))
        self.assertTrue(in_occurrence_scope('Segment:1+bearing:1',None))


if __name__=='__main__':unittest.main()
