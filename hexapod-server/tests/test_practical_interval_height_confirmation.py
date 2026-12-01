"""Bounded preparation only; never launches a qualification campaign."""
from collections import Counter
import copy
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import practical_interval_height_confirmation as h
import practical_interval_qualification as q


class HeightConfirmation(unittest.TestCase):
    def test_allocation_and_new_seed_namespace(self):
        specs = h.specifications('preparation-only')
        self.assertEqual(len(specs),200)
        self.assertEqual(len({s['seed'] for s in specs}),200)
        self.assertEqual(set(s['regime'] for s in specs),{'twice_variance_range'})
        self.assertEqual(set(Counter((s['motion_variant'],s['scenario']) for s in specs).values()),{10})
        self.assertEqual(set(Counter(s['time_stratum'] for s in specs).values()),{10})
        old = q.specifications('practical-interval-uncertainty-v1-200-20261104-01')
        self.assertFalse({s['seed'] for s in old} & {s['seed'] for s in specs})
        self.assertEqual(specs,h.specifications('preparation-only'))

    def test_manifest_integrity_and_one_shot_root(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)/'unused'; m = h.freeze('preparation-only',root)
            self.assertEqual(h.validate(m),root)
            for field,value in (('candidate_sha256','0'*64),('trials',m['trials'][:199]),
                                ('model',{}),('source_sha256',{}),('control_authority',True)):
                changed = copy.deepcopy(m); changed[field] = value
                changed['manifest_sha256'] = q.digest({k:v for k,v in changed.items() if k != 'manifest_sha256'})
                with self.assertRaises(ValueError): h.validate(changed)
            root.mkdir()
            with self.assertRaisesRegex(ValueError,'retries forbidden'): h.run(m)

    def test_boundary_failures_and_companion_guard(self):
        m = {'manifest_sha256':'unit-only','trials':h.specifications('aggregation-only')}
        rows = [{'trial_key':s['trial_key'],'regime':s['regime'],
                 'coverage_success':dict.fromkeys(('height','velocity','tilt'),True),
                 'accuracy_and_integrity_pass':dict.fromkeys(('height','velocity','tilt'),True),**q.FLAGS} for s in m['trials']]
        for row in rows[:13]: row['coverage_success']['height'] = False
        report = h.aggregate(m,rows)
        self.assertEqual(report['height_covered'],187)
        self.assertTrue(report['height_confirmation_pass'])
        self.assertFalse(report['uncertainty_qualified']); self.assertFalse(report['control_authority'])
        rows[13]['coverage_success']['height'] = False
        self.assertFalse(h.aggregate(m,rows)['height_confirmation_pass'])
        rows[13]['coverage_success']['height'] = True
        rows[0]['accuracy_and_integrity_pass']['velocity'] = False
        self.assertFalse(h.aggregate(m,rows)['height_confirmation_pass'])
        with self.assertRaises(ValueError): h.aggregate(m,rows[:-1])
        duplicate = rows[:-1]+[rows[0]]
        with self.assertRaises(ValueError): h.aggregate(m,duplicate)


if __name__ == '__main__': unittest.main()
