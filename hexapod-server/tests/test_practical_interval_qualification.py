"""Small preparation checks. This never launches a qualification campaign."""
import copy
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'hexapod-server/tools'))
import practical_interval_qualification as q
from generate_practical_interval_qualification import generate


class IntervalQualification(unittest.TestCase):
    def test_fixed_budget_independent_queries_and_strict_manifest(self):
        specs=q.specifications('preparation-unit-only')
        self.assertEqual(len(specs),200)
        self.assertEqual(Counter(s['regime'] for s in specs),dict(zip(q.REGIMES,(67,67,66))))
        self.assertEqual(len({s['seed'] for s in specs}),200)
        self.assertEqual(specs,q.specifications('preparation-unit-only'))
        self.assertTrue(all(3000000<s['coverage_query_us']<13000000 for s in specs))
        for bad in ('','../reuse','WITH SPACE'):
            with self.assertRaises(ValueError):q.specifications(bad)
        with tempfile.TemporaryDirectory() as directory:
            m=q.freeze('preparation-unit-only',Path(directory)/'unused');q.validate(m)
            for field,value in (('candidate_argument','--forward-mean-diagnostic'),('trials',m['trials'][:199]),('control_authority',True)):
                bad=copy.deepcopy(m);bad[field]=value;bad['manifest_sha256']=q.digest({k:v for k,v in bad.items() if k!='manifest_sha256'})
                with self.assertRaises(ValueError):q.validate(bad)

    def test_independent_source_and_actual_completed_replay(self):
        spec=q.specifications('preparation-unit-only')[0]
        inputs,refs,diagnostics=generate(spec)
        self.assertNotIn('references',inputs);self.assertNotIn('regime',inputs)
        self.assertEqual(len(refs),2401);self.assertEqual(inputs['model'],q.candidate_model())
        self.assertLess(diagnostics['max_flow_quadrature_difference_rad'],1e-9)
        imus=sorted((e for e in inputs['events'] if e['kind']=='imu'),key=lambda e:e['acquired_end_us'])
        self.assertEqual(imus[0]['acquired_start_us'],imus[0]['acquired_end_us'])
        self.assertTrue(all(e['acquired_end_us']-e['acquired_start_us']==5000 for e in imus[1:]))
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'inputs.json';q.write(path,inputs)
            child=subprocess.run([str(ROOT/q.CANDIDATE),str(path),q.ARGUMENT],capture_output=True,text=True,timeout=30)
            self.assertEqual(child.returncode,0,child.stderr)
            rows=[json.loads(line) for line in child.stdout.splitlines()]
            report=q.score_trial(spec,refs,rows)
            self.assertEqual(report['coverage_query_us'],spec['coverage_query_us'])
            self.assertLessEqual(report['peak_pending'],64)
            self.assertTrue(all(row.get('estimate_us')==row['query_us'] for row in rows if row['available']))
            # The scorer must reject illicit authority, future information and
            # malformed covariance, not merely return a green summary.
            for variant in range(3):
                changed=copy.deepcopy(rows)
                if variant==0:changed[800]['control_authority']=True
                if variant==1:changed[800]['max_assimilated_end_us']=changed[800]['query_us']+1
                if variant==2:changed[800]['covariance_h_vx_vy'][0][0]=-1
                with self.assertRaises(ValueError):q.score_trial(spec,refs,changed)
            # Changing private truth changes scoring, never candidate input.
            changed_refs=copy.deepcopy(refs)
            for r in changed_refs:r['height_m']+=.1
            self.assertFalse(q.score_trial(spec,changed_refs,rows)['accuracy_and_integrity_pass']['height'])

    def test_unavailable_and_failed_trials_count_in_denominator(self):
        m={'manifest_sha256':'test','trials':q.specifications('denominator-unit-only')}
        results=[{'trial_key':s['trial_key'],'regime':s['regime'],
                  'coverage_success':dict.fromkeys(('height','velocity','tilt'),True),
                  'accuracy_and_integrity_pass':dict.fromkeys(('height','velocity','tilt'),True)} for s in m['trials']]
        self.assertTrue(q.aggregate(m,results)['all_components_pass'])
        for row in results:row['coverage_success']['tilt']=False
        report=q.aggregate(m,results)
        self.assertTrue(report['component_pass']['height']);self.assertFalse(report['component_pass']['tilt'])
        self.assertTrue(all(report['per_regime'][r]['tilt']['successes']==0 for r in q.REGIMES))
        with self.assertRaises(ValueError):q.aggregate(m,results[:-1])


if __name__=='__main__':unittest.main()
