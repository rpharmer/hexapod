#!/usr/bin/env python3
import json
import pathlib
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'tools'))
from audit_native_promotion_result import audit, failure_classes
import run_native_promotion_screen as campaign
from test_native_promotion_screen import fixture


class FailureCensus(unittest.TestCase):
    def baseline(self):
        return dict(case='transitions', steps=2401, accuracy_screen_pass=True,
                    translation_segment_collection_ratios=[.8, .75, .72],
                    collection_70_percent_gate=True, yaw_collection_70_percent_gate=True,
                    yaw_segment_70_percent_gate=True, coverage_sample={})

    def test_passing_summary(self):
        self.assertEqual(failure_classes(self.baseline()), [])

    def test_early_fault_is_not_misclassified_as_three_translation_misses(self):
        summary = self.baseline()
        summary.update(steps=618, runtime_faults=1, aid_reason_at_fault='missing_or_stale_completed_state',
                       accuracy_screen_pass=False, coverage_sample=None,
                       translation_segment_collection_ratios=[.67, 0, 0])
        self.assertEqual(failure_classes(summary), [
            'runtime_fault:missing_or_stale_completed_state', 'accuracy_or_incomplete_trajectory',
            'preselected_endpoint_unavailable'])

    def test_full_segment_misses_remain_separate(self):
        summary = self.baseline()
        summary['translation_segment_collection_ratios'] = [.8, .69, .66]
        self.assertEqual(failure_classes(summary), ['reverse_collection', 'strafe_collection'])

    def test_yaw_denominators_not_substituted(self):
        summary = self.baseline()
        summary.update(yaw_collection_70_percent_gate=False, yaw_segment_70_percent_gate=False)
        self.assertEqual(failure_classes(summary), ['whole_profile_yaw_collection', 'active_yaw_segment_collection'])

    def test_turn_drift_not_ignored(self):
        summary = self.baseline()
        summary.update(case='turn', translation_segment_collection_ratios=None, turn_translation_50mm_gate=False)
        self.assertEqual(failure_classes(summary), ['turn_translation'])

    def recorded(self, directory):
        directory = pathlib.Path(directory)
        (directory / 'raw').mkdir()
        summary, trial = fixture()
        scored = campaign.score(summary, trial)
        record = dict(index=0, **trial, summary=summary, score=scored, returncode=0, **{'pass': True})
        manifest = dict(count=1, trials=[trial], pins={}, stage='development')
        campaign.write(directory / 'manifest.json', manifest)
        checksum = campaign.sha(directory / 'manifest.json')
        components = {key: dict(covered=1, total=1, wilson_lower=campaign.wilson_lower(1, 1))
                      for key in ('height', 'velocity', 'tilt')}
        campaign.write(directory / 'result.json', dict(results=[record], manifest_sha256=checksum,
                       components=components, all_behaviour_accuracy_integrity_pass=True,
                       statistical_component_gates_pass=False, simulation_promotion_eligible=False))
        campaign.write(directory / 'raw' / '000.json', record)
        (directory / 'raw' / '000.stdout').write_text(json.dumps(summary) + '\n')
        return checksum

    def test_raw_evidence_roundtrip_and_checksum(self):
        with tempfile.TemporaryDirectory() as directory:
            checksum = self.recorded(directory)
            result = audit(directory, checksum)
            self.assertTrue(result['raw_records_verified'])
            self.assertEqual(result['failure_count'], 0)
            self.assertFalse(result['global_control_admission'])
            with self.assertRaisesRegex(ValueError, 'checksum'):
                audit(directory, 'wrong')

    def test_missing_trial_and_forged_report_rejected(self):
        for variant in ('missing', 'forged'):
            with tempfile.TemporaryDirectory() as directory:
                checksum = self.recorded(directory)
                path = pathlib.Path(directory)
                if variant == 'missing':
                    (path / 'raw' / '000.json').unlink()
                else:
                    report = campaign.loads((path / 'result.json').read_text())
                    report['results'][0]['pass'] = False
                    (path / 'result.json').unlink()
                    campaign.write(path / 'result.json', report)
                with self.assertRaisesRegex(ValueError, 'raw'):
                    audit(directory, checksum)

    def test_forged_eligibility_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            checksum = self.recorded(directory)
            path = pathlib.Path(directory) / 'result.json'
            report = campaign.loads(path.read_text())
            report['simulation_promotion_eligible'] = True
            path.unlink()
            campaign.write(path, report)
            with self.assertRaisesRegex(ValueError, 'eligibility'):
                audit(directory, checksum)

    def recorded_coherent(self, directory):
        directory=pathlib.Path(directory);(directory/'raw').mkdir()
        trials=[];records=[]
        for index in range(24):
            summary,trial=fixture(campaign.CASES[index%6]);trial.update(seed=17+index,
                candidate=campaign.COHERENT_INTEGRAL,completed_lag_steps=1)
            summary.update(noise_seed=trial['seed'],completed_lag_steps=1,feedback_time_policy=campaign.time_policy(1),
                           max_control_lag_us=5000,coherent_base_selected=True)
            summary.update({flag:True for flag in campaign.EXPERIMENT_FLAGS})
            summary['coverage_sample']['query_us']-=5000;summary['coverage_sample']['expected_query_us']-=5000
            record=dict(index=index,**trial,summary=summary,score=campaign.score(summary,trial),returncode=0,**{'pass':True})
            trials.append(trial);records.append(record)
            campaign.write(directory/'raw'/f'{index:03d}.json',record)
            (directory/'raw'/f'{index:03d}.stdout').write_text(json.dumps(summary)+'\n')
        manifest=dict(schema_version=2,candidate=campaign.COHERENT_INTEGRAL,count=24,trials=trials,
                      completed_lag_steps=1,feedback_time_policy=campaign.time_policy(1),pins={},stage='development',
                      environment=campaign.candidate_environment(campaign.COHERENT_INTEGRAL,1))
        campaign.write(directory/'manifest.json',manifest);checksum=campaign.sha(directory/'manifest.json')
        campaign.write(directory/'result.json',dict(schema_version=2,candidate=campaign.COHERENT_INTEGRAL,
            completed_lag_steps=1,feedback_time_policy=campaign.time_policy(1),stage='development',
            results=records,manifest_sha256=checksum,components={key:dict(covered=24,total=24,
            wilson_lower=campaign.wilson_lower(24,24)) for key in ('height','velocity','tilt')},
            all_behaviour_accuracy_integrity_pass=True,statistical_component_gates_pass=False,
            simulation_promotion_eligible=False,physical_control_authority=False))
        return checksum

    def test_coherent_record_roundtrip_and_no_profile_substitution(self):
        for mutation in (None,lambda m:m.update(candidate=campaign.BASELINE),
                         lambda m:m.update(schema_version=1),
                         lambda m:m['environment'].update(HEXAPOD_NATIVE_LATERAL_INTEGRAL_SCREEN='0'),
                         lambda m:m['trials'][0].update(completed_lag_steps=2)):
            with tempfile.TemporaryDirectory() as directory:
                checksum=self.recorded_coherent(directory)
                if mutation is None:
                    self.assertEqual(audit(directory,checksum)['candidate'],campaign.COHERENT_INTEGRAL)
                    continue
                path=pathlib.Path(directory)/'manifest.json';manifest=campaign.loads(path.read_text())
                mutation(manifest);path.write_text(json.dumps(manifest));checksum=campaign.sha(path)
                with self.assertRaisesRegex(ValueError,'candidate|profile'):
                    audit(directory,checksum)

    def test_report_cannot_grant_authority(self):
        for flag in ('production_default_changed','physical_control_authority','global_control_admission','uncertainty_qualified'):
            with tempfile.TemporaryDirectory() as directory:
                checksum=self.recorded(directory);path=pathlib.Path(directory)/'result.json'
                report=campaign.loads(path.read_text());report[flag]=True;path.write_text(json.dumps(report))
                with self.assertRaisesRegex(ValueError,'authority'):
                    audit(directory,checksum)


if __name__ == '__main__':
    unittest.main()
