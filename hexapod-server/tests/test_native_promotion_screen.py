import copy
import pathlib
import sys
import tempfile
import unittest
import os
import subprocess

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]/'tools'))
import run_native_promotion_screen as p

BINARY = pathlib.Path(sys.argv[1]).resolve() if len(sys.argv) == 2 else None
sys.argv = sys.argv[:1]


def fixture(case='transitions'):
    trial = dict(case=case, seed=17, coverage_index=1450)
    summary = dict(noise_seed=17, case=case, noise_regime='combined',
                   feedback_time_policy='atomic_current_completed', command_convention='single_planar_request_v2',
                   max_control_lag_us=0, selected_components_mask=7,
                   physical_control_authority=False, uncertainty_qualified=False,
                   native_pi_selected=True, native_foot_tracking_selected=True, native_yaw_normalization_selected=True,
                   native_pi_component_reset_selected=True,
                   exact_stance_endpoint_selected=True, active_completed_feedback_probe=True,
                   accuracy_screen_pass=True, tilt_p95_deg=.2, steps=2401, applied_frames=2001,
                   available=2001, walk_frames=2001, bus_failures=0, runtime_faults=0, source_losses=0,
                   height_rmse_m=.004, height_p95_m=.008, velocity_rmse_mps=.003, velocity_p95_mps=.006,
                   collection_70_percent_gate=True, yaw_collection_70_percent_gate=True,
                   turn_translation_50mm_gate=True, translation_segments_70_percent_gate=True,
                   yaw_segment_70_percent_gate=True,
                   coverage_sample=dict(index=1450, query_us=8255000, expected_query_us=8255000,
                       available=True, finite=True, mean=[.14, .04, 0], covariance=[1e-5, 0, 0, 0, 1e-4, 0, 0, 0, 1e-4],
                       truth_height_m=.14, truth_velocity_mps=[.04, 0], tilt_rp_rad=[0, 0],
                       tilt_covariance=[1e-5, 0, 0, 1e-5], truth_tilt_rp_rad=[0, 0]))
    return summary, trial


class PromotionContract(unittest.TestCase):
    def test_coordinated_gait_is_a_distinct_candidate_not_inherited_admission(self):
        s,t=fixture()
        t.update(candidate=p.COHERENT_GAIT_DEMAND,completed_lag_steps=1)
        s.update(completed_lag_steps=1,feedback_time_policy=p.time_policy(1),max_control_lag_us=5000,
                 coherent_base_selected=True,native_gait_demand_selected=True)
        s.update({flag:True for flag in p.EXPERIMENT_FLAGS})
        s['coverage_sample']['query_us']-=5000;s['coverage_sample']['expected_query_us']-=5000
        self.assertTrue(p.score(s,t)['accuracy_integrity_pass'])
        for candidate in (p.BASELINE,p.COHERENT_INTEGRAL):
            with self.assertRaisesRegex(ValueError,'source/profile/authority'):
                p.score(s,dict(t,candidate=candidate))
        s['native_gait_demand_selected']=False
        with self.assertRaisesRegex(ValueError,'source/profile/authority'):
            p.score(s,t)
        env=p.candidate_environment(p.COHERENT_GAIT_DEMAND,1)
        self.assertEqual(env['HEXAPOD_NATIVE_GAIT_DEMAND_SCREEN'],'1')
        self.assertEqual(p.candidate_environment(p.COHERENT_INTEGRAL,1)['HEXAPOD_NATIVE_GAIT_DEMAND_SCREEN'],'0')
        for lag in (0,2):
            with self.assertRaises(ValueError):p.candidate_environment(p.COHERENT_GAIT_DEMAND,lag)

    def test_coherent_integral_candidate_is_explicit_and_keeps_original_query(self):
        for case in p.CASES:
            s,t=fixture(case)
            t.update(candidate=p.COHERENT_INTEGRAL,completed_lag_steps=1)
            s.update(completed_lag_steps=1,feedback_time_policy=p.time_policy(1),max_control_lag_us=5000,
                     coherent_base_selected=True)
            s.update({flag:True for flag in p.EXPERIMENT_FLAGS})
            s['coverage_sample']['query_us']-=5000
            s['coverage_sample']['expected_query_us']-=5000
            self.assertTrue(p.score(s,t)['accuracy_integrity_pass'])
            for flag in (*p.EXPERIMENT_FLAGS,'coherent_base_selected'):
                bad=copy.deepcopy(s);bad[flag]=False
                with self.assertRaisesRegex(ValueError,'source/profile/authority'):
                    p.score(bad,t)
            with self.assertRaises(ValueError):
                p.score(s,dict(t,candidate=p.BASELINE))
            s['coverage_sample']['query_us']+=5000
            s['coverage_sample']['expected_query_us']+=5000
            with self.assertRaisesRegex(ValueError,'preselected acquisition time'):
                p.score(s,t)

    def test_candidate_settings_are_not_environment_inheritance(self):
        selected=p.candidate_environment(p.COHERENT_INTEGRAL,1)
        self.assertTrue(all(selected[name]=='1' for name in p.EXPERIMENT_FLAGS.values()))
        self.assertTrue(all(p.ENV[name]=='0' for name in p.EXPERIMENT_FLAGS.values()))
        for candidate,lag in (('unknown',1),(p.COHERENT_INTEGRAL,0),(p.COHERENT_INTEGRAL,2)):
            with self.assertRaisesRegex(ValueError,'unsupported candidate/time policy'):
                p.candidate_environment(candidate,lag)

    @unittest.skipIf(BINARY is None, 'harness binary not provided')
    def test_invalid_trial_rejected_before_simulator_launch(self):
        env = dict(os.environ, **p.ENV)
        for seed, index in (('0', '650'), ('-1', '650'), ('1x', '650'),
                            ('18446744073709551616', '650'), ('1', '399'), ('1', '2401')):
            result = subprocess.run([str(BINARY), '--physics-promotion-screen', '/nonexistent-simulator',
                                     'transitions', seed, index], env=env, capture_output=True, text=True, timeout=5)
            if result.returncode == 77:
                self.skipTest('component evidence pins changed')
            self.assertEqual(result.returncode, 1)
            self.assertRegex(result.stderr, 'invalid promotion seed/index|coverage index outside')

    def test_strict_json(self):
        for text in ('{"x":1,"x":2}', '{"x":NaN}', '{"x":Infinity}'):
            with self.assertRaises(ValueError):
                p.loads(text)

    def test_exclusive_record(self):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory)/'result.json'
            p.write(path, {'x': 1})
            with self.assertRaises(FileExistsError):
                p.write(path, {'x': 2})
            self.assertEqual(p.loads(path.read_text()), {'x': 1})

    def test_good_components_all_cases(self):
        for case in p.CASES:
            s, t = fixture(case)
            result = p.score(s, t)
            self.assertTrue(result['behaviour_pass'])
            self.assertTrue(result['accuracy_integrity_pass'])
            self.assertEqual(result['coverage'], dict(height=True, velocity=True, tilt=True))

    def test_step_diagnostic_cannot_replace_transition_qualification(self):
        s,t=fixture('strafe')
        with self.assertRaisesRegex(ValueError, 'outside frozen promotion scope'):
            p.score(s,t)

    def test_never_pool_failed_transition_segment(self):
        s, t = fixture()
        for gate in ('translation_segments_70_percent_gate', 'yaw_segment_70_percent_gate', 'yaw_collection_70_percent_gate'):
            bad = copy.deepcopy(s)
            bad[gate] = False
            self.assertFalse(p.score(bad, t)['behaviour_pass'])

    def test_no_hidden_authority_or_selection(self):
        s, t = fixture()
        for flag in ('physical_control_authority', 'uncertainty_qualified', 'native_pi_selected',
                     'native_pi_component_reset_selected',
                     'native_foot_tracking_selected', 'native_yaw_normalization_selected',
                     'exact_stance_endpoint_selected', 'active_completed_feedback_probe'):
            bad = copy.deepcopy(s)
            bad[flag] = not bad[flag]
            with self.assertRaises(ValueError):
                p.score(bad, t)

    def test_identity_and_original_endpoint(self):
        s, t = fixture()
        for change in ({'seed': 18}, {'case': 'turn'}, {'coverage_index': 1451}):
            with self.assertRaises(ValueError):
                p.score(s, dict(t, **change))
        s['coverage_sample']['query_us'] += 1
        with self.assertRaises(ValueError):
            p.score(s, t)

    def test_component_diagnosis_cannot_be_scored_as_all_component_qualification(self):
        for mask in (None, 2, 3, 6):
            s, t = fixture()
            s['selected_components_mask'] = mask
            with self.assertRaisesRegex(ValueError, 'source/profile/authority'):
                p.score(s, t)

    def test_unscored_height_experiment_cannot_inherit_qualification(self):
        s, t = fixture()
        for flag in ('native_height_response_selected', 'native_height_reference_selected', 'coherent_base_selected',
                     'native_lateral_feedforward_selected', 'native_lateral_integral_selected',
                     'native_touchdown_handoff_selected', 'native_gait_demand_selected'):
            s, t = fixture()
            s[flag] = True
            with self.assertRaisesRegex(ValueError, 'source/profile/authority'):
                p.score(s, t)

    def test_lagged_value_keeps_original_scoring_time(self):
        for lag in (1, 2):
            s, t = fixture()
            t['completed_lag_steps'] = s['completed_lag_steps'] = lag
            s['feedback_time_policy'] = p.time_policy(lag)
            s['max_control_lag_us'] = lag*5000
            s['coverage_sample']['query_us'] -= lag*5000
            s['coverage_sample']['expected_query_us'] -= lag*5000
            self.assertTrue(p.score(s, t)['coverage']['height'])
            s['coverage_sample']['query_us'] += lag*5000
            s['coverage_sample']['expected_query_us'] += lag*5000
            with self.assertRaises(ValueError):
                p.score(s, t)

    def test_coverage_is_component_specific(self):
        s, t = fixture()
        s['coverage_sample']['truth_height_m'] += .02
        self.assertEqual(p.score(s, t)['coverage'], dict(height=False, velocity=True, tilt=True))
        s['coverage_sample']['truth_velocity_mps'][1] += .1
        s['coverage_sample']['truth_tilt_rp_rad'][0] += .1
        self.assertEqual(p.score(s, t)['coverage'], dict(height=False, velocity=False, tilt=False))
        self.assertTrue(p.score(s, t)['behaviour_pass'])

    def test_unavailable_is_not_covered(self):
        s, t = fixture()
        s['coverage_sample']['available'] = False
        self.assertFalse(any(p.score(s, t)['coverage'].values()))

    def test_accuracy_not_just_declared_pass(self):
        s, t = fixture()
        s['height_rmse_m'] = .011
        self.assertFalse(p.score(s, t)['accuracy_integrity_pass'])

    def test_singular_asymmetric_or_nonfinite_covariance(self):
        s, t = fixture()
        for matrix in ([0, 0, 0, 0], [1, 2, 2, 1], [1, .1, .2, 1], [float('nan'), 0, 0, 1]):
            bad = copy.deepcopy(s)
            bad['coverage_sample']['tilt_covariance'] = matrix
            with self.assertRaises(ValueError):
                p.score(bad, t)

    def test_wilson_matches_previous_evidence(self):
        self.assertAlmostEqual(p.wilson_lower(197, 200), .9630634820076378, places=12)
        self.assertLess(p.wilson_lower(18, 18), .90)
        self.assertGreater(p.wilson_lower(200, 200), .90)

    def test_qualification_requires_identical_passing_development(self):
        pins = {'candidate': 'abc'}
        manifest = dict(stage='development', count=24, pins=pins)
        result = dict(stage='development', manifest_sha256='manifest', all_behaviour_accuracy_integrity_pass=True,
                      results=[dict(pass_value=True, score=dict(accuracy_integrity_pass=True, behaviour_pass=True)) for _ in range(24)])
        for row in result['results']:
            row['pass'] = row.pop('pass_value')
        p.validate_development(result, manifest, 'manifest', pins)
        with self.assertRaises(ValueError):
            p.validate_development(result, manifest, 'manifest', pins, 1, p.COHERENT_INTEGRAL)
        coherent_manifest=dict(manifest,candidate=p.COHERENT_INTEGRAL,completed_lag_steps=1)
        coherent_result=dict(result,candidate=p.COHERENT_INTEGRAL)
        p.validate_development(coherent_result,coherent_manifest,'manifest',pins,1,p.COHERENT_INTEGRAL)
        with self.assertRaises(ValueError):
            p.validate_development(result,coherent_manifest,'manifest',pins,1,p.COHERENT_INTEGRAL)
        for index in range(24):
            bad = copy.deepcopy(result)
            bad['results'][index]['pass'] = False
            with self.assertRaises(ValueError):
                p.validate_development(bad, manifest, 'manifest', pins)
        for changed_pins, checksum in (({'candidate': 'changed'}, 'manifest'), (pins, 'changed')):
            with self.assertRaises(ValueError):
                p.validate_development(result, manifest, checksum, changed_pins)
        with self.assertRaises(ValueError):
            p.validate_development(result, manifest, 'manifest', pins, completed_lag_steps=2)
        result['all_behaviour_accuracy_integrity_pass'] = False
        with self.assertRaises(ValueError):
            p.validate_development(result, manifest, 'manifest', pins)


if __name__ == '__main__':
    unittest.main()
