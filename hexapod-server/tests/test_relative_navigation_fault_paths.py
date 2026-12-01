import copy
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest

TOOLS = Path(__file__).resolve().parents[1] / 'tools'
sys.path.insert(0, str(TOOLS))
SPEC = importlib.util.spec_from_file_location('fault_paths', TOOLS / 'run_relative_navigation_fault_paths.py')
M = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(M)


def output(slot):
    probes = [dict(axis=str(axis), kind=kind, value=value, inclusive=inclusive, candidate_cdf_raw=value)
              for axis in range(15) for kind, value, inclusive in [('lower', 0, True), ('upper', 1, True), ('left', .5, False), ('right', .5, True)]]
    return dict(case='bounded_conditional_fault_paths', status='completed', computed=True, steps=slot['frame'], points_per_node=slot['points'],
                paths_per_point=slot['paths'], seed=77, profile='drift', stimulus_fnv1a64='123', confidence_qualified=False,
                control_qualified=False, deadline_qualified=False, resampling=False, hypotheses_pruned=0, unseen_histories_not_zero_probability=True,
                mean=[0]*15, covariance=[[float(i==j) for i in range(15)] for j in range(15)], log_evidence=0, raw_count=4,
                nodes=[dict(node=n, computed=True, stream_seed=n+1, valid_input_points=slot['points'], domain_zero_points=0,
                            bit_draws=slot['points']*slot['paths']*4, maximum_bit_draws=slot['points']*slot['paths']*4) for n in range(6)],
                planned_conditional_output_states=6*slot['points']*slot['paths'], actual_conditional_output_states=6*slot['points']*slot['paths'],
                CDF_probes=probes, CDF_probes_valid=True)


class Contracts(unittest.TestCase):
    def setUp(self):
        self.slot = M.requests()[0]
        self.raw = output(self.slot)
        self.source = {k: self.raw[k] for k in ('seed', 'profile', 'stimulus_fnv1a64')}

    def classify(self):
        return M.classify(self.raw, self.slot, self.source, list(range(1, 7)))

    def test_plan_and_roles_are_frozen(self):
        slots = M.requests()
        self.assertEqual(len(slots), 96)
        self.assertEqual(len({s['id'] for s in slots}), 96)
        self.assertTrue(all(s['frame'] < 16 for s in slots[:64]))
        self.assertTrue(all(s['frame'] == 16 for s in slots[64:]))
        roles = M.roles(slots)
        self.assertEqual(len(roles), 576)
        self.assertEqual(len(set(roles.values())), 576)
        self.assertEqual(roles, M.roles(M.requests()))
        self.assertEqual(M.H.T.cycle_audit(roles)['streams'], 576)
        shifted = M.roles(slots, 'shifted-net')
        self.assertEqual(M.H.audit_new_against_history(shifted, roles)['streams'], 576)
        retrospective = M.roles(slots, 'all-observation')
        self.assertEqual(M.H.audit_new_against_history(retrospective, {**roles, **{'shifted:'+k:v for k,v in shifted.items()}})['streams'], 576)
        with self.assertRaises(ValueError):
            M.roles(slots, 'unknown')
        with self.assertRaises(ValueError):
            M.H.audit_new_against_history(roles, {'overlap': next(iter(roles.values()))})

    def test_completion_not_qualification(self):
        self.assertEqual(self.classify(), 'completed')
        self.raw['confidence_qualified'] = True
        self.assertEqual(self.classify(), 'invalid_output')

    def test_input_resolution_fixed_total_budget(self):
        slots=M.requests('input-resolution')
        self.assertEqual(len(slots),24)
        self.assertEqual({(s['points'],s['paths']) for s in slots},{(2048,8)})
        self.assertTrue(all(6*s['points']*s['paths']==98304 for s in slots))
        self.assertTrue(all(s['frame']<16 for s in slots[:16]))
        self.assertEqual(M.H.audit_new_against_history(M.roles(slots,'all-observation'),M.roles(M.requests(),'all-observation'))['streams'],144)
        with self.assertRaises(ValueError):M.requests('unknown')

    def test_long_history_preserves_horizon_and_budget(self):
        slots=M.requests('long-history')
        self.assertEqual(len(slots),16)
        self.assertTrue(all(s['frame']==16 for s in slots[:8]))
        self.assertTrue(all(s['frame']==64 for s in slots[8:]))
        self.assertTrue(all(6*s['points']*s['paths']==6144 for s in slots))
        self.assertEqual(M.H.audit_new_against_history(M.roles(slots,'all-observation'),M.roles(M.requests(),'all-observation'))['streams'],96)

    def test_identity_and_stream_check(self):
        self.raw['seed'] = 78
        self.assertEqual(self.classify(), 'invalid_output')
        self.raw['seed'] = 77
        self.raw['nodes'][0]['stream_seed'] = 999
        self.assertEqual(self.classify(), 'invalid_output')

    def test_no_subset_completion(self):
        self.raw['nodes'][-1]['computed'] = False
        self.assertEqual(self.classify(), 'invalid_output')
        self.raw['computed'] = False
        self.assertEqual(self.classify(), 'numerically_unresolved')

    def test_draw_and_state_budget_check(self):
        self.raw['nodes'][0]['bit_draws'] += 1
        self.assertEqual(self.classify(), 'invalid_output')

    def test_shifted_net_draw_budget_and_rule(self):
        self.raw['fault_rule'] = 'shifted-net'
        for node in self.raw['nodes']:
            node['bit_draws'] = self.slot['points']*4
            node['maximum_bit_draws'] = self.slot['points']*4
        self.assertEqual(M.classify(self.raw, self.slot, self.source, list(range(1, 7)), 'shifted-net'), 'completed')
        self.assertEqual(self.classify(), 'invalid_output')

    def test_all_observation_cache_and_draw_budget(self):
        self.raw['fault_rule'] = 'all-observation'
        for node in self.raw['nodes']:
            node['bit_draws'] = self.slot['points']*self.slot['paths']*5
            node['maximum_bit_draws'] = node['bit_draws']
            node['point_local_history_cache_hits'] = 1
            node['full_mixture_density_evaluations'] = self.slot['points']*self.slot['paths']-1
        self.assertEqual(M.classify(self.raw, self.slot, self.source, list(range(1, 7)), 'all-observation'), 'completed')
        self.raw['nodes'][0]['point_local_history_cache_hits'] = 0
        self.assertEqual(M.classify(self.raw, self.slot, self.source, list(range(1, 7)), 'all-observation'), 'invalid_output')
        self.raw = output(self.slot)
        self.raw['actual_conditional_output_states'] -= 1
        self.assertEqual(self.classify(), 'invalid_output')

    def test_atom_and_probability_validation(self):
        self.raw['CDF_probes'][2]['candidate_cdf_raw'] = .6
        self.assertEqual(self.classify(), 'probability_invalid')
        self.raw['CDF_probes'][2]['candidate_cdf_raw'] = -.1
        self.assertEqual(self.classify(), 'probability_invalid')
        self.raw['CDF_probes'][2]['candidate_cdf_raw'] = float('nan')
        self.assertEqual(self.classify(), 'invalid_output')

    def test_nonfinite_dimensions_and_duplicate_nodes(self):
        for modify in (lambda r: r['mean'].__setitem__(0, float('nan')), lambda r: r['covariance'][0].pop(),
                       lambda r: r['nodes'].__setitem__(5, copy.deepcopy(r['nodes'][0]))):
            self.raw = output(self.slot)
            modify(self.raw)
            self.assertEqual(self.classify(), 'invalid_output')

    def test_paired_error_separates_fault_integration(self):
        exact = copy.deepcopy(self.raw)
        exact.update(reference_covariance=exact['covariance'], maximum_raw_CDF_difference=.02)
        effect = M.paired_errors(self.raw, exact)
        self.assertTrue(effect['available'])
        self.assertEqual(effect['maximum_CDF_difference'], 0)
        self.assertEqual(effect['maximum_mean_difference_over_reference_SD'], 0)
        exact['points_per_node'] = 512
        with self.assertRaises(ValueError):
            M.paired_errors(self.raw, exact)
        exact['computed'] = False
        self.assertFalse(M.paired_errors(self.raw, exact)['available'])

    def test_exclusive_write(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'result.json'
            M.write(path, {'first': True})
            with self.assertRaises(FileExistsError):
                M.write(path, {'second': True})
            self.assertEqual(json.loads(path.read_text()), {'first': True})


if __name__ == '__main__':
    unittest.main()
