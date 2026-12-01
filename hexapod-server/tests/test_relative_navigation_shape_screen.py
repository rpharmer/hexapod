import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

SPEC = importlib.util.spec_from_file_location('shape_screen', Path(__file__).resolve().parents[1] / 'tools/run_relative_navigation_shape_screen.py')
M = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(M)


def output(slot):
    return {'case': 'bounded_original_innovation_shape_candidate', 'steps': slot['frame'], 'rule': slot['rule'],
            'status': 'completed', 'computed': True, 'CDF_probes_valid': False, 'raw_count': 4,
            'branches': [{'node': n, 'original_raw_fault_mask': m, 'computed': True} for n in range(6) for m in range(16)],
            'CDF_probes': [{'candidate_cdf_raw': -1}] * 60, 'mean': [0] * 15,
            'covariance': [[0] * 15 for _ in range(15)], 'log_evidence': 0}


class Contracts(unittest.TestCase):
    def test_fixed_plan(self):
        slots = M.requests()
        self.assertEqual(len(slots), 72)
        self.assertEqual(len({x['id'] for x in slots}), 72)
        self.assertEqual(slots[0]['id'], 'h2-missing-f4-sparse2')
        self.assertEqual({x['frame'] for x in slots}, {4, 8, 16})

    def test_invalid_CDF_not_hidden_or_qualified(self):
        slot = M.requests()[0]
        raw = output(slot)
        self.assertEqual(M.classify(raw, slot), 'completed')
        self.assertFalse(raw['CDF_probes_valid'])
        self.assertEqual(raw['CDF_probes'][0]['candidate_cdf_raw'], -1)

    def test_identity(self):
        slot = M.requests()[0]
        raw = output(slot)
        raw['steps'] = 16
        self.assertEqual(M.classify(raw, slot), 'invalid_output')

    def test_no_subset_normalization(self):
        slot = M.requests()[0]
        raw = output(slot)
        raw['branches'].pop()
        self.assertEqual(M.classify(raw, slot), 'invalid_output')
        raw = output(slot)
        raw['branches'][-1]['computed'] = False
        self.assertEqual(M.classify(raw, slot), 'invalid_output')

    def test_duplicate_branch(self):
        slot = M.requests()[0]
        raw = output(slot)
        raw['branches'][-1] = raw['branches'][0]
        self.assertEqual(M.classify(raw, slot), 'invalid_output')

    def test_capacity_needs_evidence(self):
        slot = M.requests()[0]
        raw = output(slot)
        raw.update(status='capacity_refused', computed=False)
        self.assertEqual(M.classify(raw, slot), 'invalid_output')
        raw['raw_count'] = 16
        self.assertEqual(M.classify(raw, slot), 'capacity_refused')

    def test_nonfinite_partial_not_scored(self):
        slot = M.requests()[0]
        raw = output(slot)
        raw['mean'][0] = float('nan')
        self.assertEqual(M.classify(raw, slot), 'invalid_output')
        raw = output(slot)
        raw['computed'] = False
        self.assertEqual(M.classify(raw, slot), 'numerically_unresolved')

    def test_exclusive_outputs(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'record.json'
            M.write(path, {'first': True})
            with self.assertRaises(FileExistsError):
                M.write(path, {'replacement': True})
            self.assertEqual(json.loads(path.read_text()), {'first': True})


if __name__ == '__main__':
    unittest.main()
