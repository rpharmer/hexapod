from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"hexapod-server/tools"))
from generate_practical_probabilistic_trial import make_trial, write_trial
from run_practical_probabilistic_faults import run_faults


class FaultTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.directory = Path(cls.temp.name)
        write_trial(cls.directory/"stationary", make_trial("stationary", "nominal", 20261111))
        cls.report = run_faults(cls.directory/"stationary", cls.candidate, cls.directory/"faults")
        cls.cases = {c["name"]: c for c in cls.report["cases"]}

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_complete_fixed_matrix_checks(self):
        self.assertEqual(len(self.cases), 15)
        self.assertTrue(self.report["checks_pass"], [(n, c["checks"]) for n, c in self.cases.items() if not c["checks_pass"]])
        self.assertFalse(self.report["software_qualified"])
        self.assertFalse(self.report["control_authority"])

    def test_context_domain_is_rejected_before_poisoning_history(self):
        case = self.cases["invalid_pitch"]
        self.assertEqual(case["rejected_events"], 1)
        self.assertTrue(case["checks_pass"], case["checks"])

    def test_missing_evidence_does_not_publish_as_fresh(self):
        for case in self.cases.values():
            self.assertEqual(case["invalid_publications"], 0, case["name"])
            self.assertLessEqual(case["retained_peak"], 256)
            self.assertLessEqual(case["last_replay_applications_peak"], 256)

    def test_complete_gap_and_epoch_restart_limits_are_explicit(self):
        self.assertIsNotNone(self.cases["all_sources_gap_requires_restart"]["limitation"])
        self.assertIsNotNone(self.cases["wrong_epoch"]["limitation"])
        self.assertEqual(self.cases["wrong_epoch"]["returncode"], 2)
        self.assertEqual(self.cases["unsupported_source_profile"]["emitted_queries"], 0)

    def test_indistinguishable_flow_bias_is_not_claimed_detected(self):
        bias = self.cases["indistinguishable_flow_bias"]
        self.assertEqual(bias["rejected_events"], 0)
        self.assertGreater(bias["velocity_error_rmse_mps_including_unavailable"], .035)
        self.assertIsNotNone(bias["limitation"])

    def test_exclusive_artifacts_and_all_case_logs(self):
        for name in self.cases:
            for artifact in ("public-input.jsonl", "candidate.jsonl", "candidate.stderr", "case.json"):
                self.assertTrue((self.directory/"faults"/name/artifact).exists())
        with self.assertRaises(FileExistsError):
            run_faults(self.directory/"stationary", self.candidate, self.directory/"faults")


if __name__ == "__main__":
    FaultTests.candidate = Path(sys.argv[1])
    unittest.main(argv=[sys.argv[0]])
