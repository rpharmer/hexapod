import copy
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

SPEC = importlib.util.spec_from_file_location("retention", Path(__file__).resolve().parents[1] / "tools/compare_relative_navigation_rbpf_retention.py")
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class RetentionContracts(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.paths = [Path(self.temp.name) / name for name in ("baseline", "candidate")]
        self.manifest = dict(requests=[dict(key="fixed", source_sha256="frozen", stream_seed=3)],
                             settings=dict(nodes=6, replicas_per_model_node=2, declared_capture_frontier=False),
                             gates=dict(mean_over_reference_SD=.25, truth_CDF=.05, publication_age_seconds=.05))
        node = dict(log_evidence=1., weight=1./12, resamplings=1, auxiliary_resamplings=0, initial_ancestors=256,
                    domain_zeros=0, sampled_faults=2, raw_updates=4, missing_updates=0)
        score = dict(computed=True, unchanged_mean_CDF_screen_pass=True,
                     axes=[dict(axis=str(i), candidate_mean=.1, candidate_variance=.2,
                                candidate_cdf_at_truth=.3, candidate_cdf_left_at_truth=.3) for i in range(15)],
                     nodes=[copy.deepcopy(node) for _ in range(12)])
        self.report = dict(held_out_opened=False, confidence_qualified=False, control_qualified=False,
                           deadline_qualified=False, outcomes=[dict(key="fixed", status="completed", score=score)])
        for path in self.paths:
            path.mkdir()
            (path / "manifest.json").write_text(json.dumps(self.manifest))
            (path / "report.json").write_text(json.dumps(self.report))

    def test_equal_streams_and_representation_only_change(self):
        manifest = copy.deepcopy(self.manifest)
        manifest["settings"]["declared_capture_frontier"] = True
        (self.paths[1] / "manifest.json").write_text(json.dumps(manifest))
        result = MODULE.compare(*self.paths)
        self.assertTrue(result["passed"])
        self.assertFalse(result["new_accuracy_trials"])
        self.assertFalse(result["full_covariance_claim"])

    def test_refuse_changed_model_budget_stream_gate_or_missing_outcome(self):
        for mutate in (
            lambda m: m["requests"][0].update(stream_seed=4),
            lambda m: m["settings"].update(replicas_per_model_node=1),
            lambda m: m["gates"].update(truth_CDF=.06),
        ):
            with self.subTest(mutate=mutate):
                manifest=copy.deepcopy(self.manifest);mutate(manifest)
                (self.paths[1] / "manifest.json").write_text(json.dumps(manifest))
                with self.assertRaises(AssertionError):MODULE.compare(*self.paths)
        (self.paths[1] / "manifest.json").write_text(json.dumps(self.manifest))
        for mutate in (
            lambda r: r.update(outcomes=[]),
            lambda r: r.update(deadline_qualified=True),
            lambda r: r["outcomes"][0]["score"]["nodes"][0].update(resamplings=2),
            lambda r: r["outcomes"][0]["score"]["axes"][0].update(candidate_mean=float("nan")),
            lambda r: r["outcomes"][0]["score"]["axes"][0].update(candidate_cdf_at_truth=.301),
            lambda r: r["outcomes"][0]["score"]["axes"][0].update(axis="different"),
        ):
            with self.subTest(mutate=mutate):
                report=copy.deepcopy(self.report);mutate(report)
                (self.paths[1] / "report.json").write_text(json.dumps(report))
                with self.assertRaises(AssertionError):MODULE.compare(*self.paths)


if __name__ == "__main__":
    unittest.main()
