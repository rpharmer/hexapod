"""Synthetic harness tests only: no evaluation seeds or qualification launches."""
import copy
import pathlib
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]/"tools"))
import run_native_continuous_qualification as q


def manifest():
    m = {"schema_version": 1, "scope": "conditional_native_set_software_freeze_v2", "manifest_path": "/synthetic/unit/manifest.json", "repository": "/synthetic/unit", "head": "test-only", "dirty": True, "created_utc": "unit-test-not-a-freeze", "binary": "/synthetic/unit/binary", "worker_binary": "/synthetic/unit/worker", "binary_sha256": "a"*64, "worker_sha256": "b"*64, "source_sha256": {"unit.cpp": "c"*64}, "evidence_sha256": {"unit.json": "d"*64}, "compiler": "synthetic", "python_version": "synthetic", "host": "synthetic", "trials_per_regime": 1000, "cycles": 600, "regimes": [0, 1, 2, 3], "seed_base": 10**12, "seed_rule": "base + regime*100000 + trial", "parallel_workers": 2, "trial_timeout_s": 60, "qualification_trials": 0, "control_authority": False}
    m["stop_on_failure"] = True
    m["manifest_sha256"] = q.checksum(m)
    return m


def synthetic_results():
    return [{"regime": regime, "trial": trial, "pass": True, "containment": True, "zero_violations": True,
             "sufficient_statistics": {"current_height": {"n": 600, "sum_squared": .005**2*600, "above_p95_gate": 0}, "planar_velocity": {"n": 300, "sum_squared": .01**2*300, "above_p95_gate": 0}}}
            for regime in range(4) for trial in range(1000)]


class ManifestTests(unittest.TestCase):
    def test_fixed_boundary_probe_cannot_hide_a_missing_or_failed_edge(self):
        report = {"scope": "native_boundary_development", "case_count": 24, "pass": True, "qualification_trials": 0,
                  "conditional_software_set_qualified": False, "native_qualified": False, "uncertainty_qualified": False, "control_authority": False,
                  "cases": [{"seed": seed, "regime": regime, "range_error_m": r, "attitude_error_rad": a,
                             "height_ready": 600, "vertical_ready": 600, "flow_ready": 300, "truth_outside": 0,
                             "height_error_upper_rms_m": .009, "height_error_upper_p95_m": .015,
                             "flow_error_upper_rms_mps": .02, "flow_error_upper_p95_mps": .04, "pass": True}
                            for seed in (202, 1001, 1023) for regime in (1, 3) for r in (-.002, .002) for a in (-.006, .006)]}
        self.assertTrue(q.validate_boundaries(report))
        for mutate in (lambda r: r["cases"].pop(), lambda r: r["cases"].__setitem__(0, r["cases"][1]),
                       lambda r: r["cases"][0].update(height_error_upper_rms_m=.0101),
                       lambda r: r["cases"][0].update(flow_ready=284),
                       lambda r: r["cases"][0].update(truth_outside=1),
                       lambda r: r.update(control_authority=True)):
            bad = copy.deepcopy(report); mutate(bad)
            with self.assertRaises(ValueError):
                q.validate_boundaries(bad)

    def test_frozen_protocol_and_no_authority(self):
        value = q.validate_manifest(manifest())
        self.assertEqual(value["qualification_trials"], 0)
        self.assertIs(value["control_authority"], False)

    def test_missing_tampered_or_relaxed_contract_rejected(self):
        bad = manifest(); bad["cycles"] = 500
        with self.assertRaises(ValueError):
            q.validate_manifest(bad)
        for field, change in (("trials_per_regime", 10), ("seed_base", 101), ("parallel_workers", 3), ("control_authority", True), ("cycles", 600.0), ("qualification_trials", False)):
            bad = manifest(); bad[field] = change
            bad["manifest_sha256"] = q.checksum({k: v for k, v in bad.items() if k != "manifest_sha256"})
            with self.assertRaises(ValueError, msg=field):
                q.validate_manifest(bad)
        bad = manifest(); del bad["evidence_sha256"]
        with self.assertRaises(ValueError):
            q.validate_manifest(bad)

    def test_claim_once_rejects_restarts_and_overlapping_seed_ranges(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = pathlib.Path(temporary)/"registry"; original = manifest()
            q.claim_once(original, path)
            with self.assertRaises(ValueError):
                q.claim_once(original, path)
            overlap = copy.deepcopy(original); overlap["seed_base"] += 100000
            with self.assertRaises(ValueError):
                q.claim_once(overlap, path)
            new = copy.deepcopy(original); new["seed_base"] += 1000000
            q.claim_once(new, path)
            self.assertEqual(len(list(path.glob("*.claim.json"))), 2)

    def test_synthetic_full_score_never_grants_physical_authority(self):
        result = q.summarize(synthetic_results())
        self.assertTrue(result["conditional_software_set_qualified"])
        self.assertTrue(result["complete"])
        for field in ("native_qualified", "uncertainty_qualified", "control_authority"):
            self.assertIs(result[field], False)
        for regime in result["regimes"]:
            self.assertGreater(regime["one_sided_95_wilson_lower"], .99)

    def test_failures_duplicates_or_missing_trials_cannot_admit(self):
        original = synthetic_results()
        partial = original[:-1]
        bad = copy.deepcopy(original); bad[0]["pass"] = False; bad[0]["zero_violations"] = False
        duplicate = copy.deepcopy(original); duplicate[1]["trial"] = 0
        for rows in (partial, bad, duplicate):
            self.assertFalse(q.summarize(rows)["conditional_software_set_qualified"])
        self.assertFalse(q.summarize(partial)["complete"])
        self.assertFalse(q.summarize(duplicate)["complete"])

    def test_missing_output_is_not_a_simultaneously_covered_path(self):
        rows = synthetic_results(); rows[0]["containment"] = False
        result = q.summarize(rows)
        self.assertEqual(result["regimes"][0]["simultaneous_containment_trials"], 999)
        # Availability has its independent >=95% rule, not an invented 100%
        # gate. Wilson is diagnostic; no violations can be excused by it.
        self.assertTrue(result["conditional_software_set_qualified"])


if __name__ == "__main__":
    unittest.main()
