"""Synthetic integrity checks: never launch/re-score an evaluation seed."""
import copy
import hashlib
import json
import pathlib
import sys
import tempfile
import unittest
import io
import tarfile
from unittest.mock import patch

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]/"tools"))
import audit_native_set_qualification as a


def score(raw):
    return {"schema_version": 2, "scope": "independent_generator_evaluation_score", "seed": 10**12,
            "regime": 0, "cycles": 600, "expanded": True, "input_trace_verified": True,
            "qualification_trials": 1, "conditional_software_set_qualified": False,
            "native_qualified": False, "uncertainty_qualified": False, "control_authority": False,
            "ready": {"height": 600, "vertical": 600, "flow": 300},
            "truth_outside": {"height": 0, "vertical": 0, "flow": 0},
            "gates": dict.fromkeys(("containment", "availability", "height_usefulness", "planar_usefulness", "processing_p99"), True),
            "development_pass": True,
            "sufficient_statistics": {name: {"n": n, "sum_squared": .001, "above_p95_gate": 0} for name, n in (("height_observation", 600), ("current_height", 600), ("planar_velocity", 300))},
            "input_sha256": hashlib.sha256(raw).hexdigest()}


class AuditTests(unittest.TestCase):
    def test_archive_is_bounded_not_extracted_and_requires_complete_hashes(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = pathlib.Path(temporary)/"sources.tar.gz"
            payloads = {"unit.cpp": b"synthetic source", "binary": b"synthetic executable", "worker": b"synthetic worker"}
            manifest = {"repository": "/unit", "binary": "/unit/binary", "worker_binary": "/unit/worker",
                        "source_sha256": {"unit.cpp": hashlib.sha256(payloads["unit.cpp"]).hexdigest()},
                        "binary_sha256": hashlib.sha256(payloads["binary"]).hexdigest(), "worker_sha256": hashlib.sha256(payloads["worker"]).hexdigest()}
            def archive(extra=None, omit=None):
                with tarfile.open(path, "w:gz") as t:
                    records = {**payloads, "manifest.json": json.dumps(manifest).encode()}
                    if extra:
                        records.update(extra)
                    for name, data in records.items():
                        if name == omit:
                            continue
                        member = tarfile.TarInfo(name); member.size = len(data)
                        t.addfile(member, io.BytesIO(data))
            archive(); self.assertEqual(len(a.verify_archive(manifest, path, False)), 64)
            archive(omit="unit.cpp")
            with self.assertRaises(ValueError):
                a.verify_archive(manifest, path, False)
            archive(extra={"../outside": b"never extract"})
            with self.assertRaises(ValueError):
                a.verify_archive(manifest, path, False)
            archive(extra={"unit.cpp": b"tampered"})
            with self.assertRaises(ValueError):
                a.verify_archive(manifest, path, False)

    def test_individual_report_never_grants_authority(self):
        original = score(b"synthetic")
        for flag in ("conditional_software_set_qualified", "native_qualified", "uncertainty_qualified", "control_authority"):
            changed = copy.deepcopy(original); changed[flag] = True
            with self.assertRaises(ValueError):
                a.from_score(changed, 0, 0, 10**12)

    def test_gate_and_denominator_contradictions_rejected(self):
        original = score(b"synthetic")
        for mutation in (lambda r: r["truth_outside"].update(height=1),
                         lambda r: r["ready"].update(flow=0),
                         lambda r: r["sufficient_statistics"]["current_height"].update(n=599),
                         lambda r: r["sufficient_statistics"]["current_height"].update(sum_squared=float("nan")),
                         lambda r: r.update(seed=True), lambda r: r.update(cycles=600.0)):
            changed = copy.deepcopy(original); mutation(changed)
            with self.assertRaises(ValueError):
                a.from_score(changed, 0, 0, 10**12)

    def test_missing_output_not_simultaneously_covered(self):
        report = score(b"synthetic"); report["ready"]["flow"] = 299
        report["sufficient_statistics"]["planar_velocity"]["n"] = 299
        row = a.from_score(report, 0, 0, 10**12)
        self.assertTrue(row["pass"])
        self.assertFalse(row["containment"])

    def test_raw_tamper_and_log_disagreement_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = pathlib.Path(temporary); raw = b"synthetic unit artifact, not a trajectory\n"
            report = score(raw); row = a.from_score(report, 0, 0, 10**12)
            (path/"evaluation-0-0000.jsonl").write_bytes(raw)
            (path/"evaluation-0-0000.stderr").write_bytes(b"")
            (path/"evaluation-0-0000-score.json").write_text(json.dumps(report))
            self.assertEqual(len(a.verify_trial(row, {"seed_base": 10**12}, path)), 64)
            bad = copy.deepcopy(row); bad["pass"] = False
            with self.assertRaises(ValueError):
                a.verify_trial(bad, {"seed_base": 10**12}, path)
            (path/"evaluation-0-0000.jsonl").write_bytes(raw+b"changed")
            with self.assertRaises(ValueError):
                a.verify_trial(row, {"seed_base": 10**12}, path)

    def test_recomputation_mismatch_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = pathlib.Path(temporary); raw = b'{"unit":"synthetic, not a trajectory"}\n'
            report = score(raw); row = a.from_score(report, 0, 0, 10**12)
            (path/"evaluation-0-0000.jsonl").write_bytes(raw)
            (path/"evaluation-0-0000.stderr").write_bytes(b"")
            (path/"evaluation-0-0000-score.json").write_text(json.dumps(report))
            with patch.object(a, "score_evaluation", return_value={"different": True}):
                with self.assertRaises(ValueError):
                    a.verify_trial(row, {"seed_base": 10**12}, path, True)

    def test_harness_error_remains_failed_and_cannot_have_extra_claims(self):
        row = {"regime": 0, "trial": 0, "seed": 10**12, "pass": False, "harness_error": "synthetic failure"}
        self.assertIsNone(a.verify_trial(row, {"seed_base": 10**12}, pathlib.Path("/not/read")))
        row["pass"] = True
        with self.assertRaises(ValueError):
            a.verify_trial(row, {"seed_base": 10**12}, pathlib.Path("/not/read"))


if __name__ == "__main__":
    unittest.main()
