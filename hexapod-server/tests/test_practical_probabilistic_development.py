import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"hexapod-server/tools"))
from generate_practical_probabilistic_trial import make_trial, write_trial
from check_practical_probabilistic_trial import causal_messages
from run_practical_probabilistic_development import candidate_json, run
import copy


class DevelopmentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bundle = make_trial("changing_velocity", "nominal", 41)
        cls.candidate = getattr(cls, "candidate", ROOT/"hexapod-server/build-tests/replay_practical_probabilistic_filter")
        cls.temp = tempfile.TemporaryDirectory()
        cls.directory = Path(cls.temp.name)
        write_trial(cls.directory/"inputs", cls.bundle)
        cls.report = run(cls.directory/"inputs", cls.candidate, cls.directory/"outputs")

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_actual_current_filter_meets_development_accuracy_not_qualification(self):
        group = self.report["groups"][0]
        self.assertLess(group["height"]["rmse"], .01)
        self.assertLess(group["velocity"]["rmse"], .03)
        self.assertGreaterEqual(group["height"]["availability"], .95)
        self.assertGreaterEqual(group["velocity"]["availability"], .95)
        self.assertEqual(group["height"]["independent_coverage_trials"], 1)
        self.assertFalse(self.report["software_qualified"])
        self.assertFalse(self.report["control_authority"])

    def test_full_query_and_bounded_replay(self):
        self.assertEqual(self.report["scheduled_queries"], 2401)
        d = self.report["replay_diagnostics"]
        self.assertEqual(d["rejected_events"], 0)
        self.assertLessEqual(d["retained_events_peak"], 104)
        rows = [json.loads(line) for line in (self.directory/"outputs/candidate.jsonl").read_text().splitlines()]
        self.assertTrue(all(r["diagnostics"]["last_replay_applications"] <= 256 for r in rows))
        self.assertTrue(all(r["diagnostics"]["control_authority"] is False for r in rows))

    def test_tilt_and_relative_displacement_are_scored_separately(self):
        aux = self.report["development_auxiliary_accuracy"]
        self.assertEqual(aux["tilt_finite_post_startup_queries"], 2001)
        self.assertEqual(aux["tilt_independent_coverage_trials"], 1)
        self.assertEqual(len(aux["displacement_windows"]), 401)
        self.assertEqual(aux["missing_displacement_windows"], 0)
        self.assertTrue(all(w["meets_error_target"] for w in aux["displacement_windows"]))
        self.assertIn("displacement_temporal_uncertainty", self.report["unscored_outputs"])

    def test_outputs_are_exclusive(self):
        with self.assertRaises(FileExistsError):
            run(self.directory/"inputs", self.candidate, self.directory/"outputs")

    def test_wrong_physical_profile_unknown_field_and_mount_rejected(self):
        header = next(causal_messages(self.bundle[0]))
        for variant in ("physical", "truth", "mount"):
            bad = json.loads(json.dumps(header))
            if variant == "physical":
                bad["profile"]["profile_id"] = "unknown_physical"
            elif variant == "truth":
                bad["profile"]["truth"] = self.bundle[1]
            else:
                bad["profile"]["mounts"]["imu_origin_m"] = [.01, 0, 0]
            child = subprocess.run([str(self.candidate)], input=json.dumps(bad)+"\n{\"type\":\"stop\"}\n", capture_output=True, text=True, timeout=10)
            self.assertEqual(child.returncode, 2)

    def test_nonmonotonic_query_rejected(self):
        messages = list(causal_messages(self.bundle[0]))
        first = [messages[0], {"type": "query", "query_us": 1000000}, {"type": "query", "query_us": 1000000}, {"type": "stop"}]
        child = subprocess.run([str(self.candidate)], input="".join(json.dumps(m)+"\n" for m in first), capture_output=True, text=True, timeout=10)
        self.assertEqual(child.returncode, 2)

    def test_ambiguous_json_and_overflowing_time_rejected(self):
        header = next(causal_messages(self.bundle[0]))
        encoded = json.dumps(header)
        duplicate = encoded.replace('"epoch": 1', '"epoch": 2, "epoch": 1', 1)
        child = subprocess.run([str(self.candidate)], input=duplicate+"\n", capture_output=True, text=True, timeout=10)
        self.assertEqual(child.returncode, 2)
        self.assertIn("duplicate JSON member", child.stderr)
        header["profile"]["trial_start_us"] = 2**63-1
        child = subprocess.run([str(self.candidate)], input=json.dumps(header)+'\n{"type":"stop"}\n', capture_output=True, text=True, timeout=10)
        self.assertEqual(child.returncode, 2)

    def test_nested_profile_truth_and_boolean_sensor_value_rejected(self):
        messages = list(causal_messages(self.bundle[0]))
        bad = copy.deepcopy(messages[0])
        bad["profile"]["mounts"]["truth"] = [0, 0, .14]
        child = subprocess.run([str(self.candidate)], input=json.dumps(bad)+'\n{"type":"stop"}\n', capture_output=True, text=True, timeout=10)
        self.assertEqual(child.returncode, 2)
        first = copy.deepcopy(next(m for m in messages if m["type"] == "event"))
        first["event"]["values"][0] = True
        payload = json.dumps(messages[0])+"\n"+json.dumps(first)+'\n{"type":"stop"}\n'
        child = subprocess.run([str(self.candidate)], input=payload, capture_output=True, text=True, timeout=10)
        self.assertEqual(child.returncode, 2)

    def test_timeout_preserves_incomplete_record(self):
        slow = self.directory/"slow-candidate"
        slow.write_text("#!/usr/bin/env python3\nimport time\nprint('partial', flush=True)\ntime.sleep(30)\n")
        slow.chmod(0o700)
        with self.assertRaises(subprocess.TimeoutExpired):
            run(self.directory/"inputs", slow, self.directory/"timeout", timeout=.1)
        record = json.loads((self.directory/"timeout/run.json").read_text())
        self.assertTrue(record["incomplete"])
        self.assertFalse(record["control_authority"])
        self.assertTrue((self.directory/"timeout/candidate.jsonl").exists())

    def test_candidate_json_cannot_hide_nonfinite_or_duplicate_fields(self):
        for text in ('{"value":NaN}', '{"value":Infinity}', '{"value":1,"value":2}'):
            with self.assertRaises(ValueError):
                candidate_json(text)

    def negative_replay(self, inputs):
        messages = "".join(json.dumps(m)+"\n" for m in causal_messages(inputs))
        child = subprocess.run([str(self.candidate)], input=messages, text=True, capture_output=True, timeout=20)
        self.assertEqual(child.returncode, 0, child.stderr)
        return {r["estimate"]["query_us"]: r for r in map(json.loads, child.stdout.splitlines())}

    def test_dropped_flow_keeps_height_and_recovers_without_fake_exposure(self):
        inputs = copy.deepcopy(self.bundle[0])
        start = inputs["trial_start_us"]
        inputs["events"] = [e for e in inputs["events"] if not (e["kind"] == "flow" and start+2000000 <= e["acquired_end_us"] <= start+2180000)]
        out = self.negative_replay(inputs)
        self.assertEqual(out[start+2100000]["estimate"]["status"]["height"], "valid")
        self.assertEqual(out[start+2100000]["estimate"]["status"]["velocity"], "unavailable")
        self.assertEqual(out[start+2400000]["estimate"]["status"]["velocity"], "valid")
        self.assertEqual(out[start+2400000]["diagnostics"]["rejected_events"], 0)

    def test_mutated_identity_waits_for_distinct_fresh_recovery(self):
        inputs = copy.deepcopy(self.bundle[0])
        start = inputs["trial_start_us"]
        bad = copy.deepcopy(next(e for e in inputs["events"] if e["kind"] == "imu" and e["acquired_end_us"] == start+2000000))
        bad["delivered_us"] += 1
        bad["values"][6] += .5
        inputs["events"].append(bad)
        inputs["events"].sort(key=lambda e:(e["delivered_us"],e["acquired_end_us"],e["kind"],e["sequence"]))
        out = self.negative_replay(inputs)
        self.assertEqual(out[start+2050000]["estimate"]["status"]["height"], "unavailable")
        self.assertEqual(out[start+2280000]["auxiliary"]["tilt_status"], "valid")
        self.assertEqual(out[start+2280000]["estimate"]["status"]["height"], "unavailable")
        self.assertEqual(out[start+2400000]["estimate"]["status"]["velocity"], "valid")
        self.assertEqual(out[start+2400000]["diagnostics"]["rejected_events"], 1)


if __name__ == "__main__":
    # CTest supplies a built executable path, not a unittest test selector.
    candidate_arg = sys.argv[1:] or [str(ROOT/"hexapod-server/build-tests/replay_practical_probabilistic_filter")]
    DevelopmentTests.candidate = Path(candidate_arg[0])
    unittest.main(argv=[sys.argv[0]])
