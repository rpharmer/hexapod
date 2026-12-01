import copy
import importlib.util
import json
import pathlib
import subprocess
import sys
import tempfile
import unittest

TOOLS = pathlib.Path(__file__).resolve().parents[1]/"tools"
sys.path.insert(0, str(TOOLS))
SPEC = importlib.util.spec_from_file_location("native_continuous_scorer", TOOLS/"score_native_continuous_development.py")
MOD = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MOD)
BINARY = sys.argv.pop(1) if len(sys.argv) > 1 else None


def records(cycles=20):
    out = [{"type": "header", "schema_version": 1, "scope": "independent_generator_development", "seed": 1, "regime": 0, "cycles": cycles, "simultaneous": False, "qualification_trials": 0, "control_authority": False}]
    for seq in range(1, cycles+1):
        now = 995000+seq*10000
        flow = seq % 2 == 0
        out.append({"type": "query", "sequence": seq, "time_us": now, "height": [.173, .175], "height_truth": [.174, .174], "height_time_us": [now-7000, now-5000],
                    "vertical": [[.173, .175], [-.01, .01]], "vertical_truth": [.174, 0], "vertical_status": 0, "flow_query": flow,
                    "flow": [[.05, .07], [-.01, .01]] if flow else None, "flow_truth": [.06, 0] if flow else None,
                    "flow_sequence": seq if flow else None, "flow_actual_end_us": now-6000 if flow else None, "flow_exposure_us": [now-27000, now-5000] if flow else None,
                    "flow_status": 0 if flow else 1, "oldest_fast_us": now-27000, "oldest_range_us": now-7000,
                    "vertical_time_us": now, "vertical_raw_us": now-1000, "vertical_attitude_us": now-1000, "vertical_range_us": now-7000,
                    "proof_counts": [20, 3], "replay_boundaries": 21, "processing_ns": 1000})
    out.append({"type": "complete", "queries": cycles, "events": 3*cycles+cycles//2+cycles//10+1, "qualification_trials": 0, "control_authority": False})
    return out


class Scorer(unittest.TestCase):
    def test_hand_calculation_and_no_admission(self):
        result = MOD.score(records())
        self.assertTrue(result["development_pass"])
        self.assertAlmostEqual(result["errors_upper_bound"]["current_height"]["rms"], .001)
        self.assertAlmostEqual(result["errors_upper_bound"]["planar_velocity"]["rms"], .01*2**.5)
        for key in ("conditional_software_set_qualified", "native_qualified", "uncertainty_qualified", "control_authority"):
            self.assertIs(result[key], False)
        self.assertEqual(result["qualification_trials"], 0)

    def test_incomplete_and_duplicated_queries_rejected(self):
        values = records()
        for changed in (values[:-1], values[:5]+values[6:], values+[values[-1]]):
            with self.assertRaises(ValueError):
                MOD.score(changed)
        values[2] = copy.deepcopy(values[1])
        with self.assertRaises(ValueError):
            MOD.score(values)

    def test_invalid_values_times_frames_and_authority(self):
        for key, value in (("time_us", 1), ("vertical_time_us", 1), ("vertical_raw_us", 1), ("flow_sequence", 1), ("flow_actual_end_us", 1),
                           ("flow_exposure_us", [1, 2]), ("height", [float("nan"), 1]), ("height", [2, 1]), ("proof_counts", [33, 1]), ("processing_ns", True)):
            values = records(); values[2][key] = value
            with self.assertRaises(ValueError, msg=key):
                MOD.score(values)
        for key, value in (("control_authority", True), ("qualification_trials", 1), ("scope", "qualification"), ("unexpected_field", 1)):
            values = records(); values[0][key] = value
            with self.assertRaises(ValueError):
                MOD.score(values)

    def test_outside_and_unavailable_are_not_covered(self):
        values = records(); values[2]["flow_truth"][0] = .2
        result = MOD.score(values)
        self.assertEqual(result["truth_outside"]["flow"], 1)
        self.assertFalse(result["development_pass"])
        values = records()
        for row in values[1:-1]:
            row["vertical"] = None; row["vertical_status"] = 3
        result = MOD.score(values)
        self.assertFalse(result["gates"]["availability"])
        self.assertFalse(result["gates"]["height_usefulness"])
        self.assertIsNone(result["errors_upper_bound"]["current_height"]["rms"])

    def test_cli_exclusive_evidence_and_unsafe_inputs(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = pathlib.Path(temporary); source = directory/"input.jsonl"; report = directory/"score.json"
            source.write_text("\n".join(json.dumps(r) for r in records())+"\n")
            command = [sys.executable, str(TOOLS/"score_native_continuous_development.py"), str(source), "--report", str(report)]
            self.assertEqual(subprocess.run(command, capture_output=True, timeout=5).returncode, 0)
            first = report.read_bytes()
            self.assertNotEqual(subprocess.run(command, capture_output=True, timeout=5).returncode, 0)
            self.assertEqual(first, report.read_bytes())
            link = directory/"link"; link.symlink_to(source)
            for unsafe in (link, pathlib.Path("/dev/null")):
                with self.assertRaises(ValueError):
                    MOD.regular_bytes(str(unsafe))

    def test_numeric_overflow_and_false_ready_rejected(self):
        for key, value in (("vertical", None), ("flow", None), ("height", [-1e308, 1e308])):
            values = records(); values[2][key] = value
            with self.assertRaises(ValueError):
                MOD.score(values)

    @unittest.skipUnless(BINARY, "requires explicitly built software-only generator")
    def test_staggered_arrivals_keep_bounds_and_availability(self):
        for regime in range(4):
            run = subprocess.run([BINARY, "--development", "--seed", "101", "--regime", str(regime), "--cycles", "60"], capture_output=True, text=True, timeout=30)
            self.assertEqual(run.returncode, 0, run.stderr)
            result = MOD.score([json.loads(line) for line in run.stdout.splitlines()])
            self.assertTrue(result["gates"]["containment"], result)
            self.assertTrue(result["gates"]["availability"], result)

    @unittest.skipUnless(BINARY, "requires explicitly built software-only generator")
    def test_runner_is_development_only_and_never_overwrites(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary); output = root/"campaign"
            command = [sys.executable, str(TOOLS/"run_native_continuous_development.py"), "--binary", BINARY, "--output-dir", str(output), "--seed", "101", "--cycles", "20"]
            subprocess.run(command, capture_output=True, text=True, timeout=30)
            summary = json.loads((output/"summary.json").read_text())
            self.assertTrue(summary["complete"])
            self.assertEqual(len(summary["results"]), 4)
            self.assertEqual(summary["qualification_trials"], 0)
            self.assertIs(summary["control_authority"], False)
            first = (output/"manifest.json").read_bytes()
            self.assertNotEqual(subprocess.run(command, capture_output=True, timeout=10).returncode, 0)
            self.assertEqual(first, (output/"manifest.json").read_bytes())

    @unittest.skipUnless(BINARY, "requires explicitly built software-only generator")
    def test_wider_height_regression_1801(self):
        for regime in (1, 3):
            run = subprocess.run([BINARY, "--development", "--seed", "1801", "--regime", str(regime), "--cycles", "600"], capture_output=True, text=True, timeout=60)
            self.assertEqual(run.returncode, 0, run.stderr)
            result = MOD.score([json.loads(line) for line in run.stdout.splitlines()])
            self.assertTrue(result["development_pass"], result)

    @unittest.skipUnless(BINARY, "requires built forward generator")
    def test_full_trace_rejects_source_clock_frame_and_missing_input(self):
        run = subprocess.run([BINARY, "--development", "--expanded", "--seed", "101", "--regime", "0", "--cycles", "20"], capture_output=True, text=True, timeout=30)
        self.assertEqual(run.returncode, 0, run.stderr)
        values = [json.loads(line) for line in run.stdout.splitlines()]
        report = MOD.score(values)
        self.assertTrue(report["input_trace_verified"])
        self.assertEqual(report["input_count"], 2*20+10+3)
        input_index = next(i for i, r in enumerate(values) if r["type"] == "input")
        for index, field, value in ((0, "schema_version", 2.0), (0, "output_frame", "current_world"), (0, "source_epoch", 9),
                                    (input_index, "clock_domain", "ff"*16), (input_index, "stream", "ff"*16),
                                    (input_index, "actual_end_us", 1), (input_index, "arrival_us", 1)):
            bad = copy.deepcopy(values); bad[index][field] = value
            with self.assertRaises(ValueError, msg=field):
                MOD.score(bad)
        with self.assertRaises(ValueError):
            MOD.score(values[:input_index]+values[input_index+1:])
        bad = copy.deepcopy(values)
        query = next(r for r in bad if r["type"] == "query")
        query["source_keys"]["vertical"] = [999, 999, 999]
        with self.assertRaises(ValueError):
            MOD.score(bad)


if __name__ == "__main__":
    unittest.main()
