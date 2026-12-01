import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"hexapod-server/tools"))
from compare_practical_probabilistic_reference import compare
from generate_practical_probabilistic_trial import make_trial, write_trial
from check_practical_probabilistic_trial import causal_messages


class ComparisonTests(unittest.TestCase):
    def test_same_input_comparison_keeps_exposure_and_current_separate(self):
        with tempfile.TemporaryDirectory() as path:
            path = Path(path)
            write_trial(path/"trial", make_trial("changing_velocity", "nominal", 20261110))
            report = compare(path/"trial", self.candidate, self.projector, path/"comparison")
            current = report["current_prediction"][0]
            self.assertLess(current["velocity"]["rmse"], .03)
            old = report["exposure_projector"]
            self.assertGreater(old["unique_exposures"], 490)
            self.assertLess(old["native_exposure_fit_velocity_error_mps"]["rmse"], .03)
            self.assertLessEqual(old["retained_peak"], 256)
            self.assertEqual(old["missing_queries"], 0)
            self.assertFalse(report["software_qualified"])
            wrong = report["wrong_time_diagnostic_only"]
            self.assertFalse(wrong["counts_as_current_estimate"])
            self.assertGreater(wrong["true_exposure_mean_vs_query_velocity_mps"]["rmse"], .001)
            with self.assertRaises(FileExistsError):
                compare(path/"trial", self.candidate, self.projector, path/"comparison")

    def replay_projector(self, inputs):
        payload = "".join(json.dumps(m)+"\n" for m in causal_messages(inputs))
        child = subprocess.run([str(self.projector)], input=payload, text=True, capture_output=True, timeout=20)
        self.assertEqual(child.returncode, 0, child.stderr)
        return list(map(json.loads, child.stdout.splitlines()))

    def test_noiseless_stationary_projection_and_native_timestamp(self):
        inputs = make_trial("stationary", "nominal", 8, noiseless=True)[0]
        rows = self.replay_projector(inputs)
        observed = [row["observation"] for row in rows if row["query_us"] > 3000000]
        for obs in observed:
            self.assertTrue(obs["valid"])
            self.assertAlmostEqual(obs["mean_h_vx_vy"][0], .14, places=12)
            self.assertAlmostEqual(obs["mean_h_vx_vy"][1], 0, places=12)
            self.assertAlmostEqual(obs["mean_h_vx_vy"][2], 0, places=12)
            self.assertEqual(obs["time_us"], obs["end_us"]-10000)
            self.assertLessEqual(obs["oldest_context_us"], obs["end_us"])

    def test_projector_never_borrows_undelivered_context(self):
        inputs = make_trial("stationary", "nominal", 9, noiseless=True)[0]
        inputs = copy.deepcopy(inputs)
        # Deliver the first context after three complete flow exposures.
        for event in inputs["events"]:
            if event["kind"] == "imu" and event["acquired_end_us"] < 1070000:
                event["delivered_us"] = 1080000
        inputs["events"].sort(key=lambda e:(e["delivered_us"], e["acquired_end_us"], e["kind"], e["sequence"]))
        rows = self.replay_projector(inputs)
        self.assertTrue(all(row["observation"] is None for row in rows if row["query_us"] < 1070000))
        self.assertTrue(any(row["observation"] is not None for row in rows if row["query_us"] > 1100000))


if __name__ == "__main__":
    ComparisonTests.candidate = Path(sys.argv[1])
    ComparisonTests.projector = Path(sys.argv[2])
    unittest.main(argv=[sys.argv[0]])
