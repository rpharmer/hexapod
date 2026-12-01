import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from analyze_servo_power_capture import analyze, phase_statistics, read_capture


def sample(t, current, voltage=5, phase="start"):
    return {"elapsed_s": t, "current_a": current, "voltage_v": voltage, "phase": phase}


class PowerAnalysisTests(unittest.TestCase):
    def test_neutral_stages_retained_and_not_pooled(self):
        from analyze_servo_power_capture import NEUTRAL_ORDER
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "neutral.json"
            capture = {"status": "bench_neutral_completed_not_load_qualified",
                       "joint_indices": list(NEUTRAL_ORDER[:2]),
                       "enabled_channels_during_trial": 2, "sample_history": []}
            for stage in (0, 1, 2):
                for tick in range(2):
                    capture["sample_history"].append({
                        **sample(stage + tick * .1, .1 * (stage + 1),
                                 phase="neutral_stage" if stage else "neutral_baseline"),
                        "stage": stage, "joint_indices": list(NEUTRAL_ORDER[:stage]),
                        "commanded_angle_rad": 0})
            path.write_text(json.dumps(capture))
            report = analyze([path])
            phases = report["trials"][0]["phases"]
            self.assertEqual(phases["neutral_stage_01"]["peak_current_a"], .2)
            self.assertAlmostEqual(phases["neutral_stage_02"]["peak_current_a"], .3)
            single = Path(directory) / "single.json"
            single.write_text(json.dumps({"status": "bench_hold_completed_not_motion_qualified",
                "sample_history": [sample(0, .1)], "joint_index": 5}))
            with self.assertRaisesRegex(ValueError, "do not pool"):
                analyze([path, single])
            capture["sample_history"][-1]["joint_indices"] = [0, 1]
            path.write_text(json.dumps(capture))
            with self.assertRaisesRegex(ValueError, "invalid neutral"):
                analyze([path])

    def test_pair_identity_is_retained_and_incompatible_trials_are_not_pooled(self):
        with tempfile.TemporaryDirectory() as directory:
            pair = Path(directory) / "pair.json"
            single = Path(directory) / "single.json"
            def capture(indices):
                return {"status": "bench_trial_completed_not_motion_qualified",
                        "joint_indices": indices, "enabled_channels_during_trial": len(indices),
                        "shutdown_confirmed": True,
                        "sample_history": [sample(0, .1), sample(.2, .1)]}
            pair.write_text(json.dumps(capture([2, 5])))
            single.write_text(json.dumps(capture([2])))
            report = analyze([pair])
            self.assertEqual(report["trials"][0]["joint_indices"], [2, 5])
            self.assertEqual(report["trials"][0]["enabled_channels_during_trial"], 2)
            self.assertEqual(report["qualification"], "not_qualified_for_simultaneous_enable")
            for ids in ([2], [3, 5]):
                single.write_text(json.dumps(capture(ids)))
                with self.assertRaisesRegex(ValueError, "do not pool"):
                    analyze([pair, single])
            pair.write_text(json.dumps(capture([5, 2])))
            with self.assertRaisesRegex(ValueError, "canonical"):
                analyze([pair])

    def test_powered_baseline_and_motor_enable_are_not_combined(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "phases.json"
            path.write_text(json.dumps({"status": "bench_trial_completed_not_motion_qualified",
                "sample_history": [sample(0, 0.05, phase="rail_startup_pwm_off"),
                    sample(0.01, 0.05, phase="powered_pwm_off"),
                    sample(0.1, 0.06, phase="powered_pwm_off"),
                    sample(0.11, 1.5, phase="motor_enable"),
                    sample(0.3, 0.08, phase="motor_enable")]}))
            result = analyze([path])
            phases = result["trials"][0]["phases"]
            self.assertNotIn("cold_start_and_centering", phases)
            self.assertEqual(phases["powered_pwm_off"]["peak_current_a"], 0.06)
            self.assertEqual(phases["motor_enable"]["peak_current_a"], 1.5)

    def test_irregular_samples_use_time_weighted_current_and_energy(self):
        result = phase_statistics([sample(0, 0), sample(1, 2, 4), sample(3, 0)])
        self.assertAlmostEqual(result["mean_current_a"], 1)
        self.assertAlmostEqual(result["rms_current_a"], math.sqrt(2))
        self.assertAlmostEqual(result["estimated_electrical_energy_j"], 12)
        self.assertAlmostEqual(result["estimated_i_squared_time_a2s"], 6)
        self.assertAlmostEqual(result["tail_mean_current_a"], 0.05)
        self.assertEqual(result["max_sample_gap_s"], 2)

    def test_settling_requires_observed_tail_after_final_peak(self):
        result = phase_statistics([sample(0, 0.1), sample(0.1, 1.5),
                                   sample(0.2, 0.1), sample(0.4, 0.1)])
        self.assertEqual(result["settled_at_elapsed_s"], 0.2)
        censored = phase_statistics([sample(0, 0.1), sample(0.1, 1.5)])
        self.assertIsNone(censored["settled_at_elapsed_s"])

    def test_warm_phases_and_censored_trials_remain_separate(self):
        with tempfile.TemporaryDirectory() as directory:
            paths = []
            for name, status, history in (
                ("complete", "bench_trial_completed_not_motion_qualified",
                 [sample(0, 0.1), sample(0.1, 1.5), sample(0.4, 0.1),
                  sample(0.5, 0.2, phase="small_move"),
                  sample(0.7, 0.1, phase="small_move")]),
                ("stopped", "bench_trial_stopped", [sample(0, 0.1), sample(0.1, 3.0)])):
                path = Path(directory) / f"{name}.json"
                path.write_text(json.dumps({"schema_version": 1, "capture": {
                    "status": status, "sample_history": history, "shutdown_confirmed": True}}))
                paths.append(path)
            result = analyze(paths)
            summary = result["phase_summary"]["cold_start_and_centering"]
            self.assertEqual(summary["censored_trials"], 1)
            self.assertEqual(summary["completed_trials"], 1)
            self.assertEqual(summary["completed_peak_max_a"], 1.5)
            self.assertEqual(result["trials"][0]["phases"]["small_move"]["peak_current_a"], 0.2)
            self.assertEqual(result["qualification"], "not_qualified_for_simultaneous_enable")

    def test_matched_baseline_subtraction_does_not_scale_entire_rail_idle(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.json"
            path.write_text(json.dumps({"schema_version": 1, "capture": {
                "status": "bench_hold_completed_not_motion_qualified",
                "sample_history": [sample(0, 0.08), sample(0.2, 0.08)]}}))
            baseline = Path(directory) / "baseline.json"
            baseline.write_text(json.dumps({"schema_version": 1, "relay_only": {
                "status": "relay_only_observation_stopped", "sample_history": [
                    {"elapsed_s": 0, "rail_voltage_v": 0.06, "rail_current_a": 0},
                    {"elapsed_s": 0.02, "rail_voltage_v": 5.2, "rail_current_a": 0.06},
                    {"elapsed_s": 0.2, "rail_voltage_v": 5.2, "rail_current_a": 0.06}]}}))
            result = analyze([path], baseline)
            phase = result["trials"][0]["phases"]["cold_start_and_centering"]
            self.assertAlmostEqual(phase["mean_above_baseline_a"], 0.02)
            self.assertEqual(result["baseline"]["status"], "relay_only_observation_stopped")

    def test_invalid_json_samples_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "invalid.json"
            for history in ([sample(0, 0.1), sample(0, 0.2)],
                            [sample(0, float("nan"))],
                            [sample(True, 0.1)],
                            [sample(0, 0.1, phase="unknown")]):
                path.write_text(json.dumps({"status": "bench_trial_stopped",
                                            "sample_history": history}))
                with self.assertRaises(ValueError):
                    read_capture(path)
            path.write_text('{"status":"bench_trial_stopped","status":"duplicate"}')
            with self.assertRaisesRegex(ValueError, "duplicate"):
                read_capture(path)

    def test_pre_capture_stop_is_retained_without_inventing_statistics(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "handshake_stop.json"
            path.write_text(json.dumps({"status": "bench_trial_stopped", "sample_history": [],
                                        "shutdown_confirmed": False}))
            result = analyze([path])
            self.assertTrue(result["trials"][0]["censored"])
            self.assertTrue(result["trials"][0]["no_observed_samples"])
            self.assertEqual(result["trials"][0]["phases"], {})
            self.assertEqual(result["phase_summary"], {})


if __name__ == "__main__":
    unittest.main()
