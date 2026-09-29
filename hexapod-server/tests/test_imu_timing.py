"""Known-clock, host-only timing experiments. No sensor or control process."""
from dataclasses import replace
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "hexapod-common/python"), str(ROOT / "hexapod-server/tools"),
               str(ROOT / "hexapod-pi-bridge/tools")]
from imu_source import ImuSourceIdentity, ImuSourceKind, ImuSourceSample
from imu_shadow import ImuShadowEstimator
from imu_timing_campaign import PROFILES, Settings, SimulatedTimingSource, run_case


class TimingTests(unittest.TestCase):
    def sample(self, sequence=1, acquired=0, observed=0, gyro=(0., 0., 0.)):
        return ImuSourceSample(ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION,
            "timing-test", "0"*31+"1", 1), sequence, observed, observed-acquired, 200,
            (0., 0., 9.80665), gyro, acquired, "simulation_time")

    def test_no_acquisition_clock_can_be_fabricated_for_physical_or_recorded(self):
        sample = self.sample()
        for kind in (ImuSourceKind.PHYSICAL_UNQUALIFIED, ImuSourceKind.RECORDED):
            with self.assertRaises(ValueError): replace(sample, identity=replace(sample.identity, kind=kind))
            physical = replace(sample, identity=replace(sample.identity, kind=kind),
                               acquisition_time_ms=None, acquisition_clock=None)
            result = ImuShadowEstimator().observe_simulated(physical, 0)
            self.assertFalse(result["estimate_available"])
        with self.assertRaises(ValueError): replace(sample, acquisition_time_ms=1)
        with self.assertRaises(ValueError): replace(self.sample(observed=100), receipt_age_upper_ms=0)
        with self.assertRaises(ValueError): replace(sample, accel_mps2=[0., 0., 9.80665])

    def test_25hz_sample_is_held_with_original_sequence_timestamp_and_age(self):
        source = SimulatedTimingSource(Settings())
        first = source.poll(0, "stand")
        for now in range(5, 40, 5):
            held = source.poll(now, "stand")
            self.assertIs(held, first)
            self.assertEqual(held.acquisition_time_ms, 0)
            self.assertEqual(held.observed_monotonic_ms, 0)
            self.assertEqual(held.frame_sequence, 1)
        next_sample = source.poll(40, "stand")
        self.assertEqual(next_sample.frame_sequence, 2)
        self.assertEqual(next_sample.acquisition_time_ms, 40)

    def test_sampling_and_seeded_noise_are_independent_of_control_cadence(self):
        histories = []
        for hz in (120, 200, 240, 480):
            source = SimulatedTimingSource(Settings(control_hz=hz, gyro_noise_std_radps=0.01,
                                                    accel_noise_std_mps2=0.1, seed=41))
            history = {}
            for tick in range(hz+1):
                sample = source.poll(round(tick*1000/hz, 6), "stand")
                history[sample.frame_sequence] = (sample.acquisition_time_ms, sample.accel_mps2, sample.gyro_radps)
            histories.append(history)
        self.assertTrue(all(history == histories[0] for history in histories))
        self.assertEqual(len(histories[0]), 26)

    def test_delay_does_not_rejuvenate_and_expiry_has_no_estimate(self):
        source = SimulatedTimingSource(Settings(delay_ms=250))
        shadow = ImuShadowEstimator()
        for now in range(0, 1001, 5):
            sample = source.poll(now, "stand")
            result = shadow.observe_simulated(sample, now)
            self.assertFalse(result["estimate_available"])
            self.assertNotIn("quaternion_wxyz", result)
        self.assertGreaterEqual(sample.receipt_age_upper_ms, 250)

    def test_acquisition_dt_not_jittered_arrival_dt(self):
        shadow = ImuShadowEstimator()
        shadow.observe_simulated(self.sample(1, 0, 30, gyro=(0., 0., 1.)), 30)
        result = shadow.observe_simulated(self.sample(2, 40, 100, gyro=(0., 0., 1.)), 100)
        self.assertEqual(result["integration_clock"], "simulation_acquisition_time")
        self.assertEqual(result["integration_dt_ms"], 40)
        self.assertAlmostEqual(result["roll_pitch_yaw_rad"][2], 0.04)
        duplicate = shadow.observe_simulated(self.sample(2, 40, 110, gyro=(0., 0., 1.)), 110)
        self.assertEqual(duplicate["roll_pitch_yaw_rad"], result["roll_pitch_yaw_rad"])
        self.assertEqual(duplicate["receipt_age_upper_ms"], 70)

    def test_rewritten_or_regressing_acquisition_time_clears(self):
        for acquired in (39, 0):
            shadow = ImuShadowEstimator()
            shadow.observe_simulated(self.sample(1, 0, 0), 0)
            shadow.observe_simulated(self.sample(2, 40, 50), 50)
            # A repeated frame cannot rewrite its acquisition time.
            result = shadow.observe_simulated(self.sample(2, acquired, 60), 60)
            self.assertEqual(result["reason"], "cached_frame_rewritten")
            self.assertFalse(result["estimate_available"])
        shadow = ImuShadowEstimator()
        shadow.observe_simulated(self.sample(1, 40, 50), 50)
        result = shadow.observe_simulated(self.sample(2, 30, 60), 60)
        self.assertEqual(result["reason"], "acquisition_clock_regression")
        self.assertFalse(result["estimate_available"])
        repeated_regression = shadow.observe_simulated(self.sample(3, 35, 70), 70)
        self.assertEqual(repeated_regression["reason"], "acquisition_clock_regression")
        self.assertFalse(repeated_regression["estimate_available"])
        recovered = shadow.observe_simulated(self.sample(4, 60, 80), 80)
        self.assertTrue(recovered["estimate_available"])

    def test_dropout_expires_resets_and_recovers_without_old_heading(self):
        trace = []
        result = run_case("yaw_turn", Settings(**PROFILES["dropout"]), emit=trace.append)
        gap = [r for r in trace if 1200 <= r["simulation_time_ms"] < 1400]
        self.assertTrue(gap)
        self.assertTrue(all(not r["estimate"]["estimate_available"] for r in gap))
        self.assertTrue(all("quaternion_wxyz" not in r["estimate"] for r in gap))
        self.assertGreaterEqual(result["reset_count"], 1)
        self.assertEqual(result["stale_available_polls"], 0)
        self.assertGreaterEqual(result["relative_heading_segments"], 2)
        self.assertTrue(trace[-1]["estimate"]["estimate_available"])
        # A recent held orientation is not a current propagated attitude. Keep
        # the observed pre-expiry yaw miss visible, not just the reset success.
        self.assertFalse(result["accuracy_screen_passed"])
        self.assertGreater(result["max_current_relative_yaw_error_deg"], 3)

    def test_restart_flushes_queued_epoch_and_retires_previous_source(self):
        source = SimulatedTimingSource(Settings(delay_ms=80, restart_times_ms=(1500,)))
        for now in range(0, 1501, 5): sample = source.poll(now, "yaw_turn")
        self.assertIsNone(sample)
        self.assertGreater(source.counts["restart_queue_discarded"], 0)
        for now in range(1505, 1581, 5): sample = source.poll(now, "yaw_turn")
        self.assertEqual(sample.identity.epoch, 2)
        self.assertEqual(sample.acquisition_time_ms, 1500)
        result = run_case("yaw_turn", Settings(**PROFILES["restart"]))
        self.assertGreaterEqual(result["reset_count"], 1)
        self.assertEqual(result["stale_available_polls"], 0)

    def test_out_of_order_delay_is_discarded_and_queue_is_bounded(self):
        source = SimulatedTimingSource(Settings(delay_ms=100, jitter_ms=100, seed=3))
        last = 0
        for now in range(0, 3001, 5):
            sample = source.poll(now, "stand")
            if sample is not None:
                self.assertGreaterEqual(sample.frame_sequence, last)
                last = sample.frame_sequence
        self.assertGreater(source.counts["reordered_discarded"], 0)
        source = SimulatedTimingSource(Settings(delay_ms=5000, sample_hz=1000, queue_capacity=4))
        source.poll(0, "stand"); source.poll(1000, "stand")
        self.assertEqual(len(source.queue), 4)
        self.assertGreater(source.counts["queue_overflow"], 0)

    def test_known_bias_has_expected_relative_heading_error_without_gravity_yaw_fix(self):
        result = run_case("stand", Settings(gyro_bias_radps=(0., 0., 0.01)))
        self.assertAlmostEqual(result["max_current_relative_yaw_error_deg"], math.degrees(0.06), places=8)
        self.assertLess(result["max_current_tilt_error_deg"], 1e-5)

    def test_noise_trace_is_repeatable_but_different_seed_changes_values(self):
        traces = []
        for seed in (9, 9, 10):
            trace = []
            run_case("stand", Settings(seed=seed, gyro_noise_std_radps=0.005, accel_noise_std_mps2=0.05),
                     duration_s=1, emit=trace.append)
            traces.append(trace)
        self.assertEqual(traces[0], traces[1])
        self.assertNotEqual(traces[0], traces[2])

    def test_nominal_attitude_cases_pass_at_all_control_cadences(self):
        for hz in (120, 200, 240, 480):
            for profile in ("baseline", "delay", "jitter", "restart"):
                for case in ("stand", "static_tilt", "tilt_rotation", "yaw_turn"):
                    with self.subTest(hz=hz, profile=profile, case=case):
                        result = run_case(case, Settings(control_hz=hz, **PROFILES[profile]))
                        self.assertTrue(result["accuracy_screen_passed"], result)

    def test_moderate_horizontal_acceleration_exposes_false_tilt_without_loosening_screen(self):
        result = run_case("acceleration_stop", Settings())
        self.assertFalse(result["accuracy_screen_passed"])
        self.assertGreater(result["max_current_tilt_error_deg"], 8)
        self.assertLess(result["last_second_tilt_error_deg"], 0.5)
        self.assertTrue(result["evaluation_checks"]["no_stale_estimates"])

    def test_invalid_settings_and_clock_rejected(self):
        for options in ({"sample_hz": 0}, {"control_hz": math.inf}, {"delay_ms": -1},
                        {"seed": -1}, {"queue_capacity": 0}, {"gyro_bias_radps": (0, 0)},
                        {"gyro_noise_std_radps": math.nan}, {"restart_times_ms": (100, 100)}):
            with self.assertRaises(ValueError): Settings(**options)
        source = SimulatedTimingSource(Settings())
        source.poll(100, "stand")
        with self.assertRaises(ValueError): source.poll(99, "stand")

    def test_cli_private_no_overwrite_outputs_and_opt_in_accuracy_failure(self):
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder)/"summary.jsonl"
            trace = Path(folder)/"trace.jsonl"
            command = [sys.executable, str(ROOT/"hexapod-server/tools/imu_timing_campaign.py"),
                       "--case", "stand", "--duration-s", "1", "--require-accuracy", "--output", str(output), "--trace-output", str(trace)]
            result = subprocess.run(command, capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)
            summary = json.loads(output.read_text())
            self.assertTrue(summary["accuracy_screen_passed"])
            self.assertFalse(summary["qualified_for_control"])
            self.assertEqual(summary["analytic_reference_version"], 1)
            self.assertIn("tree_revision", summary)
            self.assertEqual(len(summary["source_sha256"]), 5)
            self.assertTrue(all(len(checksum) == 64 for checksum in summary["source_sha256"].values()))
            self.assertEqual(output.stat().st_mode & 0o777, 0o600)
            self.assertEqual(trace.stat().st_mode & 0o777, 0o600)
            content = output.read_bytes()
            self.assertEqual(subprocess.run(command, capture_output=True, timeout=10).returncode, 2)
            self.assertEqual(output.read_bytes(), content)
            failed = subprocess.run([*command[:2], "--case", "acceleration_stop", "--require-accuracy"],
                                    capture_output=True, text=True, timeout=10)
            self.assertEqual(failed.returncode, 1)
            self.assertFalse(json.loads(failed.stdout)["accuracy_screen_passed"])


if __name__ == "__main__": unittest.main()
