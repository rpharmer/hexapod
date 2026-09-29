#!/usr/bin/env python3
"""Host-only regressions; no device access, control or covariance qualification."""
from dataclasses import replace
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/"hexapod-server/tools"), str(ROOT/"hexapod-common/python"),
               str(ROOT/"hexapod-pi-bridge/tools")]
from imu_motion_shadow import MotionSettings, SimulatedMotionEvidence, VelocityMotionFixture
from imu_noise_shadow import DifferentiatedMotionEvidence, NoiseAwareShadowEstimator, NoiseSettings, SampledVelocityMatcher
from imu_source import ImuSourceIdentity, ImuSourceKind, ImuSourceSample
from imu_timing_campaign import Settings, SimulatedTimingSource, run_case
from imu_shadow import GRAVITY, rotate


class NoiseShadowTests(unittest.TestCase):
    def test_wait_for_delivered_endpoints_and_do_not_rejuvenate_age(self):
        timing = Settings()
        source = SimulatedTimingSource(timing)
        matcher = SampledVelocityMatcher("smooth_acceleration", NoiseSettings(), timing)
        for now in range(0, 120, 5):
            sample, motion = matcher.poll(source.poll(now, "smooth_acceleration"), now)
            self.assertIsNone(sample)
        sample, motion = matcher.poll(source.poll(120, "smooth_acceleration"), 120)
        self.assertEqual(sample.acquisition_time_ms, 40)
        self.assertEqual(sample.observed_monotonic_ms, 40)
        self.assertEqual(sample.receipt_age_upper_ms, 0)
        self.assertEqual(motion.endpoint_times_ms, (0, 80))
        self.assertTrue(sample.recent(120))
        old, old_motion = matcher.poll(source.poll(125, "smooth_acceleration"), 125)
        self.assertIs(old, sample)
        self.assertIs(old_motion, motion)
        self.assertFalse(sample.recent(240))

    def test_evidence_has_no_truth_or_imu_value_access(self):
        timing = Settings()
        source = SimulatedTimingSource(timing)
        sample = source.poll(40, "smooth_acceleration")
        altered = replace(sample, accel_mps2=(2., 3., 4.), gyro_radps=(1., 2., 3.))
        values = []
        for input_sample in (sample, altered):
            matcher = SampledVelocityMatcher("smooth_acceleration", NoiseSettings(), timing)
            with patch("imu_timing_campaign.reference", side_effect=AssertionError("truth leaked")), \
                 patch.object(VelocityMotionFixture, "evidence", side_effect=AssertionError("analytic derivative leaked")):
                _, evidence = matcher.poll(input_sample, 120)
            values.append(evidence)
        self.assertEqual(values[0], values[1])

    def test_derivative_values_are_cadence_independent_even_with_jitter(self):
        records = []
        for hz in (120, 200, 240, 480):
            timing = Settings(control_hz=hz, seed=41)
            source = SimulatedTimingSource(timing)
            matcher = SampledVelocityMatcher("smooth_acceleration", NoiseSettings(velocity_jitter_ms=25), timing)
            observed = {}
            for tick in range(2*hz+1):
                now = round(tick*1000/hz, 6)
                _, motion = matcher.poll(source.poll(now, "smooth_acceleration"), now)
                if motion: observed[motion.aligned.frame_sequence] = motion
            records.append(observed)
        common = set.intersection(*(set(v) for v in records))
        self.assertGreater(len(common), 35)
        for key in common: self.assertTrue(all(record[key] == records[0][key] for record in records))

    def test_smoothed_noise_does_not_repeat_projection_regression(self):
        settings = Settings(seed=9, accel_noise_std_mps2=.05, gyro_noise_std_radps=.001)
        base = run_case("stand", settings)
        projection = run_case("stand", settings, estimator="motion-aware", motion_evidence="fixture-velocity")
        smooth = run_case("stand", settings, estimator="noise-aware", motion_evidence="sampled-velocity")
        self.assertFalse(projection["accuracy_screen_passed"])
        self.assertTrue(smooth["accuracy_screen_passed"])
        self.assertLess(smooth["max_current_tilt_error_deg"], projection["max_current_tilt_error_deg"]*.6)
        self.assertLess(smooth["max_current_tilt_error_deg"], .5)
        self.assertLess(base["max_current_tilt_error_deg"], .5)
        self.assertGreater(smooth["availability_fraction"], .45)
        self.assertLess(smooth["availability_fraction"], .55)  # Do not hide latency.

    def test_step_acceleration_assumption_failure_remains_red(self):
        smooth = run_case("acceleration_stop", Settings(seed=9, accel_noise_std_mps2=.05),
            estimator="noise-aware", motion_evidence="sampled-velocity")
        self.assertLess(smooth["max_current_tilt_error_deg"], 1)
        self.assertGreater(smooth["auxiliary_radius_violations"], 0)
        self.assertFalse(smooth["accuracy_screen_passed"])

    def test_smooth_acceleration_delay_noise_and_timestamp_uncertainty(self):
        for offset in (-10, 0, 10):
            trace = []
            result = run_case("smooth_acceleration", Settings(seed=9, delay_ms=30, jitter_ms=20,
                accel_noise_std_mps2=.05, gyro_noise_std_radps=.001), estimator="noise-aware",
                motion_evidence="sampled-velocity", noise_settings=NoiseSettings(
                    velocity_delay_ms=10, velocity_jitter_ms=10, velocity_timestamp_offset_ms=offset, timestamp_uncertainty_ms=abs(offset)), emit=trace.append)
            self.assertTrue(result["accuracy_screen_passed"], result)
            self.assertEqual(result["auxiliary_radius_violations"], 0)
            self.assertGreater(result["available_polls"], 0)
            for row in trace:
                evidence = row["estimate"]["velocity_evidence"]
                if evidence:
                    self.assertLessEqual(evidence["endpoint_times_ms"][1], row["simulation_time_ms"])
                self.assertFalse(row["estimate"]["qualified_for_control"])

    def test_missing_delayed_velocity_is_not_stationary(self):
        result = run_case("smooth_acceleration", Settings(), estimator="noise-aware",
            motion_evidence="sampled-velocity", noise_settings=NoiseSettings(velocity_delay_ms=500))
        self.assertEqual(result["available_polls"], 0)
        self.assertFalse(result["accuracy_screen_passed"])
        self.assertGreater(result["velocity_source_counts"]["pending_expired"], 0)
        clock_limited = run_case("smooth_acceleration", Settings(), estimator="noise-aware",
            motion_evidence="sampled-velocity", noise_settings=NoiseSettings(
                velocity_timestamp_offset_ms=-10, timestamp_uncertainty_ms=10))
        self.assertEqual(clock_limited["available_polls"], 0)  # No horizon widening.
        self.assertFalse(clock_limited["accuracy_screen_passed"])

    def test_underreported_noise_remains_a_failure(self):
        result = run_case("smooth_acceleration", Settings(seed=9), estimator="noise-aware",
            motion_evidence="sampled-velocity", noise_settings=NoiseSettings(velocity_noise_std_mps=.05,
                velocity_noise_assumed_mps=0, motion_jerk_bound_mps3=0))
        self.assertGreater(result["auxiliary_radius_violations"], 0)
        self.assertFalse(result["accuracy_screen_passed"])

    def test_false_auxiliary_startup_and_gyro_bias_are_not_solved(self):
        identity = ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION, "test", "0"*31+"1", 1)
        sample = ImuSourceSample(identity, 1, 100, 0, 200, (0., 0., GRAVITY), (0., 0., 0.),
            acquisition_time_ms=100, acquisition_clock="simulation_time")
        angle = .2
        wrong_up = (math.sin(angle)*GRAVITY, 0., math.cos(angle)*GRAVITY)
        acceleration = tuple(f-g for f, g in zip(sample.accel_mps2, wrong_up))
        aligned = SimulatedMotionEvidence(identity, 1, 100, acceleration, 0)
        evidence = DifferentiatedMotionEvidence(aligned, (60., 140.), (1, 3), 0, 0)
        shadow = NoiseAwareShadowEstimator(NoiseSettings(accel_noise_assumed_mps2=0, gyro_noise_assumed_radps=0),
            MotionSettings(accel_error_bound_mps2=0, gyro_error_bound_radps=0))
        result = shadow.observe_simulated(sample, 140, evidence)
        q = result["acquisition_quaternion_wxyz"]
        up = rotate((q[0], -q[1], -q[2], -q[3]), (0, 0, 1))
        self.assertAlmostEqual(math.acos(up[2]), angle)
        self.assertGreater(angle, result["current_tilt_error_bound_rad"])
        self.assertFalse(result["uncertainty_qualified"])
        biased = run_case("stand", Settings(gyro_bias_radps=(0., 0., .01)), estimator="noise-aware", motion_evidence="sampled-velocity")
        self.assertGreater(biased["max_current_relative_yaw_error_deg"], 3)
        self.assertFalse(biased["accuracy_screen_passed"])

    def test_rewrite_regression_and_physical_input_rejected(self):
        source = SimulatedTimingSource(Settings())
        sample = source.poll(40, "stand")
        matcher = SampledVelocityMatcher("stand", NoiseSettings(), Settings())
        matcher.poll(sample, 120)
        with self.assertRaises(ValueError):
            matcher.poll(replace(sample, identity=replace(sample.identity, stream_id="0"*31+"2")), 125)
        with self.assertRaisesRegex(ValueError, "rewritten"):
            matcher.poll(replace(sample, accel_mps2=(1., 2., 3.)), 130)
        with self.assertRaisesRegex(ValueError, "sequence regressed"):
            matcher.poll(replace(sample, frame_sequence=1), 135)
        with self.assertRaisesRegex(ValueError, "acquisition time regressed"):
            matcher.poll(replace(sample, frame_sequence=3, acquisition_time_ms=30,
                                 observed_monotonic_ms=50, receipt_age_upper_ms=20), 140)
        with self.assertRaises(ValueError): NoiseAwareShadowEstimator().observe({}, 0)
        physical_identity = ImuSourceIdentity(ImuSourceKind.PHYSICAL_UNQUALIFIED, "test", "0"*31+"1", 1)
        physical = ImuSourceSample(physical_identity, 1, 0, 0, 200, (0., 0., GRAVITY), (0., 0., 0.))
        with self.assertRaises(ValueError): SampledVelocityMatcher("stand", NoiseSettings(), Settings()).poll(physical, 0)
        with self.assertRaises(ValueError):
            SampledVelocityMatcher("stand", NoiseSettings(), Settings()).poll(
                replace(sample, identity=replace(sample.identity, epoch=2)), 40)
        with self.assertRaises(ValueError):
            SampledVelocityMatcher("stand", NoiseSettings(), Settings()).poll(sample, 35)

    def test_restart_dropout_and_prediction_keep_source_safety(self):
        result = run_case("yaw_turn", Settings(restart_times_ms=(1500,), delay_ms=80,
            drop_windows_ms=((2500, 2900),)), estimator="noise-aware", motion_evidence="sampled-velocity")
        self.assertEqual(result["stale_available_polls"], 0)
        self.assertEqual(result["velocity_source_counts"]["restarts"], 1)
        self.assertGreater(result["unavailable_polls"], 0)
        self.assertLess(result["relative_heading_segments"], 5)

    def test_settings_and_explicit_cli_boundaries(self):
        for values in ({"velocity_hz": 0}, {"fusion_tau_s": math.nan}, {"velocity_noise_assumed_mps": -1},
                       {"timestamp_uncertainty_ms": True}, {"derivative_window_ms": 201}):
            with self.assertRaises(ValueError): NoiseSettings(**values)
        command = [sys.executable, str(ROOT/"hexapod-server/tools/imu_timing_campaign.py")]
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder)/"summary.jsonl"
            args = ["--estimator", "noise-aware", "--motion-evidence", "sampled-velocity", "--case", "stand",
                    "--duration-s", "1", "--output", str(output)]
            completed = subprocess.run(command+args, capture_output=True, text=True)
            self.assertEqual(completed.returncode, 0, completed.stderr)
            summary = json.loads(output.read_text())
            self.assertEqual(summary["motion_evidence"], "sampled-velocity")
            self.assertEqual(output.stat().st_mode & 0o777, 0o600)
            self.assertNotEqual(subprocess.run(command+args, capture_output=True).returncode, 0)
        for args in (["--estimator", "noise-aware"], ["--velocity-hz", "25"],
                     ["--estimator", "noise-aware", "--motion-evidence", "sampled-velocity", "--motion-error-bound-mps2", ".1"],
                     ["--estimator", "motion-aware", "--motion-evidence", "sampled-velocity"]):
            self.assertNotEqual(subprocess.run(command+args, capture_output=True).returncode, 0)


if __name__ == "__main__": unittest.main()
