"""Motion-aided analytic experiment only; no device, live simulator or control."""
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
sys.path[:0] = [str(ROOT/"hexapod-common/python"), str(ROOT/"hexapod-server/tools"),
               str(ROOT/"hexapod-pi-bridge/tools")]
from imu_source import ImuSourceIdentity, ImuSourceKind, ImuSourceSample
from imu_shadow import GRAVITY, rotate
from imu_motion_shadow import MotionAwareShadowEstimator, MotionSettings, SimulatedMotionEvidence, VelocityMotionFixture
from imu_timing_campaign import CASES, PROFILES, Settings, run_case


class MotionTests(unittest.TestCase):
    def sample(self, sequence=1, acquired=0, gyro=(0., 0., 0.), accel=(0., 0., GRAVITY), observed=None):
        observed = acquired if observed is None else observed
        return ImuSourceSample(ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION,
            "motion-test", "0"*31+"1", 1), sequence, observed, observed-acquired, 200,
            accel, gyro, acquired, "simulation_time")

    def evidence(self, sample, accel=(0., 0., 0.), error=0.02):
        return SimulatedMotionEvidence(sample.identity, sample.frame_sequence, sample.acquisition_time_ms, accel, error)

    def test_auxiliary_fixture_does_not_read_imu_values_or_reference_attitude(self):
        fixture = VelocityMotionFixture("acceleration_stop")
        sample = self.sample(acquired=1500)
        with patch("imu_timing_campaign.reference", side_effect=AssertionError("hidden truth read")):
            first = fixture.evidence(sample)
            changed = fixture.evidence(replace(sample, accel_mps2=(5., 8., -2.), gyro_radps=(1., 2., 3.)))
        self.assertEqual(first, changed)
        self.assertEqual(first.acceleration_body_mps2, (1.5, 0., 0.))
        self.assertAlmostEqual(fixture.velocity_body(1.7)[0]-fixture.velocity_body(1.6)[0], 0.15)
        self.assertEqual(fixture.evidence(self.sample(acquired=3000)).acceleration_body_mps2, (0., 0., 0.))

    def test_known_acceleration_is_removed_but_baseline_failure_is_not_changed(self):
        baseline = run_case("acceleration_stop", Settings())
        candidate = run_case("acceleration_stop", Settings(), estimator="motion-aware", motion_evidence="fixture-velocity")
        self.assertGreater(baseline["max_current_tilt_error_deg"], 8)
        self.assertLess(candidate["max_current_tilt_error_deg"], 1e-5)
        self.assertTrue(candidate["accuracy_screen_passed"], candidate)
        self.assertEqual(candidate["conditional_tilt_envelope_violations"], 0)

    def test_tilted_and_already_accelerating_initialisation(self):
        for case in ("tilted_acceleration", "accelerated_start"):
            result = run_case(case, Settings(), estimator="motion-aware", motion_evidence="fixture-velocity")
            self.assertTrue(result["accuracy_screen_passed"], result)
            self.assertLess(result["max_current_tilt_error_deg"], 1e-5)

    def test_physical_packet_or_acquisition_clock_cannot_activate_candidate(self):
        candidate = MotionAwareShadowEstimator()
        with self.assertRaises(ValueError): candidate.observe({}, 0)
        sample = self.sample()
        physical = replace(sample, identity=replace(sample.identity, kind=ImuSourceKind.PHYSICAL_UNQUALIFIED),
                           acquisition_time_ms=None, acquisition_clock=None)
        self.assertFalse(candidate.observe_simulated(physical, 0)["estimate_available"])
        with self.assertRaises(ValueError): self.evidence(physical)

    def test_no_motion_evidence_cannot_initialise_confident_gravity(self):
        candidate = MotionAwareShadowEstimator()
        sample = self.sample(accel=(1.5, 0., GRAVITY))
        result = candidate.observe_simulated(sample, 0)
        self.assertFalse(result["estimate_available"])
        self.assertEqual(result["reason"], "waiting_for_valid_motion_evidence")
        self.assertNotIn("quaternion_wxyz", result)
        result = run_case("acceleration_stop", Settings(), estimator="motion-aware")
        self.assertEqual(result["available_polls"], 0)
        self.assertFalse(result["accuracy_screen_passed"])

    def test_missing_motion_keeps_gyro_only_then_withholds_growing_uncertainty(self):
        candidate = MotionAwareShadowEstimator()
        sample = self.sample()
        candidate.observe_simulated(sample, 0, self.evidence(sample))
        for seq in range(2, 7):
            sample = self.sample(seq, (seq-1)*40, accel=(1.5, 0., GRAVITY))
            result = candidate.observe_simulated(sample, sample.acquisition_time_ms)
            self.assertFalse(result["gravity_correction_applied"])
            if result["estimate_available"]:
                self.assertLess(abs(result["roll_pitch_yaw_rad"][1]), 1e-8)
        self.assertFalse(result["estimate_available"])
        self.assertEqual(result["reason"], "tilt_uncertainty_exceeded")
        self.assertNotIn("quaternion_wxyz", result)
        sample = self.sample(7, 240, accel=(1.5, 0., GRAVITY))
        recovered = candidate.observe_simulated(sample, 240, self.evidence(sample, (1.5, 0., 0.)))
        self.assertTrue(recovered["estimate_available"])
        self.assertEqual(recovered["attitude_generation"], 1)

    def test_high_error_or_mismatched_auxiliary_is_not_treated_as_stationary(self):
        sample = self.sample(accel=(1.5, 0., GRAVITY))
        valid = self.evidence(sample, (1.5, 0., 0.))
        wrong = (replace(valid, error_bound_mps2=5), replace(valid, acquisition_time_ms=1),
                 replace(valid, frame_sequence=2), replace(valid, imu_identity=replace(sample.identity, epoch=2)), {})
        for evidence in wrong:
            result = MotionAwareShadowEstimator().observe_simulated(sample, 0, evidence)
            self.assertFalse(result["estimate_available"], result)
            self.assertNotIn("quaternion_wxyz", result)

    def test_magnitude_inconsistency_and_direction_innovation_reject_motion(self):
        sample = self.sample(accel=(1.5, 0., GRAVITY))
        result = MotionAwareShadowEstimator().observe_simulated(sample, 0, self.evidence(sample))
        self.assertEqual(result["motion_evidence_state"], "gravity_magnitude_inconsistent")
        candidate = MotionAwareShadowEstimator(MotionSettings(accel_error_bound_mps2=0))
        start = self.sample()
        candidate.observe_simulated(start, 0, self.evidence(start, error=0))
        sample = self.sample(2, 40)
        false_accel = (-GRAVITY*math.sin(0.2), 0., GRAVITY*(1-math.cos(0.2)))
        result = candidate.observe_simulated(sample, 40, self.evidence(sample, false_accel, 0))
        self.assertEqual(result["motion_evidence_state"], "gravity_direction_inconsistent")
        self.assertAlmostEqual(result["roll_pitch_yaw_rad"][1], 0)

    def test_false_self_consistent_initial_auxiliary_is_not_independently_certifiable(self):
        # A lying auxiliary with an invalid zero-error claim is unobservable at
        # startup. Preserve this counterexample: conditional bounds are NOT a
        # confidence/qualification claim, even when residuals are zero.
        candidate = MotionAwareShadowEstimator(MotionSettings(accel_error_bound_mps2=0))
        sample = self.sample()
        false_accel = (-GRAVITY*math.sin(0.2), 0., GRAVITY*(1-math.cos(0.2)))
        result = candidate.observe_simulated(sample, 0, self.evidence(sample, false_accel, 0))
        self.assertGreater(abs(result["roll_pitch_yaw_rad"][1]), 0.19)
        self.assertEqual(result["current_tilt_error_bound_rad"], 0)
        self.assertFalse(result["uncertainty_qualified"])
        self.assertFalse(result["qualified_for_control"])

    def test_prediction_does_not_feed_back_or_rejuvenate_sample(self):
        candidate = MotionAwareShadowEstimator()
        sample = self.sample(gyro=(0., 0., 0.4))
        evidence = self.evidence(sample)
        candidate.observe_simulated(sample, 0, evidence)
        saved = candidate.q
        for now in (5, 10, 20, 40, 80):
            result = candidate.observe_simulated(sample, now, evidence)
            self.assertTrue(result["prediction_applied"])
            self.assertAlmostEqual(result["roll_pitch_yaw_rad"][2], 0.4*now/1000)
            self.assertEqual(candidate.q, saved)
            self.assertEqual(result["acquisition_quaternion_wxyz"], saved)
            self.assertEqual(result["receipt_age_upper_ms"], now)
            self.assertEqual(result["raw_frame_sequence"], 1)
        expired = candidate.observe_simulated(sample, 100, evidence)
        self.assertFalse(expired["estimate_available"])
        self.assertEqual(expired["reason"], "prediction_horizon_exceeded")
        self.assertNotIn("quaternion_wxyz", expired)
        self.assertNotIn("acquisition_quaternion_wxyz", expired)

    def test_rewritten_motion_clock_reversal_and_epoch_reset(self):
        candidate = MotionAwareShadowEstimator()
        sample = self.sample()
        evidence = self.evidence(sample)
        candidate.observe_simulated(sample, 0, evidence)
        result = candidate.observe_simulated(sample, 5, replace(evidence, error_bound_mps2=0.03))
        self.assertFalse(result["estimate_available"])
        self.assertEqual(result["reason"], "motion_evidence_rewritten")
        sample = replace(self.sample(acquired=10), identity=replace(sample.identity, epoch=2))
        fresh = candidate.observe_simulated(sample, 10, self.evidence(sample))
        self.assertTrue(fresh["estimate_available"])
        self.assertEqual(fresh["attitude_generation"], 2)
        reversed_clock = candidate.observe_simulated(sample, 9, self.evidence(sample))
        self.assertEqual(reversed_clock["reason"], "clock_regression")
        self.assertFalse(reversed_clock["estimate_available"])

    def test_gyro_assumption_and_tilt_uncertainty_limits_have_no_physical_effect(self):
        candidate = MotionAwareShadowEstimator()
        sample = self.sample(gyro=(0., 0., 3.))
        result = candidate.observe_simulated(sample, 0, self.evidence(sample))
        self.assertEqual(result["reason"], "gyro_rate_assumption_violated")
        self.assertEqual(result["integration_clock"], "simulation_acquisition_time")
        self.assertFalse(result["estimate_available"])
        candidate = MotionAwareShadowEstimator(MotionSettings(max_tilt_uncertainty_deg=0.1))
        sample = self.sample()
        self.assertFalse(candidate.observe_simulated(sample, 0, self.evidence(sample))["estimate_available"])

    def test_comparison_at_all_profiles_and_poll_cadences_reports_availability(self):
        for hz in (120, 200, 240, 480):
            for profile in PROFILES:
                for case in CASES:
                    with self.subTest(hz=hz, profile=profile, case=case):
                        result = run_case(case, Settings(control_hz=hz, **PROFILES[profile]),
                                          estimator="motion-aware", motion_evidence="fixture-velocity")
                        self.assertTrue(result["accuracy_screen_passed"], result)
                        self.assertEqual(result["conditional_tilt_envelope_violations"], 0)
                        self.assertGreater(result["availability_fraction"], 0.4)
                        self.assertLessEqual(result["availability_fraction"], 1)
        delayed = run_case("yaw_turn", Settings(**PROFILES["delay"]),
                           estimator="motion-aware", motion_evidence="fixture-velocity")
        self.assertEqual(delayed["relative_heading_segments"], 1)  # No score re-anchoring over withheld predictions.
        self.assertGreater(delayed["unavailable_reasons"].get("prediction_horizon_exceeded", 0), 0)
        self.assertLess(delayed["max_acquisition_yaw_error_deg"], 1e-5)

    def test_seeded_motion_trace_and_validation(self):
        traces = []
        for _ in range(2):
            trace = []
            run_case("stand", Settings(seed=7, accel_noise_std_mps2=0.01, gyro_noise_std_radps=0.001),
                     duration_s=1, emit=trace.append, estimator="motion-aware", motion_evidence="fixture-velocity")
            traces.append(trace)
        self.assertEqual(traces[0], traces[1])
        for values in ({"prediction_ms": 201}, {"accel_error_bound_mps2": math.nan},
                       {"max_true_angular_rate_radps": 0}, {"gyro_error_bound_radps": -1}):
            with self.assertRaises(ValueError): MotionSettings(**values)
        with self.assertRaises(ValueError): MotionAwareShadowEstimator({})
        with self.assertRaises(ValueError): replace(self.evidence(self.sample()), frame="world")

    def test_cli_is_explicit_and_preserves_new_private_output_contract(self):
        command = [sys.executable, str(ROOT/"hexapod-server/tools/imu_timing_campaign.py")]
        wrong = subprocess.run([*command, "--motion-evidence", "fixture-velocity"], capture_output=True, timeout=10)
        self.assertEqual(wrong.returncode, 2)
        no_evidence = subprocess.run([*command, "--case", "stand", "--estimator", "motion-aware", "--require-accuracy"],
                                    capture_output=True, text=True, timeout=10)
        self.assertEqual(no_evidence.returncode, 1)
        self.assertEqual(json.loads(no_evidence.stdout)["available_polls"], 0)
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder)/"candidate.jsonl"
            args = [*command, "--case", "acceleration_stop", "--estimator", "motion-aware", "--motion-evidence",
                    "fixture-velocity", "--require-accuracy", "--output", str(output)]
            result = subprocess.run(args, capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)
            record = json.loads(output.read_text())
            self.assertEqual(len(record["source_sha256"]), 5)
            self.assertEqual(output.stat().st_mode & 0o777, 0o600)
            content = output.read_bytes()
            self.assertEqual(subprocess.run(args, capture_output=True, timeout=10).returncode, 2)
            self.assertEqual(output.read_bytes(), content)

    def test_noise_exceeding_assumed_bound_is_not_hidden_by_good_average_accuracy(self):
        result = run_case("stand", Settings(seed=9, gyro_noise_std_radps=0.001, accel_noise_std_mps2=0.05),
                          estimator="motion-aware", motion_evidence="fixture-velocity")
        self.assertFalse(result["accuracy_screen_passed"])
        self.assertGreater(result["conditional_tilt_envelope_violations"], 0)
        self.assertLess(result["max_current_tilt_error_deg"], 2)


if __name__ == "__main__": unittest.main()
