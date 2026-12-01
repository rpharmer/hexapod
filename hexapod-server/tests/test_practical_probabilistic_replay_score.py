import copy
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "hexapod-server/tools"))
import score_practical_probabilistic_replay as scorer
from audit_practical_probabilistic_contract import read_json, CONTRACT


def sample():
    ref = {"trial": "development-1", "scenario": "changing_velocity", "regime": "nominal",
           "epoch": 1, "trial_start_us": 1000000, "query_us": 3200000,
           "coverage_query": True, "height_m": .14, "velocity_xy_mps": [.16, 0.]}
    ref.update(frame="local_gravity_aligned_initial_heading", profile_id="declared_point_imu_integrated_flow_range_v1")
    est = {"trial": ref["trial"], "epoch": 1, "query_us": ref["query_us"],
           "estimate_us": ref["query_us"], "completed_us": 3201000,
           "last_fast_us": 3200000, "last_range_us": 3100000,
           "status": {"height": "valid", "velocity": "valid"},
           "kind": "current_prediction", "mean_h_vx_vy": [.14, .16, 0.],
           "covariance_h_vx_vy": [[.000025, 0., 0.], [0., .0001, 0.], [0., 0., .0001]]}
    est.update(frame=ref["frame"], profile_id=ref["profile_id"])
    return ref, est


class ReplayScoreTests(unittest.TestCase):
    def setUp(self):
        self.contract = read_json(ROOT / CONTRACT)
        self.ref, self.est = sample()

    def run_score(self, refs=None, estimates=None):
        return scorer.score(refs or [self.ref], estimates or [self.est], self.contract)

    def test_current_exact_case_has_no_authority(self):
        out = self.run_score()
        self.assertEqual(out["groups"][0]["velocity"]["rmse"], 0.)
        self.assertEqual(out["groups"][0]["velocity"]["availability"], 1.)
        self.assertFalse(out["software_qualified"])
        self.assertFalse(out["control_authority"])
        self.assertIn("tilt", out["unscored_outputs"])

    def test_changing_motion_exposure_is_not_current(self):
        # A linear ramp from .00 to .16 has exposure mean .08: a correct
        # average does not qualify as an endpoint/current velocity.
        self.est["kind"] = "exposure_mean"
        self.est["estimate_us"] -= 10000
        self.est["mean_h_vx_vy"][1] = .08
        out = self.run_score()["groups"][0]
        self.assertEqual(out["invalid_valid_publications"], 1)
        self.assertEqual(out["velocity"]["availability"], 0.)
        self.assertIsNone(out["velocity"]["rmse"])

    def test_claimed_current_wrong_velocity_still_scores_error(self):
        self.est["mean_h_vx_vy"][1] = .08
        out = self.run_score()["groups"][0]["velocity"]
        self.assertAlmostEqual(out["rmse"], .08)
        self.assertEqual(out["coverage_successes"], 0)

    def test_unavailable_finite_estimate_cannot_hide_bad_error(self):
        self.est["status"] = {"height": "unavailable", "velocity": "unavailable"}
        self.est["mean_h_vx_vy"][1] = -.16
        out = self.run_score()["groups"][0]["velocity"]
        self.assertAlmostEqual(out["rmse"], .32)
        self.assertEqual(out["availability"], 0.)
        self.assertEqual(out["coverage_successes"], 0)

    def test_absent_estimate_counts_missing_and_uncovered(self):
        self.est.update(status={"height": "unavailable", "velocity": "unavailable"}, kind="none", mean_h_vx_vy=None, covariance_h_vx_vy=None)
        out = self.run_score()["groups"][0]["velocity"]
        self.assertEqual(out["missing_or_wrong_time_estimates"], 1)
        self.assertEqual(out["independent_coverage_trials"], 1)
        self.assertEqual(out["coverage_successes"], 0)

    def test_late_and_old_evidence_never_fresh(self):
        for name, value in (("completed_us", 3250001), ("last_fast_us", 3100000),
                            ("last_range_us", 3000000), ("last_fast_us", 3200001)):
            est = copy.deepcopy(self.est)
            est[name] = value
            out = self.run_score(estimates=[est])["groups"][0]
            self.assertEqual(out["velocity"]["availability"], 0.)
            self.assertEqual(out["invalid_valid_publications"], 1)

    def test_huge_covariance_cannot_pass_availability(self):
        self.est["covariance_h_vx_vy"][1][1] = 1.
        out = self.run_score()["groups"][0]["velocity"]
        self.assertEqual(out["availability"], 0.)
        self.assertEqual(out["coverage_successes"], 0)

    def test_height_can_remain_usable_when_velocity_is_degraded(self):
        self.est["status"]["velocity"] = "degraded"
        self.est["covariance_h_vx_vy"][1][1] = 1.
        out = self.run_score()["groups"][0]
        self.assertEqual(out["height"]["availability"], 1.)
        self.assertEqual(out["velocity"]["availability"], 0.)
        self.assertEqual(out["invalid_valid_publications"], 0)

    def test_joint_velocity_region_uses_correlation(self):
        self.est["covariance_h_vx_vy"][1][2] = .00009
        self.est["covariance_h_vx_vy"][2][1] = .00009
        self.est["mean_h_vx_vy"] = [.14, .18, -.02]
        out = self.run_score()["groups"][0]["velocity"]
        self.assertEqual(out["coverage_successes"], 0)

    def test_tiny_covariance_does_not_underflow_to_coverage(self):
        self.ref["velocity_xy_mps"] = [0., 0.]
        self.est["mean_h_vx_vy"] = [.14, 1e-80, 0.]
        self.est["covariance_h_vx_vy"] = [[.000025, 0., 0.], [0., 1e-200, 0.], [0., 0., 1e-200]]
        self.assertEqual(self.run_score()["groups"][0]["velocity"]["coverage_successes"], 0)

    def test_bad_covariance_is_harness_integrity_failure(self):
        for p in ([[1, 0], [0, 1]], [[-1, 0, 0], [0, 1, 0], [0, 0, 1]],
                  [[1, .1, 0], [0, 1, 0], [0, 0, 1]]):
            est = copy.deepcopy(self.est)
            est["covariance_h_vx_vy"] = p
            with self.assertRaises(ValueError):
                self.run_score(estimates=[est])

    def test_query_sets_must_match_no_missing_truth(self):
        for refs, estimates in (([self.ref], []), ([], [self.est]),
                                 ([self.ref, self.ref], [self.est]),
                                 ([self.ref], [self.est, self.est])):
            with self.assertRaises(ValueError):
                scorer.score(refs, estimates, self.contract)

    def test_multiple_correlated_coverage_ticks_rejected(self):
        ref, est = copy.deepcopy(self.ref), copy.deepcopy(self.est)
        for r in (ref, est):
            r["query_us"] += 5000
        est["estimate_us"] += 5000
        est["completed_us"] += 5000
        with self.assertRaises(ValueError):
            self.run_score([self.ref, ref], [self.est, est])

    def test_startup_retained_not_scored_as_poststartup(self):
        ref, est = copy.deepcopy(self.ref), copy.deepcopy(self.est)
        ref.update(query_us=1010000, coverage_query=False)
        est.update(query_us=1010000, estimate_us=1010000, completed_us=1011000,
                   last_fast_us=1010000, last_range_us=1000000,
                   status={"height": "initializing", "velocity": "initializing"})
        out = self.run_score([ref, self.ref], [est, self.est])["groups"][0]
        self.assertEqual(out["startup_queries"], 1)
        self.assertEqual(out["height"]["scheduled_queries"], 1)
        self.assertEqual(out["height"]["independent_coverage_trials"], 1)

    def test_epoch_mismatch_cannot_match_query(self):
        self.est["epoch"] = 2
        with self.assertRaises(ValueError):
            self.run_score()

    def test_exposure_heading_frame_cannot_be_local_navigation(self):
        self.est["frame"] = "gravity_aligned_body_heading_at_exposure_midpoint"
        with self.assertRaises(ValueError):
            self.run_score()

    def test_unknown_physical_profile_is_not_scored_as_synthetic(self):
        self.est["profile_id"] = "physical_unknown"
        with self.assertRaises(ValueError):
            self.run_score()

    def test_outside_envelope_is_not_silently_removed(self):
        self.ref["velocity_xy_mps"] = [.21, 0.]
        with self.assertRaises(ValueError):
            self.run_score()

    def test_legal_delivery_order_does_not_change_aggregate(self):
        ref, est = copy.deepcopy(self.ref), copy.deepcopy(self.est)
        ref["trial"] = est["trial"] = "development-2"
        a = self.run_score([self.ref, ref], [est, self.est])
        b = self.run_score([ref, self.ref], [self.est, est])
        self.assertEqual(a["groups"], b["groups"])
        self.assertEqual(a["independent_trajectories"], 2)

    def test_rmse_is_vector_norm_not_average_axis_error(self):
        self.est["mean_h_vx_vy"] = [.14, .13, -.04]
        self.assertAlmostEqual(self.run_score()["groups"][0]["velocity"]["rmse"], .05)

    def test_nearest_rank_p95_and_explicit_missing_denominator(self):
        out = scorer.summary(list(range(1, 21)), 25, 15, [True, False])
        self.assertEqual(out["p95_nearest_rank"], 19)
        self.assertEqual(out["scheduled_queries"], 25)
        self.assertEqual(out["missing_or_wrong_time_estimates"], 5)
        self.assertEqual(out["availability"], .6)
        self.assertEqual(out["coverage_fraction"], .5)


if __name__ == "__main__":
    unittest.main()
