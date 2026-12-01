from fractions import Fraction as Q
from pathlib import Path
import copy
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
import audit_native_point_alias as a
import check_native_point_alias as checker


class PointAliasTests(unittest.TestCase):
    def test_two_histories_with_same_packets_exceed_gate(self):
        report = a.audit()
        self.assertEqual(report["current_separation_exact_mps"], ["261", "2000"])
        self.assertGreater(report["current_separation_display_mps"], .12)
        self.assertEqual(len(report["identical_point_samples"]), 33)
        self.assertEqual(len(report["identical_flow_exposures"]), 8)

    def test_closed_form_matches_independent_piecewise_integration(self):
        # Four trapezoid areas; symmetry makes mean velocity zero.
        impulse = 4*Q(9)*Q(4500, 1000000)
        endpoint = impulse/2
        delta_tail = Q(9)*Q(2000-250, 1000000)
        self.assertEqual(endpoint, Q(81, 1000))
        self.assertEqual(endpoint-delta_tail, Q(261, 4000))
        path = a.history(1)
        self.assertEqual(a.at(path, 160000)[1], -endpoint)
        self.assertEqual(a.at(path, 162000)[1], -(endpoint-delta_tail))

    def test_every_complete_exposure_has_zero_displacement(self):
        for sign in (-1, 1):
            path = a.history(sign)
            for end in range(20000, 180001, 20000):
                self.assertEqual(a.at(path, end)[0], 0)
            self.assertNotEqual(a.at(path, 2000)[2], 0)

    def test_pair_is_distinguished_by_a_real_force_integral(self):
        deltas = [a.at(path, 20000)[1]-a.at(path, 0)[1] for path in (a.history(-1), a.history(1))]
        self.assertEqual(deltas, [-Q(81, 500), Q(81, 500)])

    def test_no_unauthorized_initial_velocity_or_source_extension(self):
        path = a.history(1)
        self.assertNotEqual(a.at(path, 0)[1], 0)
        with self.assertRaises(ValueError):a.at(path, -1)
        with self.assertRaises(ValueError):a.at(path, 180001)

    def test_even_exact_initial_rest_does_not_remove_the_alias(self):
        report = a.audit();pair = report["known_rest_start_pair"]
        self.assertGreater(pair["current_separation_display_mps"], .12)
        for sign in (-1, 1):
            path = a.history(sign, initial_rest=True)
            self.assertEqual(a.at(path, 0), (0, 0, 0))
            for end in range(20000, 180001, 20000):self.assertEqual(a.at(path, end)[0], 0)
            for point in range(0, 180001, 5000):self.assertEqual(a.at(path, point)[2], 0)

    def test_independent_exported_polynomial_replay(self):
        result = checker.check(a.audit())
        self.assertEqual(result["continuous_segments_replayed"], 432)
        self.assertEqual(result["identical_point_checks"], 132)

    def test_corruptions_cannot_claim_indistinguishability(self):
        report = a.audit()
        for kind in range(6):
            bad = copy.deepcopy(report)
            if kind == 0:bad["histories"]["known_rest_negative"][0]["x_v_a_jerk_exact"][1] = ["1", "1"]
            if kind == 1:bad["logical_query_us"] += 1
            if kind == 2:bad["identical_point_samples"][3]["horizontal_force_mps2"] = 1
            if kind == 3:bad["identical_flow_exposures"].pop()
            if kind == 4:bad["histories"]["free_initial_positive"][2]["start_us"] += 1
            if kind == 5:bad["known_rest_start_pair"]["current_separation_exact_mps"] = ["1", "1"]
            with self.assertRaises(ValueError):checker.check(bad)


if __name__ == "__main__":unittest.main()
