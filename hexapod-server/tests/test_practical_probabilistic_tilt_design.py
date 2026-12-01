import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from audit_practical_tilt_design import pass_probability, report


class TiltDesignTests(unittest.TestCase):
    def test_exact_binomial_small_sample_power(self):
        result = pass_probability(66, .95)
        self.assertEqual(result["maximum_misses"], 2)
        oracle = sum(math.comb(66, misses)*.05**misses*.95**(66-misses) for misses in range(3))
        self.assertAlmostEqual(result["probability_of_passing_unchanged_gate"], oracle, places=14)
        self.assertAlmostEqual(oracle, .35272690858449063)

    def test_endpoints_and_impossible_small_trial_gate(self):
        self.assertEqual(pass_probability(66, 0)["probability_of_passing_unchanged_gate"], 0)
        self.assertEqual(pass_probability(66, 1)["probability_of_passing_unchanged_gate"], 1)
        self.assertIsNone(pass_probability(1, 1)["minimum_successes"])
        self.assertEqual(pass_probability(1, 1)["probability_of_passing_unchanged_gate"], 0)

    def test_invalid_or_over_budget_input(self):
        for n, p in ((True, .95), (201, .95), (0, .95), (66, True), (66, float("nan")), (66, 1.1)):
            with self.subTest(n=n, p=p), self.assertRaises(ValueError):pass_probability(n, p)

    def test_report_is_design_only_not_a_claim_of_actual_coverage(self):
        r = report()
        self.assertEqual(sum(r["allocation"]), 200)
        for key in ("software_qualified", "uncertainty_qualified", "hardware_qualified", "control_authority"):
            self.assertIs(r[key], False)
        powers = [v["all_three_pass_probability_if_independent"] for v in r["comparisons"]]
        self.assertEqual(powers, sorted(powers))
        self.assertLess(powers[1], .05)
        self.assertGreater(powers[-1], .90)
        self.assertAlmostEqual(r["gaussian_two_dimensional_region_radius_ratio_99_vs_95"], 1.2398562713800667)


if __name__ == "__main__":unittest.main()
