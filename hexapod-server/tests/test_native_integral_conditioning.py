#!/usr/bin/env python3
"""Continuous moment bounds, not invented cell observations; stdlib only."""
from fractions import Fraction as F
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_integral_conditioning as c


class IntegralConditioningTests(unittest.TestCase):
    def test_constant_coefficient_uses_the_observed_sum_exactly(self):
        cells = [(F(1, 2), c.I(3), c.I(-2, 2))]*2
        result, proof = c.enclose(cells, c.I(F(1, 10)))
        self.assertLessEqual(result.lo, F(3, 10));self.assertGreaterEqual(result.hi, F(3, 10))
        self.assertLess(result.hi-result.lo, F(1, 1000000))
        self.assertTrue(c.verify(cells, c.I(F(1, 10)), result, proof))

    def test_zero_observed_integral_does_not_zero_varying_covariance(self):
        cells = [(F(1, 2), c.I(-1), c.I(-1, 1)), (F(1, 2), c.I(1), c.I(-1, 1))]
        result, proof = c.enclose(cells, c.I())
        self.assertLessEqual(result.lo, -1);self.assertGreaterEqual(result.hi, 1)
        self.assertTrue(c.verify(cells, c.I(), result, proof))

    def test_uncertain_measured_integral_is_not_fixed_to_its_midpoint(self):
        cells = [(1, c.I(-2), c.I(-1, 1))]
        result, _ = c.enclose(cells, c.I(F(1, 10), F(1, 5)))
        self.assertLessEqual(result.lo, -F(2, 5));self.assertGreaterEqual(result.hi, -F(1, 5))

    def test_exact_nonconstant_continuous_functions_are_contained(self):
        # k=t, f=t^2 on [0,1]: integral f=1/3, integral k*f=1/4.
        cells = []
        for j in range(8):
            a, b = F(j, 8), F(j+1, 8);cells.append((F(1, 8), c.I(a, b), c.I(a*a, b*b)))
        result, proof = c.enclose(cells, c.I(F(1, 3)))
        self.assertLessEqual(result.lo, F(1, 4));self.assertGreaterEqual(result.hi, F(1, 4))
        self.assertTrue(c.verify(cells, c.I(F(1, 3)), result, proof))

    def test_dual_is_never_wider_than_zero_multiplier_interval(self):
        cells = [(F(1, 2), c.I(1, 2), c.I(-3, 4)), (F(1, 2), c.I(2, 3), c.I(-2, 3))]
        observed = c.I(F(1, 10), F(1, 5));result, proof = c.enclose(cells, observed)
        low, high = c.evaluate(cells, observed, 0)
        self.assertLessEqual(low, result.lo);self.assertLessEqual(result.hi, high)
        self.assertTrue(c.verify(cells, observed, result, proof))

    def test_incompatible_sum_or_bad_cell_rejected(self):
        with self.assertRaises(ValueError):c.enclose([(1, c.I(1), c.I(-1, 1))], c.I(2))
        with self.assertRaises(ValueError):c.enclose([(0, c.I(1), c.I(-1, 1))], c.I())
        with self.assertRaises(ValueError):c.enclose([], c.I())

    def test_changed_multiplier_or_bound_rejected(self):
        cells = [(1, c.I(3), c.I(-1, 1))];observed = c.I(F(1, 10));result, proof = c.enclose(cells, observed)
        proof["lower_multiplier_exact"] = ["0", "1"]
        with self.assertRaises(ValueError):c.verify(cells, observed, result, proof)


if __name__ == "__main__":unittest.main()
