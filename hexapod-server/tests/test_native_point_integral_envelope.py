from fractions import Fraction as Q
from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from support.native_point_integral_envelope import enclose


class PointIntegralTests(unittest.TestCase):
    def test_constant_force_with_zero_rate(self):
        self.assertEqual(enclose(3, 3, Q(1, 10), 0, 10, 0), (Q(3, 10), Q(3, 10)))

    def test_zero_endpoints_do_not_imply_zero_integral(self):
        # f=+/-min(t,1-t) exactly realizes the two scalar extrema.
        self.assertEqual(enclose(0, 0, 1, 0, 1, 1), (-Q(1, 4), Q(1, 4)))

    def test_norm_cap_creates_trapezoidal_envelope(self):
        self.assertEqual(enclose(0, 0, 1, 0, 1, 4), (-Q(3, 4), Q(3, 4)))

    def test_endpoint_error_is_retained(self):
        self.assertEqual(enclose(1, 1, 1, Q(1, 10), 2, 0), (Q(9, 10), Q(11, 10)))

    def test_linear_force_exact_integral_contained(self):
        lo, hi = enclose(2, 3, 1, 0, 5, 1)
        self.assertEqual((lo, hi), (Q(5, 2), Q(5, 2)))

    def test_sign_reversal_and_time_reversal(self):
        args = (Q(1, 3), Q(2, 3), Q(1, 2), Q(1, 100), 5, 3)
        lo, hi = enclose(*args)
        self.assertEqual(enclose(-args[0], -args[1], *args[2:]), (-hi, -lo))
        self.assertEqual(enclose(args[1], args[0], *args[2:]), (lo, hi))

    def test_looser_caps_cannot_shrink_the_interval(self):
        lo, hi = enclose(0, Q(1, 2), 1, Q(1, 10), 2, 1)
        low, high = enclose(0, Q(1, 2), 1, Q(1, 5), 3, 2)
        self.assertLessEqual(low, lo);self.assertGreaterEqual(high, hi)

    def test_incompatible_observations_rejected(self):
        for args in [(0, 2, 1, 0, 3, 1), (4, 4, 1, 0, 3, 1), (0, 1, 1, 0, 3, 0)]:
            with self.assertRaises(ValueError):enclose(*args)

    def test_invalid_parameters_rejected(self):
        for index, bad in [(2, 0), (2, -1), (3, -1), (4, 0), (5, -1), (0, float("nan")), (0, float("inf")), (0, True)]:
            args = [0, 0, 1, 0, 1, 1];args[index] = bad
            with self.assertRaises(ValueError):enclose(*args)

    def test_fractional_duration_avoids_float_rounding(self):
        dt = Q(1, 200);rate = Q("61003.89807785808")
        lo, hi = enclose(0, 0, dt, Q(".01"), 45, rate)
        self.assertIsInstance(hi, Q)
        self.assertEqual(lo, -hi)
        self.assertGreater(hi, Q(19, 100))
        self.assertLess(hi, Q(45, 200))


if __name__ == "__main__":unittest.main()
