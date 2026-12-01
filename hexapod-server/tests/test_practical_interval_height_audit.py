"""Fast arithmetic/geometry tests; no candidate runs or qualification launches."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
import audit_practical_interval_height as audit


class HeightAudit(unittest.TestCase):
    def test_confidence_boundary_and_operating_characteristic(self):
        self.assertAlmostEqual(audit.wilson_lower(64,67), .8931441571983638)
        self.assertLess(audit.wilson_lower(64,67), .9)
        self.assertGreaterEqual(audit.wilson_lower(65,67), .9)
        self.assertEqual(audit.design(67)['required_successes'], 65)
        self.assertAlmostEqual(audit.design(67)['probability_of_passing'], .34266574875851014)
        self.assertEqual(audit.design(200)['required_successes'], 187)
        self.assertAlmostEqual(audit.design(200)['probability_of_passing'], .8701077662930505)
        self.assertEqual(audit.design(67, 0)['probability_of_passing'], 0)
        self.assertEqual(audit.design(67, 1)['probability_of_passing'], 1)
        self.assertIsNone(audit.design(1)['required_successes'])
        for n in (0, 201, True):
            with self.assertRaises(ValueError): audit.design(n)

    def test_independent_range_geometry(self):
        self.assertAlmostEqual(audit.true_range({'height_m': .14, 'tilt_rp_rad': [0,0]}, [.02,-.01,.015]), .155)
        # Tilt about Y: sensor's forward lever lowers the optical origin.
        p = .2
        expected = (.14-.02*math.sin(p)+.015*math.cos(p))/math.cos(p)
        self.assertAlmostEqual(audit.true_range({'height_m': .14, 'tilt_rp_rad': [0,p]}, [.02,0,.015]), expected)
        for value in (float('nan'), float('inf'), True):
            with self.assertRaises(ValueError): audit.finite(value)


if __name__ == '__main__': unittest.main()
