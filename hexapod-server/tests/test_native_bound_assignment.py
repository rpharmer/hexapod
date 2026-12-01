#!/usr/bin/env python3
"""Pure controls for post-bound proposal diagnostics, stdlib only."""
from fractions import Fraction as F
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import export_native_bound_assignment as a


class BoundAssignmentTests(unittest.TestCase):
    def test_norm_ball_not_an_independent_coordinate_cube(self):
        self.assertTrue(a.norm_check([1,1,1],1)["outside_necessary_ball_at_this_numeric_point"])
        self.assertFalse(a.norm_check([F(3,5),F(4,5),0],1)["outside_necessary_ball_at_this_numeric_point"])
        self.assertFalse(a.norm_check([0,0,0],1)["outside_necessary_ball_at_this_numeric_point"])

    def test_cayley_outer_radius_not_smaller_than_angle(self):
        radius = a.l.radius(F(1,1000))
        self.assertGreaterEqual(radius,F(1,1000))
        self.assertFalse(a.norm_check([F(1,1000),0,0],radius)["outside_necessary_ball_at_this_numeric_point"])

    def test_named_expression_retains_endpoint_origin(self):
        self.assertEqual(a.expression_value([[0,1],[1,1]],[-.25,.5]),F(1,4))

    def test_stored_rows_must_reproduce_exact_digest(self):
        rows = [({0:1.},(-1.,1.))]
        artifact = {"rows":[[[0,1.],["box",[-1.,1.]]]],"rows_sha256":a.conic.base.row_digest(rows),"blocks":[],"bounds":[[-1.,1.]]}
        p,_ = a.stored_program(artifact);self.assertEqual(p.rows,rows)
        artifact["rows"][0][0][1] = 2.
        with self.assertRaises(ValueError):a.stored_program(artifact)


if __name__ == "__main__":unittest.main()
