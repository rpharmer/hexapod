#!/usr/bin/env python3
"""Independent fixed-local versus body-axis reference regressions."""
import copy
from fractions import Fraction as F
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import check_native_dependency_bounds as checker
import audit_native_combined_dependencies as combined_driver
from support import native_combined_dependency_cuts as combined


def knots():
    first = {"time_us":0,"position":[0.,0.,0.],"velocity":[.1,0.,0.],"acceleration":[0.,0.,0.],
             "quaternion":[0.,0.,0.,1.],"omega":[0.,0.,0.],"alpha":[0.,0.,0.]}
    last = copy.deepcopy(first);last.update(time_us=10000,position=[.001,0.,0.])
    return [first,last]


class FrameTests(unittest.TestCase):
    def test_fixed_frame_is_not_inverse_rotated_by_robot_heading(self):
        rows = knots();local = checker.local_velocity_at(rows,0)
        body = checker.reference.at(rows,0)
        self.assertEqual(local,[F(.1),0,0]);self.assertEqual(body,[-F(.1),0,0])
        self.assertTrue(checker.contains([[.09,.11],[-.001,.001]],local))
        self.assertFalse(checker.contains([[-.11,-.09],[-.001,.001]],local))

    def test_exact_fixed_frame_polynomial_at_unchanged_non_knot_query(self):
        local = checker.local_velocity_at(knots(),5001)
        self.assertLess(abs(float(local[0])-.1),1e-15)
        self.assertEqual(local[1:],[0,0])

    def test_no_extrapolated_or_renewed_source(self):
        with self.assertRaises(ValueError):checker.local_velocity_at(knots(),10001)

    def test_combined_capture_restores_both_registries_on_failure(self):
        moment,hook = combined.products.original.MomentRegistry,combined.force.original.AngularHook
        def fail():raise RuntimeError("deliberate")
        with self.assertRaises(RuntimeError):combined.build_recorded(fail)
        self.assertIs(combined.products.original.MomentRegistry,moment)
        self.assertIs(combined.force.original.AngularHook,hook)

    def test_combined_workflow_adapter_restored_on_failure(self):
        before,doc = combined_driver.workflow.cuts,combined_driver.workflow.__doc__
        with patch.object(combined_driver.workflow,"main",side_effect=RuntimeError("deliberate")):
            with self.assertRaises(RuntimeError):combined_driver.main()
        self.assertIs(combined_driver.workflow.cuts,before)
        self.assertEqual(combined_driver.workflow.__doc__,doc)


if __name__ == "__main__":
    if "--combined-solver-challenge" in sys.argv:
        import test_native_projected_products as shared_challenge
        before = shared_challenge.cuts
        try:
            shared_challenge.cuts = combined
            result = shared_challenge.solver_challenge()
        finally:shared_challenge.cuts = before
        result["kind"] = "combined_dependency_analytic_source_controls_not_qualification"
        print(json.dumps(result,allow_nan=False))
    else:unittest.main()
