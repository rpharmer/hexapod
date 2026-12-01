#!/usr/bin/env python3
"""Exact variation/identity guards for existing-cell image-integral closure."""
from fractions import Fraction as F
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_cell_footprint as c


class CellFootprintTests(unittest.TestCase):
    def test_distance_integral_for_actual_endpoint_and_interior_anchors(self):
        self.assertEqual(c.distance_integral(0,1000,0),F(1,2000000))
        self.assertEqual(c.distance_integral(0,1000,500),F(1,4000000))
        self.assertEqual(c.distance_integral(0,1000,5000),F(9,2000000))
        self.assertEqual(c.distance_integral(0,1000,-1000),F(3,2000000))
        with self.assertRaises(ValueError):c.distance_integral(1000,0,0)

    def test_existing_cells_reduce_allowance_without_extra_observations(self):
        times=list(range(0,20001,5000));radius=F(0)
        for a in range(0,20000,1000):
            anchor=min(times,key=lambda t:(abs(F(2*a+1000,2)-t),t))
            radius+=c.distance_integral(a,a+1000,anchor)
        self.assertEqual(radius,F(26,1000000))
        self.assertLess(radius,c.distance_integral(0,20000,10000))

    def test_missing_original_moment_never_becomes_a_new_observation(self):
        registry=SimpleNamespace(variables={("scalar",("inverse_depth_integral",0,1000)):42})
        self.assertEqual(c.lookup(registry,("scalar",("inverse_depth_integral",0,1000))),42)
        with self.assertRaises(ValueError):c.lookup(registry,("scalar",("inverse_depth_integral",1000,2000)))

    def test_scoped_workflow_hook_restored_after_failure(self):
        import audit_native_cell_footprint as wrapper
        original=wrapper.audit.graph.append_closure
        with patch.object(sys,"argv",["audit_native_cell_footprint.py"]),patch.object(wrapper.audit,"main",side_effect=ValueError("injected")):
            with self.assertRaises(ValueError):wrapper.main()
        self.assertIs(wrapper.audit.graph.append_closure,original)

    def test_retained_coarse_implementation_cannot_recurse_into_scoped_hook(self):
        original=c.COARSE_APPEND
        with patch.object(c.base,"append_closure",c.append_closure):
            self.assertIs(c.COARSE_APPEND,original)
            self.assertIsNot(c.COARSE_APPEND,c.append_closure)


if __name__ == "__main__":unittest.main()
