#!/usr/bin/env python3
"""Restricted proposal selection is not whole-model exclusion; stdlib only."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
import search_native_constructed_velocity as search


class ConstructedVelocityTests(unittest.TestCase):
    def row(self, x, y, residual=0):
        return {"query_velocity_mps": [x, y, 0], "max_scaled_numerical_observation_residual": residual}

    def test_y_objective_does_not_accidentally_optimize_x(self):
        self.assertTrue(search.better(self.row(-100, 2), self.row(100, 1), 1, -1))
        self.assertFalse(search.better(self.row(-100, 2), self.row(100, 1), 0, -1))

    def test_both_signs_keep_only_numeric_observation_passing_proposals(self):
        self.assertTrue(search.better(self.row(0, -2), self.row(0, -1), 1, 1))
        self.assertFalse(search.better(self.row(0, -2, 1.001), None, 1, 1))
        self.assertTrue(search.better(self.row(0, 2, 1), None, 1, -1))

    def test_domain_rejection(self):
        for axis, sign in ((2, 1), (1, 0), (-1, -1)):
            with self.assertRaises(ValueError):search.better(self.row(0, 0), None, axis, sign)


if __name__ == "__main__":unittest.main()
