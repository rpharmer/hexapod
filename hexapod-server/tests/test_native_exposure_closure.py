#!/usr/bin/env python3
"""Per-original-exposure identities and capture guards; standard library."""
from fractions import Fraction as F
from pathlib import Path
from types import SimpleNamespace
from unittest import mock
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_exposure_closure as e
import audit_native_exposure_closure as driver


class ExposureClosureTests(unittest.TestCase):
    def fixture(self):
        p = SimpleNamespace(bounds=[(-1, 1)]*20, rows=[])
        p.row = lambda row, bounds: p.rows.append((row, bounds))
        context = {"geometry": {"raw_to_angular_integral": 1},
            "policy": {"flow_integral_error_rad": [F(1, 1000)]*2},
            "supports": [{"role": "flow", "sequence": k, "values": [0, 0]} for k in range(8)]}
        def point(t):
            return {"range_id": 2+t//10000, "angle_ids": [0, 1, 2],
                    "H": [e.shared.Affine(p), e.shared.Affine(p)],
                    "K": [[e.shared.Affine(p, int(i == j)) for j in range(2)] for i in range(2)]}
        points = {t: point(t) for t in range(0, 160001, 10000)}
        geo = SimpleNamespace(p=p, c=context, points=points, point=lambda t: points[t])
        hooks, proofs = [], []
        for k in range(8):
            a, b = 20000*k, 20000*(k+1)
            hooks.append(SimpleNamespace(frame={"sequence": k, "latest_end_us": b, "nodes": [{"time_us": a}, {"time_us": b}],
                        "edges": [{}]}, recorded_state={"body_integral": [[0, 1]], "endpoint": [18, 19]}))
            proofs.append({"sequence": k, "anchor_us": (a+b)//2, "new_variation_radius_m": [F(1, 10000)]*2,
                "cells": [{"start_us": t, "end_us": t+1000} for t in range(a, b, 1000)]})
        return p, context, {"range_rate": F(1, 10)}, {"hooks": hooks}, geo, {"coefficient_change_exposures": proofs}

    def test_each_original_exposure_keeps_absolute_body_integrals(self):
        args = self.fixture();p = args[0];p.row({0: 1}, (-1, 1));before = p.rows.copy()
        result = e.append(*args)
        self.assertEqual(p.rows[:1], before);self.assertEqual(len(p.bounds), 20)
        self.assertEqual(len(result["original_exposure_rows"]), 8)
        for item in result["original_exposure_rows"]:
            xrow = p.rows[item["rows"][0]]
            self.assertEqual(xrow[0], {0: 1, 18: F(1, 50)})
            self.assertLessEqual(F(xrow[1][0]), -F(11, 10000))
            self.assertGreaterEqual(F(xrow[1][1]), F(11, 10000))
        self.assertFalse(result["new_time_partition"])
        self.assertEqual(result["new_sensor_readings"], 0)

    def test_covariance_allowance_is_kept_even_for_zero_measured_flow(self):
        args = self.fixture();result = e.append(*args)
        for item in result["original_exposure_rows"]:
            for row in item["remainder_m"]:
                self.assertLess(row[0], 0);self.assertGreater(row[1], 0)

    def test_only_missing_original_boundaries_are_added_and_shared(self):
        args = self.fixture();p, geo = args[0], args[4]
        old_point = geo.point
        for t in range(20000, 160000, 20000):del geo.points[t]
        def point(t):
            if t not in geo.points:
                index = len(p.bounds);p.bounds.append((-1, 1))
                geo.points[t] = {"range_id": index, "angle_ids": [0, 1, 2],
                    "H": [e.shared.Affine.variable(p, index), e.shared.Affine(p)],
                    "K": [[e.shared.Affine(p, int(i == j)) for j in range(2)] for i in range(2)]}
            return old_point(t)
        geo.point = point;result = e.append(*args)
        self.assertEqual(result["added_variables"], 7)
        self.assertEqual([x["time_us"] for x in result["new_boundary_points"]], list(range(20000, 160000, 20000)))
        rows = result["original_exposure_rows"]
        for left, right in zip(rows, rows[1:]):
            self.assertEqual(left["shared_boundary_range_ids"][1], right["shared_boundary_range_ids"][0])
        self.assertEqual(result["added_rows"], 32)

    def test_crossed_geometry_fails(self):
        args = self.fixture();args[4].p = object()
        with self.assertRaisesRegex(ValueError, "foreign"):e.append(*args)

    def test_missing_or_duplicate_original_factor_fails(self):
        args = self.fixture();args[1]["supports"][-1]["sequence"] = 0
        with self.assertRaisesRegex(ValueError, "missing/duplicate"):e.append(*args)

    def test_mismatched_or_uncovered_covariance_proof_fails(self):
        for field in ("anchor_us", "cells"):
            args = self.fixture();proof = args[5]["coefficient_change_exposures"][0]
            if field == "anchor_us":proof[field] += 1
            else:proof[field].pop()
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, "another exposure"):e.append(*args)

    def test_missing_actual_midpoint_cannot_be_replaced(self):
        args = self.fixture();del args[4].points[10000]
        with self.assertRaisesRegex(ValueError, "midpoint"):e.append(*args)

    def test_capture_hooks_restore_after_failure(self):
        old = driver.base.graph.reconstruct, driver.base.graph.SharedGeometry, driver.checker.verify
        with self.assertRaisesRegex(RuntimeError, "injected"):
            with driver.capture_rebuild():raise RuntimeError("injected")
        self.assertEqual((driver.base.graph.reconstruct, driver.base.graph.SharedGeometry, driver.checker.verify), old)

    def test_capture_never_marks_failed_verification_as_success(self):
        with mock.patch.object(driver.checker, "verify", side_effect=ValueError("invalid proof")) as original:
            with driver.capture_rebuild() as captured:
                with self.assertRaisesRegex(ValueError, "invalid proof"):
                    driver.checker.verify({}, {}, None, None, None, None, None, None)
                self.assertNotIn("report", captured)
            self.assertIs(driver.checker.verify, original)


if __name__ == "__main__":unittest.main()
