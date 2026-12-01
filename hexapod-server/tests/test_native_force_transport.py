#!/usr/bin/env python3
"""Necessary force-transport controls; stdlib, no numeric solver dependency."""
from fractions import Fraction as F
from pathlib import Path
from types import SimpleNamespace
from unittest import mock
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_force_transport as force


class ForceTransportTests(unittest.TestCase):
    def test_no_rotation_has_only_observation_error(self):
        radii, defect = force.radii(F(1, 200), 0, 0, 45, [0, 0], F(1, 100000))
        self.assertEqual(defect, 0)
        self.assertEqual(radii, [F(1, 100000)]*2)

    def test_full_row_change_recovers_existing_two_endpoint_radius(self):
        h, W, A, B, e = F(1, 200), F(13, 10), F(357), F(45), F(1, 100000)
        radii, defect = force.radii(h, W, A, B, [W*h]*2, e)
        expected = W*B*h*h/4+(A+W*W)*B*h**3/12+e
        self.assertEqual(radii, [expected]*2)
        self.assertEqual(defect, (A+W*W)*B*h**3/12)

    def test_signed_row_changes_sharpen_coordinates_without_lowering_caps(self):
        h = F(1, 200)
        new, defect = force.radii(h, 2, 400, 45, [h/4, h], F(1, 100000))
        old, _ = force.radii(h, 2, 400, 45, [2*h]*2, F(1, 100000))
        self.assertLess(new[0], new[1]);self.assertLess(new[1], old[1])
        self.assertGreater(defect, 0)

    def test_unobserved_force_covariance_is_not_omitted(self):
        # f(t)=B sign(t-h/2) and a linear coefficient whose endpoint
        # difference is d: integral f=0, covariance=d*B*h/4, NOT zero.
        h, B, d = F(1, 200), F(45), F(1, 1000)
        radii, _ = force.radii(h, 1, 0, B, [d, d], 0)
        self.assertGreaterEqual(radii[0], d*B*h/4)

    def test_interpolation_defect_cannot_be_removed_when_endpoints_agree(self):
        radii, defect = force.radii(F(1, 200), 1, 400, 45, [0, 0], 0)
        self.assertEqual(radii, [defect]*2)
        self.assertGreater(defect, 0)

    def test_invalid_domains_fail_closed(self):
        cases = [(0, 1, 1, 1, [0, 0], 0), (1, -1, 1, 1, [0, 0], 0),
                 (1, 1, -1, 1, [0, 0], 0), (1, 1, 1, -1, [0, 0], 0),
                 (1, 1, 1, 1, [-1, 0], 0), (1, 1, 1, 1, [2, 0], 0),
                 (1, 1, 1, 1, [0], 0), (1, 1, 1, 1, [0, 0], -1)]
        for args in cases:
            with self.subTest(args=args), self.assertRaises(ValueError):force.radii(*args)

    def test_timestep_changes_scale_terms_with_their_units(self):
        # row change itself scales with h; covariance is O(h^2), not O(h).
        for h in (F(1, 120), F(1, 240), F(1, 480)):
            r, d = force.radii(h, 2, 400, 45, [2*h]*2, 0)
            self.assertEqual((r[0]-d)/h**2, F(45, 2))
            self.assertEqual(d/h**3, F(404*45, 12))

    def test_numeric_point_violation_is_exact_but_not_history_exclusion(self):
        p = SimpleNamespace(bounds=[(-1, 1), (-1, 1)],
                            rows=[({0: 1}, (-1, 1)), ({0: 1, 1: -1}, (F(-1, 10), F(1, 10)))])
        self.assertEqual(force.proposal_violations(p, 1, [F(1, 4), F(1, 4)]), [])
        self.assertEqual(force.proposal_violations(p, 1, [F(1, 4), 0]),
                         [{"row": 1, "outside_by": .15}])
        with self.assertRaises(ValueError):force.proposal_violations(p, 1, [0])

    def fixture(self):
        p = SimpleNamespace(bounds=[(-1, 1)]*8+[(0, 0)]*6, rows=[])
        p.row = lambda row, bounds: p.rows.append((row, bounds))
        nodes = [{"time_us": t, "attitude_source": {"earliest_end_us": t, "latest_end_us": t}}
                 for t in (0, 5000)]
        state = {"IMU": [[0, 1], [2, 3]], "endpoint": [4, 5], "lever": [[6, 7]]*2}
        def get(source, *args):return (8, 9, 10) if source["earliest_end_us"] == 0 else (11, 12, 13)
        hook = SimpleNamespace(frame={"nodes": nodes}, recorded_state=state,
            force=[{"start_us": 0, "end_us": 5000, "sensor_axis_integral_mps": [0, 0, F(1, 20)]}],
            registry=SimpleNamespace(get=get, bound=F(1, 200)), context={})
        c = {"flow_start_us": 0, "end_us": 5000,
             "model": {"accelerometer_bias_sensor": [0, 0, 0], "bias_norm_error_mps2": F(1, 500)}}
        limits = {"angular_speed": 1, "angular_acceleration": 400, "force_norm": 45}
        geo = SimpleNamespace(q={t: {"values": [1, 0, 0, 0]} for t in (0, 5000)})
        transport = SimpleNamespace(difference=lambda *args: [[force.I() for _ in range(3)] for _ in range(3)])
        return p, hook, c, limits, geo, transport

    def test_append_reuses_absolute_IMU_origins_and_retains_baseline(self):
        p, hook, c, limits, geo, transport = self.fixture()
        p.row({0: 1}, (-1, 1)); before = list(p.rows)
        with mock.patch.object(force.w, "Geometry", return_value=geo), \
             mock.patch.object(force.signed, "Transport", return_value=transport):
            result = force.append(p, c, limits, {"hooks": [hook]})
        self.assertEqual(p.rows[:1], before);self.assertEqual(len(p.bounds), 14)
        self.assertEqual(result["added_rows"], 2)
        self.assertEqual({k: v for k, v in p.rows[1][0].items() if k < 8 and v}, {2: 1, 0: -1})
        self.assertEqual({k: v for k, v in p.rows[2][0].items() if k < 8 and v}, {3: 1, 1: -1})
        self.assertEqual(p.rows[1][0][9], -F(1, 40))
        self.assertEqual(p.rows[1][0][12], -F(1, 40))
        self.assertEqual(result["new_graph_variables"], 0)
        self.assertTrue(result["within_cell_covariance_retained"])

    def test_duplicate_force_interval_rejected(self):
        p, hook, c, limits, geo, transport = self.fixture();hook.force *= 2
        with mock.patch.object(force.w, "Geometry", return_value=geo), \
             mock.patch.object(force.signed, "Transport", return_value=transport):
            with self.assertRaisesRegex(ValueError, "duplicate force"):
                force.append(p, c, limits, {"hooks": [hook]})

    def test_non_acquisition_endpoint_rejected(self):
        p, hook, c, limits, geo, transport = self.fixture()
        hook.frame["nodes"][1]["attitude_source"]["earliest_end_us"] = 4999
        with mock.patch.object(force.w, "Geometry", return_value=geo), \
             mock.patch.object(force.signed, "Transport", return_value=transport):
            with self.assertRaisesRegex(ValueError, "retimed"):
                force.append(p, c, limits, {"hooks": [hook]})


if __name__ == "__main__":unittest.main()
