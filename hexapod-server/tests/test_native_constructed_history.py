#!/usr/bin/env python3
"""Continuous-history construction/checker contracts, no numerical packages."""
import ast
import copy
from fractions import Fraction as F
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_constructed_history as build
import check_native_constructed_history as check
import verify_native_constructed_history as verify


def knots():
    return [{"time_us":t,"position":[.1*(t-1000000)*1e-6,0.,.14],"velocity":[.1,0.,0.],"acceleration":[0.,0.,0.],
             "raw_quaternion":[1.,0.,0.,0.],"raw_quaternion_dot":[0.,0.,0.,0.],"raw_quaternion_ddot":[0.,0.,0.,0.]}
            for t in (1000000,1005000,1010000)]


class HistoryTests(unittest.TestCase):
    def test_independent_exact_C2_powers_agree(self):
        a = build.exact_powers(knots());b = check.powers(knots())
        for row,(start,end,pc,qc,_) in zip(a,b):
            self.assertEqual((row["start_us"],row["end_us"]),(start,end))
            self.assertEqual((row["position"],row["orientation"]),(pc,qc))

    def test_derivative_values_at_unchanged_off_knot_time(self):
        _,_,pc,qc,dt = check.powers(knots())[0];u = F(1,3)
        for order in range(3):
            expected = build.evaluate(pc,u,dt,order)
            for value,actual in zip(expected,check.at(pc,check.m.I(u),dt)[order]):
                self.assertLessEqual(actual.lo,value);self.assertGreaterEqual(actual.hi,value)

    def test_validated_constant_velocity_flow_and_force_integrals(self):
        _,_,pc,qc,dt = check.powers(knots())[0]
        geometry = {"imu_origin_body_m":[.04,-.025,.04],"sonar_origin_body_m":[.02,-.01,.015],
                    "camera_origin_body_m":[.035,.01,.04],"gravity_mps2":9.80665,"range_bias_m":.005}
        flow,force,peaks = check.integrals(pc,qc,dt,geometry,1)
        # The exact endpoint datums define this curve; floating construction
        # of the position datum need not equal ideal .1*dt exactly.
        expected_velocity = F(knots()[1]["position"][0])/dt
        expected = expected_velocity*dt/(F(.14)+F(.04))
        self.assertLessEqual(flow[0].lo,expected);self.assertGreaterEqual(flow[0].hi,expected)
        self.assertLessEqual(force[2].lo,F(9.80665)*dt);self.assertGreaterEqual(force[2].hi,F(9.80665)*dt)
        self.assertEqual(peaks["angular_speed"],0)

    def test_force_quadrature_remainder_is_not_a_sampled_bound(self):
        self.assertEqual(check.quad.gauss_error(F(24),F(1,100),F(1,100)),F(1,100)**5/180)

    def test_constructor_does_not_import_reference_motion_implementation(self):
        forbidden = {"audit_native_source_closure","audit_native_motion_enclosure","check_native_preacquisition_errors",
                     "score_native_source_declaration"}
        for source in (Path(build.__file__),Path(build.__file__).parents[1]/"construct_native_retained_history.py"):
            tree = ast.parse(source.read_text())
            imports = [n.module for n in ast.walk(tree) if isinstance(n,ast.ImportFrom)]
            imports += [a.name for n in ast.walk(tree) if isinstance(n,ast.Import) for a in n.names]
            self.assertFalse(forbidden.intersection(imports))

    def test_duplicate_or_nonfinite_json_is_rejected(self):
        import tempfile
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"bad.json"
            for data in ('{"x":0,"x":1}','{"x":NaN}'):
                path.write_text(data)
                with self.assertRaises(ValueError):build.load(path)

    def test_frozen_scope_rejects_retimestamps_factor_dropping_and_changed_errors(self):
        frames = [{"sequence":i+1,"nodes":[{"time_us":1000000+20000*i}],
                   "latest_end_us":1020000+20000*i,"evaluated_us":1022000+20000*i} for i in range(8)]
        bundle = {"sequence":8,"source_trace_sha256":"0"*64,"attitude_error_factor":"1/4","query_us_unchanged":1162000}
        candidate = {**bundle,"kind":"sensor_constructed_retained_history_not_validated_or_qualified",
            "query_us":1162000,"end_us":1160000,"flow_start_us":1000000,"start_us":1000000,
            "selected_flow_sequences":list(range(1,9)),"geometry":{},"knots":knots(),"control_admission":False,
            "physical_operations":False,"truth_trajectory_read":False,"candidate_family_replaces_all_explanations":False}
        candidate["knots"][-1]["time_us"] = 1162000
        packet = {"geometry":{},"source_trace_sha256":"0"*64}
        self.assertTrue(verify.scope(candidate,bundle,frames,packet)["frozen_context_matches"])
        for mutate in (lambda c:c.update(query_us=1162001),lambda c:c.update(attitude_error_factor="1"),
                       lambda c:c["selected_flow_sequences"].pop(),lambda c:c.update(geometry={"changed":True}),
                       lambda c:c["knots"][0]["position"].__setitem__(0,float("nan")),
                       lambda c:c.update(control_admission=True)):
            changed = copy.deepcopy(candidate);mutate(changed)
            with self.assertRaises(ValueError):verify.scope(changed,bundle,frames,packet)


if __name__ == "__main__":unittest.main()
