#!/usr/bin/env python3
"""Changed-contract isolation and conservative nested fallback controls."""
import copy
from fractions import Fraction as F
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import audit_native_calibrated_history as c
import check_native_calibrated_history as independent
import audit_native_alias_calibration as alias


class CalibratedHistoryTests(unittest.TestCase):
    def test_no_other_parameter_or_geometry_changed(self):
        model = {"attitude_base_error_rad":.004,"reference_angle_error_rad":.001,
                 "imu_mount_angle_error_rad":.001,"camera_mount_angle_error_rad":.001,
                 "geometry":{"origin":[.1,.2,.3]},"force_error":.01}
        before = copy.deepcopy(model)
        for factor in (F(1,2),F(1,4)):
            changed = c.hypothesis(model,factor)
            self.assertEqual(changed["attitude_base_error_rad"],float(F(.004)*factor))
            changed["attitude_base_error_rad"] = model["attitude_base_error_rad"]
            self.assertEqual(changed,model)
        self.assertEqual(before,model)

    def test_no_adaptive_widening_or_zero_error_oracle(self):
        for factor in (F(0),F(1),F(3,4),F(2)):
            with self.assertRaises(ValueError):c.hypothesis({"attitude_base_error_rad":.004},factor)

    def test_broader_model_interval_remains_a_necessary_bound(self):
        result = {"axes":[{"enclosure":[-.1,.2]},{"enclosure":[-.3,.3]}]}
        before = copy.deepcopy(result)
        self.assertEqual(c.nested_intervals(result,[[-.2,.1],[-.2,.1]]),[[-.1,.1],[-.2,.1]])
        self.assertEqual(result,before)

    def test_incompatible_source_not_claimed_as_calibrated(self):
        proof = {"full_packet_motion_contract_certified":True,"zero_injected_noise_point_source_only":True,
            "observer_invoked":False,"control_admission":False,
            "numerical_plus_time_residual_norm_bounds":{"attitude_angle_rad":.0025}}
        self.assertFalse(c.calibration.compatible(proof,.002))
        self.assertTrue(c.calibration.compatible(proof,.004))

    def test_independent_body_reference_quaternion_scale_and_sign(self):
        knot = {"quaternion":[1.,0.,0.,0.],"velocity":[.1,-.2,.3]}
        expected = independent.body_velocity(knot)
        knot["quaternion"][0] = -2.
        self.assertEqual(independent.body_velocity(knot),expected)
        knot["quaternion"] = [0.,0.,0.,1.]
        rotated = independent.body_velocity(knot)
        self.assertEqual(rotated,[-expected[0],-expected[1],expected[2]])

    def test_exact_polynomial_reference_between_knots(self):
        first = {"time_us":0,"position":[0.,0.,0.],"velocity":[.1,0.,0.],"acceleration":[0.,0.,0.],
                 "quaternion":[1.,0.,0.,0.],"omega":[0.,0.,0.],"alpha":[0.,0.,0.]}
        second = copy.deepcopy(first);second.update(time_us=10000,position=[.001,0.,0.])
        actual = independent.at([first,second],5001)
        self.assertLess(abs(float(actual[0])-.1),1e-15)
        self.assertEqual(actual[1:],[0,0])
        with self.assertRaises(ValueError):independent.at([first,second],10001)

    def test_named_alias_recheck_does_not_claim_uniqueness(self):
        rows = alias.compare([.004,.002,.001])
        self.assertFalse(rows[0]["this_recorded_pair_excluded_by_attitude_spread"])
        self.assertTrue(rows[1]["this_recorded_pair_excluded_by_attitude_spread"])
        self.assertTrue(rows[2]["this_recorded_pair_excluded_by_attitude_spread"])
        self.assertGreater(alias.radius_requirement(),F(.0038))

    def test_checker_targets_fixed_local_not_rotating_body_axes(self):
        knot = {"time_us":0,"quaternion":[0.,0.,0.,1.],"velocity":[.1,0.,0.]}
        report = {"kind":"calibrated_historical_conditioning_pilot_not_qualification","control_admission":False,
            "source_trace_sha256":"source","query_us_unchanged":0,"sequence":1,
            "results":[{"status":"hypothetical_conditional_outer_bound_not_qualification",
                        "original_source_compatible":True,"attitude_error_factor":"1/4",
                        "combined_enclosure":[[.09,.11],[-.001,.001]]}]}
        closure = {"source_trace_sha256":"source","export_payload_sha256":"payload"}
        with patch.object(independent.motion,"load_verified_motion",return_value=(
                {"source_trace_sha256":"source"},[knot],[],{"payload_sha256":"payload"})):
            result = independent.check(report,b"",b"",closure)
            self.assertEqual(result["schema_version"],2)
            self.assertIn("reference_local_velocity_exact",result)
            report["results"][0]["combined_enclosure"][0] = [-.11,-.09]
            with self.assertRaisesRegex(ValueError,"source excluded"):
                independent.check(report,b"",b"",closure)


def solver_challenge():
    import test_native_historical_conditioning as source
    from support import native_small_angle_lift as lift
    rows = []
    for nonzero in (False,True):
        for factor in (F(1,2),F(1,4)):
            context,frames,attitudes,model,forces,sources,packets = source.fixture(False,4)
            actual = (F(1,4000),F(-1,2000),F(1,4000)) if nonzero else (F(0),)*3
            for frame in frames:
                for node in frame["nodes"]:
                    q = sources[frame["sequence"]][0](node["time_us"])[0]
                    v = tuple(-x/2 for x in actual);cross = lift.cross(q[1:],v)
                    observed = (q[0]-lift.dot(q[1:],v),
                                *(q[0]*v[k]+q[k+1]+cross[k] for k in range(3)))
                    attitudes[node["attitude_source"]["sequence"]]["values"][:4] = observed
            changed = c.hypothesis(model,factor)
            if sum(x*x for x in actual) > F(changed["attitude_base_error_rad"])**2:
                raise ValueError("nonzero control outside its declared calibration hypothesis")
            base_witness = source.temporal_source.consistency_witness(sources)
            box = lift.rounded_box(-lift.radius(F(changed["attitude_base_error_rad"])+F(changed["reference_angle_error_rad"])),
                                   lift.radius(F(changed["attitude_base_error_rad"])+F(changed["reference_angle_error_rad"])))
            seen = set()
            def witness(program,state,frame):
                base_witness(program,state,frame)
                for variable,bounds in enumerate(program.bounds):
                    if bounds == box and variable not in seen:
                        value = actual[len(seen)%3];seen.add(variable)
                        program.row({variable:1},lift.rounded_box(value,value))
            c.history.packet_admissions(c.history.canonical(context,frames),packets)
            program,current,_ = c.history.build(context,frames,attitudes,changed,forces,30,c.norm.NormProgram,witness=witness)
            program.solve({current[0]:1})
            if len(seen) != 3*(4*len(frames)+1):raise ValueError("calibrated acquisition sharing changed")
            rows.append({"nonzero_error":nonzero,"factor":str(factor),"exact_analytical_source_consistent":True})
    return {"kind":"calibrated_history_analytical_source_controls_not_qualification","rows":rows,
            "control_admission":False,"physical_operations":False}


if __name__ == "__main__":
    if "--solver-challenge" in sys.argv:print(json.dumps(solver_challenge(),allow_nan=False))
    else:unittest.main()
