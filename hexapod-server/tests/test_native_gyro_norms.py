#!/usr/bin/env python3
"""Same angular-vector bounds; analytic curves, box corners and restore checks."""
from fractions import Fraction as F
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_gyro_norm_constraints as g
import audit_native_gyro_norms as driver


def fixture():
    frame = {"sequence":1,"nodes":[{"time_us":1000000},{"time_us":1005000}],
             "angular_acceleration_bound_radps2":2.}
    state = {"gyro":[[0,1,2],[3,4,5]],"gyro_mean":[[6,7,8]]}
    model = {"attitude_rate_radps":1.}
    return [(frame,state,model)]


class GyroNormTests(unittest.TestCase):
    def test_lipschitz_curve_satisfies_all_same_ball_rows(self):
        rows = g.rows(None,fixture(),"mixed")
        dt = F(1,200)
        for velocity in ((F(0),F(0),F(0)),(F(1,5),F(-1,5),F(1,5))):
            for acceleration in ((F(1),F(1),F(1)),(F(-1),F(1),F(0))):
                right = [x+a*dt for x,a in zip(velocity,acceleration)]
                mean = [(x+y)/2 for x,y in zip(velocity,right)]
                values = [*velocity,*right,*mean]
                for entries,(lo,hi),_ in rows:
                    actual = sum(v*values[k] for k,v in entries.items())
                    self.assertLessEqual(lo,actual);self.assertLessEqual(actual,hi)

    def test_separates_simultaneous_axis_extremes(self):
        rows = g.rows(None,fixture())
        # Each component obeys the old 0.005 mean-endpoint allowance, but
        # the vector norm violates the SAME A*T/2 limit.
        point = [0.]*6+[.005]*3
        report = g.census(rows,point)
        self.assertGreater(report["by_relation"].get("mean_minus_start",0),0)

    def test_limits_and_mean_semantics_not_changed(self):
        records = fixture();relations = g.families(None,records)
        self.assertEqual(len(relations),6)
        self.assertEqual([x["radius"] for x in relations],[1,1,1,F(1,100),F(1,200),F(1,200)])
        self.assertEqual(records[0][0]["angular_acceleration_bound_radps2"],2.)

    def test_capture_restored_on_error(self):
        before = g.angular.AngularHook
        def fail():raise RuntimeError("deliberate")
        with self.assertRaises(RuntimeError):g.build_recorded(fail)
        self.assertIs(g.angular.AngularHook,before)

    def test_explicit_workflow_adapter_restored_on_error(self):
        before = driver.workflow.cuts
        with patch.object(driver.workflow,"main",side_effect=RuntimeError("deliberate")):
            with self.assertRaises(RuntimeError):driver.main()
        self.assertIs(driver.workflow.cuts,before)


def solver_challenge():
    import test_native_historical_conditioning as source
    from support import native_small_angle_lift as lift
    results = []
    for nonzero in (False,True):
        context,frames,attitudes,model,forces,sources,packets = source.fixture(nonzero,3)
        actual = (F(1,1000),F(-1,500),F(1,1000)) if nonzero else (F(0),)*3
        bound = lift.radius(F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"]))
        box = lift.rounded_box(-bound,bound)
        fixed = source.temporal_source.consistency_witness(sources);seen = set()
        def witness(program,state,frame):
            fixed(program,state,frame)
            for variable,bounds in enumerate(program.bounds):
                if bounds == box and variable not in seen:
                    value = actual[len(seen)%3];seen.add(variable)
                    program.row({variable:1},lift.rounded_box(value,value))
        build = lambda:source.history.build(context,frames,attitudes,model,forces,30,source.norm.NormProgram,witness=witness)
        normal,current,_ = build();seen.clear()
        (p,recorded_current,_),records = g.build_recorded(build)
        if p.rows != normal.rows or p.bounds != normal.bounds or recorded_current != current:
            raise ValueError("gyro recording changed original equations")
        p.apply_cuts();added = g.apply(p,g.rows(p,records,"mixed"))
        p.solve({current[0]:1})
        if len(seen) != 3*(4*len(frames)+1):raise ValueError("known acquisition errors not fixed")
        results.append({"nonzero_error":nonzero,"known_continuous_source_consistent":True,"added":added})
    return {"kind":"same_gyro_norm_analytic_source_controls_not_qualification","results":results,
            "control_admission":False,"physical_operations":False}


if __name__ == "__main__":
    if "--solver-challenge" in sys.argv:print(json.dumps(solver_challenge(),allow_nan=False))
    else:unittest.main()
