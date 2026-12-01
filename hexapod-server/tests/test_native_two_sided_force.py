#!/usr/bin/env python3
"""Two-sided force proof controls; no constant-density shortcut or new bounds."""
from fractions import Fraction as F
import json
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_two_sided_force_transport as t


def integrate_product(a,b):
    return sum(x*y/F(i+j+1) for i,x in enumerate(a) for j,y in enumerate(b))


class ForceTransportTests(unittest.TestCase):
    def test_exact_remainder_coefficients(self):
        x = t.remainders(45,F(1269,1000),356,F(1,200))
        self.assertEqual(x["one_sided"],45*F(1269,1000)*F(1,200)**2/2)
        self.assertLess(x["symmetric"],x["one_sided"])
        self.assertEqual(t.remainders(45,0,0,F(1,200))["symmetric"],0)

    def test_curvature_cost_cannot_be_silently_dropped(self):
        x = t.remainders(45,1,10000,F(1,200))
        self.assertGreater(x["symmetric"],x["one_sided"])

    def test_nonconstant_density_continuous_rotation_exact_integration(self):
        # R is a true constant-rate SO(2) rotation; force varies within the
        # cell. Integrate exact rational Taylor polynomials and enclose the
        # trigonometric remainder instead of accepting sampled extrema.
        angle,duration = F(1,100),F(1,200)
        cosine = [(-1)**(k//2)*angle**k/F(math.factorial(k)) if k%2 == 0 else F(0) for k in range(11)]
        sine = [(-1)**((k-1)//2)*angle**k/F(math.factorial(k)) if k%2 else F(0) for k in range(11)]
        truncation = angle**11/F(math.factorial(11))
        for fx,fy,fz in (([F(2),F(-4)],[F(3)],F(9)),
                         ([F(-3),F(6)],[F(2),F(-4)],F(10)),
                         ([F(1)],[F(-1)],F(8))):
            density_cap = sum(abs(v) for v in fx+fy)+abs(fz)  # Valid L1 outer cap.
            exact_x = duration*(integrate_product(cosine,fx)-integrate_product(sine,fy))
            exact_y = duration*(integrate_product(sine,fx)+integrate_product(cosine,fy))
            fx_int,fy_int = duration*integrate_product(fx,[1]),duration*integrate_product(fy,[1])
            ct,st = sum(cosine),sum(sine)
            center_x = ((1+ct)*fx_int-st*fy_int)/2
            center_y = (st*fx_int+(1+ct)*fy_int)/2
            error = 2*duration*density_cap*truncation
            norm = t.l.m.sqrt_endpoint((exact_x-center_x)**2+(exact_y-center_y)**2,True)+error
            bound = t.remainders(density_cap,angle/duration,0,duration)["symmetric"]
            self.assertLessEqual(norm,bound)
        # A zero sensor-axis mean does not imply zero rotated impulse.
        self.assertNotEqual(integrate_product(sine,[F(2),F(-4)]),0)

    def test_unknown_or_invalid_derivative_never_defaults(self):
        for x in (-1,float("nan"),True):
            with self.assertRaises(ValueError):t.remainders(45,x,1,.005)
        with self.assertRaises(ValueError):t.remainders(45,1,1,0)

    def test_hook_class_restored_after_failure(self):
        before = t.original.AngularHook
        def fail():raise RuntimeError("deliberate failure")
        with self.assertRaisesRegex(RuntimeError,"deliberate"):
            t.build_augmented(fail)
        self.assertIs(t.original.AngularHook,before)


def solver_challenge():
    import test_native_historical_conditioning as source
    from support import native_small_angle_lift as lift
    rows = []
    for nonzero in (False,True):
        context,frames,attitudes,model,forces,sources,packets = source.fixture(nonzero,3)
        source.history.packet_admissions(source.history.canonical(context,frames),packets)
        actual = (F(1,1000),F(-1,500),F(1,1000)) if nonzero else (F(0),)*3
        box = lift.rounded_box(-lift.radius(F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"])),
                               lift.radius(F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"])))
        fixed = source.temporal_source.consistency_witness(sources);seen = set()
        def witness(program,state,frame):
            fixed(program,state,frame)
            for variable,bounds in enumerate(program.bounds):
                if bounds == box and variable not in seen:
                    value = actual[len(seen)%3];seen.add(variable)
                    program.row({variable:1},lift.rounded_box(value,value))
        build = lambda:source.history.build(context,frames,attitudes,model,forces,30,source.norm.NormProgram,witness=witness)
        normal,current,_ = build();seen.clear()
        p,after,diagnostics = t.build_augmented(build)
        if p.bounds != normal.bounds or p.rows[:len(normal.rows)] != normal.rows or current != after:
            raise ValueError("force transport changed old bounds or rows")
        p.solve({current[0]:1})
        if len(seen) != 3*(4*len(frames)+1):raise ValueError("known acquisition errors not fixed")
        rows.append({"nonzero_error":nonzero,"known_continuous_source_consistent":True,
                     "old_row_prefix_identical":True,"transport":diagnostics["two_sided_force_transport"]})
    return {"kind":"two_sided_force_analytic_source_controls_not_qualification","results":rows,
            "control_admission":False,"physical_operations":False}


if __name__ == "__main__":
    if "--solver-challenge" in sys.argv:print(json.dumps(solver_challenge(),allow_nan=False))
    else:unittest.main()
