#!/usr/bin/env python3
"""Exact projected-hull necessity, impossible-corner and instrumentation controls."""
import copy
from fractions import Fraction as F
import itertools
import json
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_projected_product_cuts as cuts


class Toy:
    def __init__(self, scalar=(-2,3)):
        self.bounds = [(-1,1)]*3+[scalar]+[(-3,3)]*3
        self.rows = [({3:1},scalar)]
        self.angle_groups = {0:{"variables":[0,1,2],"radius":F(1)}}
    def row(self,entries,bounds):self.rows.append((entries,bounds))


def satisfied(row,values):
    entries,(lo,hi) = row
    total = sum(v*F(values[k]) for k,v in entries.items())
    return F(lo) <= total <= F(hi)


class ProjectedProductsTests(unittest.TestCase):
    def test_exact_rational_ball_lattice_preserved(self):
        family = {"angle":(0,1,2),"scalar":3,"products":(4,5,6),"radius":F(1)}
        checked = 0
        for scalar_bounds in ((-2,3),(0,2),(-3,0),(1,1)):
            p = Toy(scalar_bounds)
            max_product = max(abs(x) for x in scalar_bounds)
            p.bounds[4:] = [(-max_product,max_product)]*3
            rows = [row for d in cuts.directions("mixed") for row in cuts.projected_rows(p.bounds,family,d)]
            for point in itertools.product(range(-2,3),repeat=3):
                c = tuple(F(x,2) for x in point)
                if sum(x*x for x in c) > 1:continue
                for y in (F(scalar_bounds[0]),sum(map(F,scalar_bounds))/2,F(scalar_bounds[1])):
                    values = [*c,y,*(x*y for x in c)]
                    self.assertTrue(all(satisfied(row,values) for row in rows))
                    checked += len(rows)
        self.assertGreater(checked,10000)

    def test_separates_coordinate_hulls_corner_not_angle_corner(self):
        p = Toy((-1,1));records = {(k,3):4+k for k in range(3)}
        # c=0 lies inside the SAME ball; each zi=1 is allowed by its separate
        # scalar McCormick hull at y=0. Their joint vector cannot occur.
        point = [0,0,0,0,1,1,1]
        rows = cuts.rows(p,records)
        self.assertTrue(any(not satisfied((entry,box),point) for entry,box,_ in rows))
        self.assertGreater(cuts.census(rows,point)["violated_projected_rows"],0)

    def test_no_new_variables_no_old_row_replacement(self):
        p = Toy();before = copy.deepcopy((p.bounds,p.rows))
        result = cuts.apply(p,cuts.rows(p,{(k,3):4+k for k in range(3)}))
        self.assertEqual(result["new_variables"],0)
        self.assertEqual(p.bounds,before[0]);self.assertEqual(p.rows[:1],before[1])
        self.assertEqual(result["added_rows"],24)

    def test_incomplete_product_and_integrated_covariance_not_invented(self):
        p = Toy();before = copy.deepcopy(p.rows)
        self.assertEqual(cuts.families(p,{(0,3):4,(1,3):5}),[])
        self.assertEqual(cuts.rows(p,{}),[])
        cuts.apply(p,[]);self.assertEqual(p.rows,before)

    def test_direction_set_is_bounded_and_sign_canonical(self):
        for mode,count in (("pairs",6),("mixed",10)):
            rows = cuts.directions(mode)
            self.assertEqual(len(set(rows)),count)
            self.assertTrue(all(next(x for x in row if x) == 1 for row in rows))
        with self.assertRaises(ValueError):cuts.directions("adaptive-fitted")

    def test_registry_restored_on_exception(self):
        original = cuts.original.MomentRegistry
        def fail():raise RuntimeError("deliberate builder failure")
        with self.assertRaisesRegex(RuntimeError,"deliberate"):
            cuts.build_recorded(fail)
        self.assertIs(cuts.original.MomentRegistry,original)

    def test_scalar_product_identity_order_and_duplicate_canonical(self):
        p = Toy();records = {(3,k):4+k for k in range(3)}
        self.assertEqual(len(cuts.families(p,records)),1)
        first = cuts.rows(p,records)
        self.assertEqual(first,cuts.rows(p,dict(reversed(list(records.items())))))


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
        normal,current,_ = build()
        seen.clear()  # Independent analytical witness state for the second graph.
        (p,recorded_current,_),records = cuts.build_recorded(build)
        if p.rows != normal.rows or p.bounds != normal.bounds or current != recorded_current:
            raise ValueError("moment recording changed known source equations")
        p.apply_cuts();family_rows = cuts.rows(p,records,"mixed")
        added = cuts.apply(p,family_rows)
        p.solve({current[0]:1})
        if len(seen) != 3*(4*len(frames)+1):raise ValueError("known acquisition errors were not fixed")
        rows.append({"nonzero_error":nonzero,"known_continuous_source_consistent":True,
                     "recording_exactly_preserves_equations":True,"added":added})
    return {"kind":"projected_product_exact_source_controls_not_qualification","results":rows,
            "control_admission":False,"physical_operations":False}


if __name__ == "__main__":
    if "--solver-challenge" in sys.argv:print(json.dumps(solver_challenge(),allow_nan=False))
    else:unittest.main()
