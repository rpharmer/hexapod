#!/usr/bin/env python3
"""Shared moment necessity, impossible joint covariance and adapter contracts."""
import copy
from fractions import Fraction as F
import itertools
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_shared_moment_psd as psd
import audit_native_shared_moments as driver
import check_native_shared_moments as checker
import inspect_native_relaxed_extrema as inspector


class Toy:
    def __init__(self):
        self.bounds = [(-1,1)]*5+[(-1,1)]*6
        self.rows = [({0:1},(-1,1))]
        self.angle_groups = {0:{"variables":[0,1,2],"radius":F(1)}}
    def variable(self,box):
        self.bounds.append(box);return len(self.bounds)-1
    def row(self,entries,box):self.rows.append((entries,box))


def setup():
    p = Toy();raw = {tuple(sorted((i,y))):5+3*(y-3)+i for y in (3,4) for i in range(3)}
    moments = psd.Moments(p,raw)
    selected = {"angle":(0,1,2),"radius":F(1),"scalars":[3,4],"selection_score":0.}
    block = moments.block(selected)
    return p,raw,moments,block


def physical_values(p,moments,raw,c,y):
    point = [*c,*y,*[ci*yi for yi in y for ci in c]]+[F(0)]*(len(p.bounds)-11)
    for var,(source,mid,radius) in moments.sources.items():point[var] = (point[source]-mid)/radius
    for (left,right),var in moments.products.items():point[var] = point[left]*point[right]
    return point


def satisfied(row,point):
    entries,(lo,hi) = row
    value = sum(F(v)*point[k] for k,v in entries.items())
    return F(lo) <= value <= F(hi)


class MomentTests(unittest.TestCase):
    def test_all_rows_and_psd_planes_preserve_rational_physical_assignments(self):
        p,raw,moments,block = setup();old = p.rows[:1]
        count = 0
        for c in itertools.product((F(-1),F(0),F(1)),repeat=3):
            if sum(ci*ci for ci in c) > 1:continue
            for y in itertools.product((F(-1),F(0),F(1)),repeat=2):
                point = physical_values(p,moments,raw,c,y)
                self.assertTrue(all(satisfied(row,point) for row in p.rows))
                for direction in ((1,2,-1,3,-2,1),(0,1,0,0,-1,0),(1,0,0,0,0,0)):
                    self.assertTrue(satisfied(psd.psd_plane(block,direction,p.bounds),point))
                    count += 1
        self.assertEqual(p.rows[:1],old);self.assertGreater(count,100)

    def test_joint_angle_budget_rejects_two_individually_legal_product_vectors(self):
        p,_,_,block = setup();point = [F(0)]*len(p.bounds)
        for i in range(5):point[block["products"][i,i]] = F(1,2) if i < 2 else (0 if i == 2 else 1)
        point[block["products"][0,3]] = 1
        point[block["products"][1,4]] = 1
        self.assertEqual(sum(point[block["products"][i,i]] for i in range(3)),1)
        row = psd.psd_plane(block,(0,1,0,0,-1,0),p.bounds)
        self.assertFalse(satisfied(row,point))

    def test_centered_normalization_and_recorded_products_keep_exact_identity(self):
        p,raw,_,_ = setup();p.bounds[3] = (-2,4)
        moments = psd.Moments(p,raw)
        c = moments.normalize(0,0,1);y = moments.normalize(3,1,3);product = moments.product(c,y)
        point = [F(0)]*len(p.bounds);point[0] = F(1,2);point[3] = 2;point[5] = 1
        point[c] = F(1,2);point[y] = F(1,3);point[product] = F(1,6)
        self.assertTrue(satisfied(p.rows[-1],point))
        point[product] = F(2,3);self.assertFalse(satisfied(p.rows[-1],point))

    def test_no_integrated_covariance_binding_is_fabricated(self):
        p = Toy();moments = psd.Moments(p,{})
        x = moments.normalize(0,0,1);y = moments.normalize(3,0,1)
        before = len(p.rows);moments.product(x,y)
        # Only the five point-product hull rows, no equality to a raw integral.
        self.assertEqual(len(p.rows)-before,5)

    def test_deterministic_selection_under_record_order_permutation(self):
        p,raw,_,_ = setup();primal = [[0.]*11]
        first = psd.choose_blocks(p,raw,primal,8)
        second = psd.choose_blocks(p,dict(reversed(list(raw.items()))),primal,8)
        self.assertEqual(first,second);self.assertEqual(len(first),1)

    def test_normalization_and_product_nodes_are_shared(self):
        p,raw,moments,block = setup();before = len(p.bounds)
        second = moments.block(block["selection"])
        self.assertEqual(block,second);self.assertEqual(len(p.bounds),before)

    def test_pilot_budgets_are_bounded(self):
        for blocks,rounds in ((0,2),(9,1),(1,3),(1,-1)):
            with self.assertRaises(ValueError):psd.Kernel(blocks,rounds)

    def test_scoped_driver_restored_after_failure(self):
        old,doc,argv = driver.workflow.cuts,driver.workflow.__doc__,sys.argv
        with patch.object(sys,"argv",["pilot","--extrema-json","/var/tmp/never-written-moment-test.json"]):
            with patch.object(driver.workflow,"main",side_effect=RuntimeError("deliberate")):
                with self.assertRaises(RuntimeError):driver.main()
        self.assertIs(driver.workflow.cuts,old);self.assertEqual(driver.workflow.__doc__,doc)
        self.assertIs(sys.argv,argv)

    def test_export_validator_rejects_identity_dimension_and_authority_changes(self):
        p,raw,moments,block = setup()
        common = {"source_and_input_sha256":{},"sequence":1,"source_trace_sha256":"0"*64,
                  "query_us_unchanged":1,"attitude_error_factor":"1"}
        report = {**common,"kind":checker.KIND,"status":checker.STATUS,"control_admission":False,
                  "added":{"block_limit":1,"separation_round_limit":1}}
        bundle = {**common,"schema_version":1,"kind":"guarded_relaxed_extrema_and_shared_moments_not_physical_witness",
            "nonlinear_feasibility_proved":False,"control_admission":False,"physical_operations":False,
            "baseline_variable_bounds":p.bounds[:11],"final_bounds":p.bounds,
            "baseline_objective_order":["x_min","x_max","y_min","y_max"],
            "baseline_numerical_primals":[[0.]*11 for _ in range(4)],
            "final_numerical_primals":[{"values":[0.]*len(p.bounds)} for _ in range(4)],
            "point_product_bindings":[[x,y,z] for (x,y),z in raw.items()],
            "normalization_bindings":[[v,x,psd.rational(m),psd.rational(r)] for v,(x,m,r) in moments.sources.items()],
            "blocks":[{"variables":block["variables"],"products":[[i,j,k] for (i,j),k in block["products"].items()]}],
            "separation_rounds":[{"round":0}]}
        self.assertEqual(checker.validate_bundle(report,bundle)["shared_blocks"],1)
        for change in (lambda b:b.update(control_admission=True),lambda b:b.update(sequence=2),
                       lambda b:b["baseline_numerical_primals"][0].pop(),
                       lambda b:b["point_product_bindings"].append(b["point_product_bindings"][0]),
                       lambda b:b["final_bounds"].__setitem__(0,(-2,2)),
                       lambda b:b["final_numerical_primals"][0]["values"].__setitem__(0,float("nan"))):
            altered = copy.deepcopy(bundle);change(altered)
            with self.assertRaises(ValueError):checker.validate_bundle(report,altered)

    def test_consistency_census_only_checks_finite_scalar_products(self):
        p,raw,moments,_ = setup()
        point = physical_values(p,moments,raw,(F(1,2),0,0),(F(1,2),F(-1,2)))
        bindings = [[x,y,z] for (x,y),z in raw.items()]
        angles = [{"variables":[0,1,2],"radius_exact":["1","1"]}]
        result = inspector.point_census(point,p.bounds,bindings,angles)
        self.assertEqual(result["nonzero_point_product_discrepancies"],0)
        point[5] += F(1,4)
        self.assertEqual(inspector.point_census(point,p.bounds,bindings,angles)["nonzero_point_product_discrepancies"],1)
        # No point-product bindings => do not invent products from integral IDs.
        self.assertEqual(inspector.point_census(point,p.bounds,[],angles)["point_products_tested"],0)


def solver_challenge(kernel_factory=None):
    import test_native_historical_conditioning as source
    from support import native_small_angle_lift as lift
    results = []
    for nonzero in (False,True):
        context,frames,attitudes,model,forces,sources,packets = source.fixture(nonzero,3)
        fixed = source.temporal_source.consistency_witness(sources);seen = set()
        actual = (F(1,1000),F(-1,500),F(1,1000)) if nonzero else (F(0),)*3
        radius = lift.radius(F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"]))
        box = lift.rounded_box(-radius,radius)
        def witness(p,state,frame):
            fixed(p,state,frame)
            for var,bounds in enumerate(p.bounds):
                if bounds == box and var not in seen:
                    value = actual[len(seen)%3];seen.add(var)
                    p.row({var:1},lift.rounded_box(value,value))
        build = lambda:source.history.build(context,frames,attitudes,model,forces,30,source.norm.NormProgram,witness=witness)
        normal,current,_ = build();seen.clear();kernel = kernel_factory() if kernel_factory else psd.Kernel(2,1)
        (p,cur,_),records = kernel.build_recorded(build)
        if p.rows != normal.rows or p.bounds != normal.bounds or cur != current:raise ValueError("recording changed source")
        p.apply_cuts();cuts = kernel.rows(p,records,"pairs")
        for var in current:
            for sign in (1,-1):
                p.solve({var:1},sign);kernel.census(cuts,p.h.getSolution().col_value)
        added = kernel.apply(p,cuts);_,info = p.solve({current[0]:1})
        if "numerical_status" in info and info["numerical_status"] != "Solved":
            raise ValueError("analytical continuous source conic oracle did not solve")
        results.append({"nonzero_error":nonzero,"continuous_source_consistent":True,"added":added,
                        "control_admission":False})
    return {"kind":"shared_moment_analytic_controls_not_qualification","results":results,"physical_operations":False}


if __name__ == "__main__":
    if "--solver-challenge" in sys.argv:print(json.dumps(solver_challenge(),allow_nan=False))
    else:unittest.main()
