#!/usr/bin/env python3
"""E30 independent rational rotation/moment challenges; never an estimator.

The cancellation screen tests algebraic dependency, not robot velocity or
qualification. HiGHS is optional and used only by --self-test-solver.
"""
import argparse
import copy
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path

from support import native_small_angle_lift as l


class RationalProgram:
    def __init__(self):
        self.bounds, self.rows = [], []

    def variable(self, bounds):
        self.bounds.append(bounds)
        return len(self.bounds)-1

    def row(self, entries, bounds):
        self.rows.append((entries, bounds))


def contained(program, values):
    return all(F(lo) <= value <= F(hi) for value, (lo, hi) in zip(values, program.bounds)) and all(
        F(lo) <= sum((F(c)*values[k] for k, c in row.items()), F(0)) <= F(hi) for row, (lo, hi) in program.rows)


def self_test(solver=False):
    rotations, remainders = 0, 0
    nominal = [(F(1), F(0), F(0), F(0)), (F(4, 5), F(1, 5), F(-1, 10), F(1, 4)),
               (F(3, 4), F(-1, 3), F(1, 5), F(2, 7))]
    vectors = [(F(0), F(0), F(1)), (F(1, 10), F(-1, 5), F(1, 20)), (F(10), F(-2), F(3))]
    for q in nominal:
        matrix = l.rotation(q)
        for i in range(3):
            for j in range(3):
                l.require(sum((matrix[k][i]*matrix[k][j] for k in range(3)), F(0)) == int(i == j), "nominal rotation not exactly orthogonal")
                rotations += 1
        for angle in (F(0), F(1, 1000), F(1, 200), F(1, 4)):
            bound = l.radius(angle)
            for direction in ((1, 0, 0), (0, 1, 0), (0, 0, -1), (F(1, 3), F(-2, 3), F(2, 3))):
                c = tuple(angle*x for x in direction)
                error = l.cayley(c)
                for value in vectors:
                    base, coefficient = l.rotated_vector(matrix, value)
                    prediction = tuple(x+y for x, y in zip(base, l.matvec(coefficient, c)))
                    truth = l.matvec(matrix, l.matvec(error, value))
                    residual2 = sum(((x-y)**2 for x, y in zip(truth, prediction)), F(0))
                    l.require(residual2 <= bound**4*l.dot(value, value)/4, "Cayley nonlinear remainder too small")
                    remainders += 1
    # A changing nominal axis cannot be commuted past an attitude error.
    q, c, value = nominal[-1], (F(1, 200), F(0), F(0)), vectors[0]
    right = l.matvec(l.rotation(q), l.matvec(l.cayley(c), value))
    wrong = l.matvec(l.cayley(c), l.matvec(l.rotation(q), value))
    l.require(sum(((a-b)**2 for a, b in zip(right, wrong)), F(0)) > F(1, 10**8), "noncommuting challenge is vacuous")

    product_cases = 0
    p = RationalProgram()
    x, y = p.variable((-2, 3)), p.variable((-1, 4))
    cache = {}
    z = l.product(p, x, y, cache)
    l.require(l.product(p, y, x, cache) == z, "same product cloned instead of reused")
    for a in (F(-2), F(-1, 3), F(0), F(3)):
        for b in (F(-1), F(1, 7), F(2), F(4)):
            l.require(contained(p, [a, b, a*b]), "McCormick hull excludes an exact product")
            product_cases += 1
    moments = RationalProgram()
    ix, iy = moments.variable((0, 0)), moments.variable((1, 1))
    l.integrated_product(moments, ix, iy, (-1, 1), (0, 2), 1)
    # x(t)=2t-1, y(t)=2t: means 0 and 1, product integral=1/3.
    l.require(contained(moments, [F(0), F(1), F(1, 3)]), "within-exposure covariance discarded")
    l.require(F(1, 3) != 0*1, "mean-product counterexample is vacuous")

    context = {"clock_domain": [1]*16, "streams": [[k]*16 for k in range(2, 6)], "epoch": 3, "profile_revision": 1226,
               **{name: [1]*32 for name in ("geometry_sha256", "temporal_sha256", "inertial_sha256")}}
    source = {"role": 4, "sequence": 1, "clock_domain": context["clock_domain"], "stream": context["streams"][2],
              "earliest_end_us": 1000000, "latest_end_us": 1000000}
    registry = l.AttitudeVariables(RationalProgram(), F(1, 200))
    first = registry.get(source, context, nominal[0], "force")
    l.require(registry.get(source, context, nominal[0], "camera") == first, "same acquisition has independent angle errors")
    next_source = dict(source, sequence=2, earliest_end_us=1005000, latest_end_us=1005000)
    l.require(registry.get(next_source, context, nominal[0], "lever") != first, "independent acquisition errors assumed constant")
    for kind in range(5):
        bad, ctx, quaternion = copy.deepcopy(source), copy.deepcopy(context), nominal[0]
        if kind == 0:
            bad["latest_end_us"] += 1
        if kind == 1:
            bad["clock_domain"] = [9]*16
        if kind == 2:
            quaternion = nominal[1]
        if kind == 3:
            ctx["epoch"] += 1
        if kind == 4:
            bad["earliest_end_us"] = bad["latest_end_us"] = 1000001
        try:
            registry.get(bad, ctx, quaternion, "force")
        except ValueError:
            continue
        raise ValueError("invalid/context-changed attitude reused")
    for bad in (-1, .251, float("nan"), float("inf")):
        try:
            l.radius(bad)
        except ValueError:
            continue
        raise ValueError("invalid angle domain accepted")
    results = None
    if solver:
        results = {}
        for cloned in (False, True):
            p = l.h.HorizonProgram()
            r = l.AttitudeVariables(p, F(1, 200), cloned)
            force = r.get(source, context, nominal[0], "force")
            camera = r.get(source, context, nominal[0], "camera")
            # R_xz+R_zx has cancelling FIRST-order terms. The exact rational
            # challenge remains quadratic, not identically zero.
            b = r.bound
            target = p.variable(l.rounded_box(-2*b-b*b, 2*b+b*b))
            row = {target: F(1)}
            l.add_term(row, force[1], -1)
            l.add_term(row, camera[1], 1)
            p.row(row, l.rounded_box(-b*b, b*b))
            lo, low = p.solve({target: 1})
            hi, high = p.solve({target: 1}, -1)
            results["cloned" if cloned else "shared"] = {"enclosure": [lo, hi], "width": hi-lo,
                                                            "min_info": low, "max_info": high}
            for sign in (-1, 1):
                truth_r = l.cayley((sign*F(1, 400), F(1, 400), sign*F(1, 400)))
                truth = truth_r[0][2]+truth_r[2][0]
                l.require(F(lo) <= truth <= F(hi), "shared cancellation excludes nonlinear truth")
        l.require(results["shared"]["width"] < results["cloned"]["width"]/100, "shared angular variables lose cancellation")
    paths = [Path(__file__), Path(l.__file__), Path(l.h.__file__), Path(l.m.__file__), Path(l.m.p.__file__)]
    return {"kind": "E30_small_angle_lift_challenges_not_qualification", "schema_version": 1,
            "source_sha256": {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths},
            "exact_rotation_checks": rotations, "exact_nonlinear_remainder_cases": remainders,
            "noncommuting_order_challenge": True, "exact_product_hull_cases": product_cases,
            "integrated_covariance_counterexample_retained": True, "invalid_acquisition_context_cases_rejected": 5,
            "independent_acquisitions_not_shared": True, "invalid_angle_domains_rejected": 4,
            "shared_cancellation_test": results, "cancellation_is_algebra_not_robot_velocity": True,
            "native_qualified": False, "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    args = parser.parse_args()
    l.require(args.self_test or args.self_test_solver, "select explicit challenge mode")
    print(json.dumps(self_test(args.self_test_solver), allow_nan=False))
