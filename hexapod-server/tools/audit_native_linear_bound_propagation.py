#!/usr/bin/env python3
"""E34 independent finite-row/whole-cell propagation checks; no control."""
import argparse
from fractions import Fraction as F
import hashlib
import itertools
import json
from pathlib import Path

from support import native_linear_bound_propagation as g


def challenge(solver):
    boxes = [(-10., 10.), (-10., 10.), (-10., 10.)]
    rows = [({0: 1., 1: -1.}, (0., 0.)), ({1: 1., 2: -1.}, (0., 0.)), ({2: -3.}, (-.6, -.3))]
    bounds, report = g.propagate(boxes, rows)
    exact_lo, exact_hi = F(.3)/3, F(.6)/3
    for lo, hi in bounds:
        g.require(F(lo) <= exact_lo and F(hi) >= exact_hi and hi-lo < F(101, 1000), "chained negative-coefficient consequence lost")
    cases, retained = 0, 0
    grid = [F(k, 4) for k in range(-4, 5)]
    for signs in itertools.product((-1, 1), repeat=3):
        constraints = [({0: signs[0], 1: signs[1]}, (-F(1, 2), F(3, 4))),
                       ({1: signs[1], 2: signs[2]}, (-F(3, 4), F(1, 2))),
                       ({0: signs[2], 2: -signs[0]}, (-1, 1))]
        result, _ = g.propagate([(-1, 1)]*3, constraints)
        for point in itertools.product(grid, repeat=3):
            cases += 1
            if all(lo <= sum(F(v)*point[k] for k, v in coefficients.items()) <= hi for coefficients, (lo, hi) in constraints):
                g.require(all(F(lo) <= value <= F(hi) for value, (lo, hi) in zip(point, result)), "feasible rational point removed")
                retained += 1
    point_cases = 0
    for c in (F(-1, 3), F(0), F(2, 7)):
        for a in (F(-3, 5), F(1, 2)):
            dt = F(1, 20)
            point = g.point_velocity_bounds((c, c), (c+a*dt, c+a*dt), (a, a), dt)
            for k in range(21):
                value = c+a*dt*k/20
                g.require(F(point[0]) <= value <= F(point[1]), "whole-cell affine trajectory excluded")
                point_cases += 1
    # Zero integral does not imply a zero pointwise bound: x(t)=2*t-1.
    point = g.point_velocity_bounds((-1, -1), (1, 1), (2, 2), 1)
    integral_product = F(4, 3)-1  # integral (2*t-1)*(2*t) dt = 1/3, not 0.
    g.require(point == (-1., 1.) and integral_product == F(1, 3), "mean substituted for pointwise motion")
    rejected = 0
    for action in (lambda: g.propagate(boxes, rows, 0), lambda: g.propagate(boxes, rows, 33),
                   lambda: g.propagate([(0, 1)], [({0: 1}, (2, 3))]),
                   lambda: g.propagate(boxes, [({7: 1}, (0, 1))]),
                   lambda: g.point_velocity_bounds((0, 0), (0, 0), (0, 0), 0)):
        try:
            action()
        except (ValueError, OverflowError):
            rejected += 1
        else:
            raise ValueError("invalid propagation domain accepted")
    lp = None
    if solver:
        import audit_native_rotation_graph as a
        from support import native_small_angle_lift as l
        p = a.h.HorizonProgram()
        x, y = p.variable((-10, 10)), p.variable((1, 2))
        product = l.product(p, x, y)
        p.row({x: 1}, (.1, .2))
        old = [p.solve({product: 1})[0], p.solve({product: 1}, -1)[0]]
        applied = g.apply(p)
        replacement = l.product(p, x, y)
        p.row({product: 1, replacement: -1}, (0, 0))
        new = [p.solve({product: 1})[0], p.solve({product: 1}, -1)[0]]
        g.require(old[1]-old[0] > 5 and F(new[0]) <= F(.1) and F(new[1]) >= F(.2)*2 and new[1]-new[0] < .301,
                  "certified same-product hull tightening failed")
        lp = {"old_enclosure": old, "refined_enclosure": new, "propagation": applied,
              "same_product_identity_preserved": True, "physical_or_retained_data": False}
    paths = [Path(__file__), Path(g.__file__)]
    return {"kind": "E34_exact_linear_propagation_challenge_not_qualification", "schema_version": 1,
            "source_sha256": {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
            "rational_grid_cases": cases, "feasible_grid_points_retained": retained, "whole_cell_affine_checks": point_cases,
            "invalid_domain_rejections": rejected, "mean_is_not_a_pointwise_bound": True,
            "chain_report": report, "solver_challenge": lp, "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    args = parser.parse_args()
    g.require(args.self_test or args.self_test_solver, "select explicit challenge mode")
    print(json.dumps(challenge(args.self_test_solver), allow_nan=False))
