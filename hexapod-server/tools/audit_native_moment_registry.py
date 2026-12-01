#!/usr/bin/env python3
"""E35 exact common-moment identity and variable-depth covariance challenges."""
import argparse
import copy
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import audit_native_temporal_angular_graph as source
from support import native_moment_registry as g
from support import native_small_angle_lift as l


class RecordingProgram:
    def __init__(self):
        self.bounds, self.rows = [], []
        self.hs = SimpleNamespace(HighsStatus=SimpleNamespace(kOk=0))
        self.h = SimpleNamespace(changeColBounds=lambda variable, lo, hi: 0)

    def variable(self, bounds):
        self.bounds.append(tuple(bounds))
        return len(self.bounds)-1

    def row(self, coefficients, bounds):
        self.rows.append((dict(coefficients), tuple(bounds)))


def run(solver):
    context, frames, _, model, _, _ = source.fixture(False)
    frame = frames[0]
    p = RecordingProgram()
    registry = g.MomentRegistry()
    registry.begin(p, context, frame, model)
    x, y = p.variable((-10, 10)), p.variable((1, 2))
    product = registry.product(x, y)
    ix, iy = p.variable((-10, 10)), p.variable((1, 2))
    integral = registry.integrated_product(("covariance", 1000000, 1020000), ix, iy, (-10, 10), (1, 2), 1)
    scaled = registry.scale(x, 2)
    total = registry.sum((x, y))
    old_rows = copy.deepcopy(p.rows)
    count = len(p.bounds)
    registry.begin(p, context, frame, model)
    p.bounds[x] = (.1, .2)
    g.l.require(registry.product(x, y) == product, "static moment identity duplicated")
    g.l.require(registry.integrated_product(("covariance", 1000000, 1020000), ix, iy, (-1, 1), (1, 2), 1) == integral,
                "integral moment identity duplicated")
    g.l.require(registry.scale(x, 2) == scaled and registry.sum((y, x)) == total, "linear moment identity duplicated")
    g.l.require(len(p.bounds) == count and p.rows[:len(old_rows)] == old_rows, "refinement replaced old variables/rows")
    # x(t)=2t-1, y(t)=2t: integral(x)=0, integral(y)=1,
    # integral(x*y)=1/3. Refinement must retain the nonzero covariance.
    q = RecordingProgram();r = g.MomentRegistry();r.begin(q, context, frame, model)
    ax, ay = q.variable((0, 0)), q.variable((1, 1))
    z = r.integrated_product("varying_depth", ax, ay, (-2, 2), (0, 3), 1)
    initial = copy.deepcopy(q.rows)
    r.begin(q, context, frame, model)
    g.l.require(r.integrated_product("varying_depth", ax, ay, (-1, 1), (0, 2), 1) == z, "covariance identity changed")
    point = {ax: F(0), ay: F(1), z: F(1, 3)}
    for entries, (lo, hi) in q.rows:
        value = sum((F(c)*point[k] for k, c in entries.items()), F(0))
        l.require(F(lo) <= value <= F(hi), "varying-depth covariance excluded")
    l.require(q.rows[:len(initial)] == initial, "old covariance rows removed")
    rejected = 0
    for mutation in range(8):
        c, f, m = copy.deepcopy(context), copy.deepcopy(frame), copy.deepcopy(model)
        if mutation == 0:
            c["epoch"] += 1
        elif mutation == 1:
            c["clock_domain"] = [9]*16
        elif mutation == 2:
            m["camera_origin_body_m"][0] += .001
        elif mutation == 3:
            f["latest_end_us"] += 1
        elif mutation == 4:
            f["support"][0]["sequence"] += 1
        elif mutation == 5:
            f["sequence"] += 20
        elif mutation == 6:
            f["sequence"] += 20;f["latest_end_us"] += 1;f["nodes"][1]["time_us"] += 1
        else:
            f = None
        try:
            if f is None:
                registry.begin(RecordingProgram(), c, frame, m)
            else:
                registry.begin(p, c, f, m)
        except ValueError:
            rejected += 1
        else:
            raise ValueError("conflicting moment identity accepted")
    try:
        registry.begin(p, context, frame, model)
        registry.integrated_product(("covariance", 1000000, 1020000), iy, ix, (-1, 1), (1, 2), 1)
    except ValueError:
        rejected += 1
    else:
        raise ValueError("conflicting moment variable binding accepted")
    lp = None
    if solver:
        p = source.g.a.h.HorizonProgram();r = g.MomentRegistry();r.begin(p, context, frame, model)
        x, y = p.variable((-10, 10)), p.variable((1, 2));z = r.product(x, y)
        p.row({x: 1}, (.1, .2))
        before = [p.solve({z: 1})[0], p.solve({z: 1}, -1)[0]]
        p.h.changeColBounds(x, .1, .2);p.bounds[x] = (.1, .2)
        r.begin(p, context, frame, model);l.require(r.product(x, y) == z, "solver moment replaced")
        after = [p.solve({z: 1})[0], p.solve({z: 1}, -1)[0]]
        l.require(before[1]-before[0] > 5 and F(after[0]) <= F(.1) and F(after[1]) >= 2*F(.2) and after[1]-after[0] < .301,
                  "shared variable refinement lost a physical product")
        lp = {"before": before, "after": after, "same_product_variable": True}
    paths = [Path(__file__), Path(g.__file__), Path(l.__file__)]
    return {"schema_version": 1, "kind": "E35_common_physical_moment_challenge_not_qualification",
            "source_sha256": {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
            "identity_and_partition_rejections": rejected, "old_rows_and_variable_ids_retained": True,
            "nonconstant_depth_covariance_retained": True, "statistics": registry.statistics(), "solver_challenge": lp,
            "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    args = parser.parse_args();l.require(args.self_test or args.self_test_solver, "select explicit challenge mode")
    print(json.dumps(run(args.self_test_solver), allow_nan=False))
