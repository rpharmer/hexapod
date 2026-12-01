#!/usr/bin/env python3
"""E34 finite-exposure consistency of certified moment-hull refinement."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path

import audit_native_temporal_angular_graph as source
from support import native_refined_angular_graph as g
from support import native_small_angle_lift as l
from support import native_moment_registry as moments


def challenge(solver, shared_moments=False):
    results = []
    for nonzero in (False, True):
        context, frames, attitudes, model, forces, sources = source.fixture(nonzero)
        frame = frames[0]
        source.g.canonical(context, [frame])
        if not solver:
            continue
        values = {}
        for refined in (False, True):
            constructor = g.RefinementHook if refined else g.g.AngularHook
            hook = constructor(frame, context, attitudes, model, forces[1]["raw"], 30, linked_gyro=True,
                               moments=moments.MomentRegistry() if refined and shared_moments else None)
            program, current = source.g.a.build(frame, True, (), hook)
            truth = sources[1][0](frame["evaluated_us"])[2]
            axes = []
            for axis, variable in enumerate(current):
                lo, low = program.solve({variable: 1})
                hi, high = program.solve({variable: 1}, -1)
                l.require(F(lo) <= truth[axis] <= F(hi), "refined graph excludes continuous reference")
                axes.append({"enclosure": [lo, hi], "min_info": low, "max_info": high})
            # Separate nonlinear consistency witness. Actual states and
            # angles are never inputs to the retained-data analysis.
            hook_witness = constructor(frame, context, attitudes, model, forces[1]["raw"], 30, linked_gyro=True,
                                       moments=moments.MomentRegistry() if refined and shared_moments else None)
            fix = source.consistency_witness(sources)

            def collect(p, state):
                hook_witness(p, state)
                fix(p, state, frame)

            witness, query = source.g.a.build(frame, True, (), collect)
            bound = l.radius(F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"]))
            angle_box = l.rounded_box(-bound, bound)
            actual = (F(1, 1000), F(-1, 500), F(1, 1000)) if nonzero else (F(0),)*3
            if refined:
                angle_variables = list(hook_witness.registry.variables.values())
            else:
                found = [k for k, box in enumerate(witness.bounds) if box == angle_box]
                angle_variables = [found[k:k+3] for k in range(0, len(found), 3)]
            l.require(len(angle_variables) == 5, "refinement duplicated original acquisition errors")
            for family in angle_variables:
                for axis, variable in enumerate(family):
                    witness.row({variable: 1}, l.rounded_box(actual[axis], actual[axis]))
            witness.solve({query[0]: 1})
            values["refined" if refined else "original"] = {"axes": axes, "diagnostics": hook.diagnostics,
                    "closed_form_nodal_and_integral_consistency": True, "actual_errors_fixed_only_in_separate_witness": True}
        results.append({"nonzero_original_attitude_errors": nonzero, "variants": values})
    paths = [Path(__file__), Path(g.__file__), Path(g.b.__file__), Path(g.g.__file__), Path(l.__file__), Path(source.__file__), Path(moments.__file__)]
    return {"schema_version": 1, "kind": "E34_refined_moment_source_challenge_not_qualification",
            "source_sha256": {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
            "results": results, "common_physical_moments": shared_moments,
            "physical_operations": False, "control_admission": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    parser.add_argument("--shared-moments", action="store_true")
    args = parser.parse_args()
    l.require(args.self_test or args.self_test_solver, "select explicit challenge mode")
    print(json.dumps(challenge(args.self_test_solver, args.shared_moments), allow_nan=False))
