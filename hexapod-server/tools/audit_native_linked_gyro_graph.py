#!/usr/bin/env python3
"""E32 finite-exposure consistency screen for independently tested gyro rows."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path

import audit_native_rotation_graph as a
import audit_native_shared_angular_graph as source
from support import native_linked_gyro_graph as g
from support import native_small_angle_lift as l


def run(solver):
    results = []
    for nonzero in (False, True):
        header, frame, attitudes, model, force, at, primitive, iw = source.fixture(nonzero)
        for row in frame["support"]:
            row.pop("clock_domain", None)  # Actual retained export schema.
        a.validate([header, frame, {"kind": "E16_complete", "frames": 1, "original_flow_queries": 1, "all_original_queries_available": True}])
        if not solver:
            continue
        diagnostics = {}

        def hook(p, state):
            registry = l.AttitudeVariables(p, F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"]))
            pairs = g.constrain(p, state, frame, header, attitudes, model, registry)
            actual = (F(1, 1000), F(-1, 500), F(1, 1000)) if nonzero else (F(0),)*3
            for variables in registry.variables.values():
                for axis, variable in enumerate(variables):
                    p.row({variable: 1}, l.rounded_box(actual[axis], actual[axis]))
            for k, edge in enumerate(frame["edges"]):
                integral = source.minus(iw(frame["nodes"][k+1]["time_us"]), iw(frame["nodes"][k]["time_us"]))
                for axis in range(3):
                    lo, hi = integral if axis == 2 else (F(0), F(0))
                    p.row({state["gyro_mean"][k][axis]: 1}, l.rounded_box(lo*200, hi*200))
            diagnostics.update(pairs=pairs, distinct_acquisitions=len(registry.identities))
        program, current = a.build(frame, True, (), hook)
        program.solve({current[0]: 1})
        l.require(len(diagnostics["pairs"]) == 4 and diagnostics["distinct_acquisitions"] == 5, "endpoint gyro rows omitted support")
        combined = source.scenario(True, nonzero, linked_gyro=True)
        l.require(all(len(row["diagnostics"]["gyro_endpoint_relations"]) == 4 for row in combined.values()), "combined graph omitted endpoint constraints")
        results.append({"nonzero_original_attitude_errors": nonzero, "closed_form_gyro_integrals_retained": True,
                        "combined_force_lever_camera_gyro_consistency": combined, **diagnostics})
    paths = [Path(__file__), Path(g.__file__), Path(g.e.__file__), Path(source.__file__), Path(l.__file__)]
    return {"kind": "E32_linked_gyro_finite_exposure_consistency_not_qualification", "schema_version": 1,
            "source_sha256": {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths},
            "results": results, "truth_used_only_in_separate_consistency_screen": True,
            "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    args = parser.parse_args()
    l.require(args.self_test or args.self_test_solver, "select explicit challenge mode")
    print(json.dumps(run(args.self_test_solver), allow_nan=False))
