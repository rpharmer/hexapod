#!/usr/bin/env python3
"""E33 independent chronological two-exposure challenge; offline, no authority."""
import argparse
import copy
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path

import audit_native_shared_angular_graph as source
from support import native_small_angle_lift as l
from support import native_temporal_angular_graph as g


def fixture(nonzero):
    values = [source.fixture(nonzero, 1000000+20000*k, k+1) for k in range(2)]
    context, model = values[0][0], values[0][3]
    frames, attitudes, forces, sources = [], {}, {}, {}
    for _, frame, samples, other_model, force, at, primitive, iw in values:
        l.require(other_model == model, "analytic model changed between exposures")
        for key, datum in samples.items():
            l.require(key not in attitudes or attitudes[key] == datum, "analytic shared acquisition mismatch")
            attitudes[key] = datum
        # This test's continuous source continues through BOTH evaluations.
        # Keep their original timestamps; enclose the actual intervening motion.
        endpoint, current = at(frame["latest_end_us"])[2], at(frame["evaluated_us"])[2]
        frame["after"] = [list(l.rounded_box(current[j]-endpoint[j], current[j]-endpoint[j])) for j in range(2)]
        # Independent synthetic depth interval, not a fitted retained depth.
        # Bound nominal-axis error and within-cell rotation explicitly. The
        # second flow has a larger DECLARED bounded error to exercise whether
        # a good earlier exposure informs a poorer later one. No physical or
        # retained-data settings are changed by this source challenge.
        camera = l.rotation(model["body_from_camera_wxyz"])
        matrix_integral = [(F(0), F(0)) for _ in range(4)]
        for k, edge in enumerate(frame["edges"]):
            dt = F(frame["nodes"][k+1]["time_us"]-frame["nodes"][k]["time_us"], 1000000)
            q = samples[edge["attitude_source"]["sequence"]]["values"][:4]
            rotation = l.rotation(q)
            error = sum((F(model[name]) for name in ("attitude_base_error_rad", "reference_angle_error_rad",
                                                     "imu_mount_angle_error_rad", "camera_mount_angle_error_rad")), F(0))
            error += F(model["attitude_rate_radps"])*dt
            coefficients = []
            for axis in range(2):
                ray = l.matvec(rotation, l.matvec(camera, tuple(F(j == axis) for j in range(3))))
                for j in range(2):
                    possible = [(ray[j]+sign*error)/depth for sign in (-1, 1) for depth in (F(194, 1000), F(234, 1000))]
                    lo, hi = min(possible), max(possible)
                    coefficients.append(list(l.rounded_box(lo, hi)))
                    index = 2*axis+j
                    matrix_integral[index] = source.plus(matrix_integral[index], (lo*dt, hi*dt))
            edge["A"] = coefficients
        frame["integrated_camera_matrix"] = [list(l.rounded_box(lo, hi)) for lo, hi in matrix_integral]
        if frame["sequence"] == 2:
            frame["angle"] = [list(l.rounded_box(F(lo)-F(3, 1000), F(hi)+F(3, 1000))) for lo, hi in frame["angle"]]
        frames.append(frame)
        forces[frame["sequence"]] = {"raw": force, "projected": []}
        sources[frame["sequence"]] = (at, primitive, iw)
    return context, frames, attitudes, model, forces, sources


def consistency_witness(sources):
    def witness(program, state, frame):
        at, primitive, iw = sources[frame["sequence"]]
        vt, lt = at(frame["latest_end_us"])[2:]
        for j in range(2):
            program.row({state["endpoint"][j]: 1}, l.rounded_box(vt[j], vt[j]))
            actual = at(frame["evaluated_us"])[2][j]
            program.row({state["current"][j]: 1}, l.rounded_box(actual, actual))
        for k, node in enumerate(frame["nodes"]):
            _, w, body, lever = at(node["time_us"])
            for j in range(2):
                for name, actual in (("body", body[j]-vt[j]), ("IMU", body[j]+lever[j]-vt[j]-lt[j]), ("lever", lever[j])):
                    program.row({state[name][k][j]: 1}, l.rounded_box(actual, actual))
            for j in range(3):
                program.row({state["gyro"][k][j]: 1}, l.rounded_box(w[j], w[j]))
        for k in range(len(frame["edges"])):
            left, right = frame["nodes"][k]["time_us"], frame["nodes"][k+1]["time_us"]
            dt = F(right-left, 1000000)
            integral_w = source.minus(iw(right), iw(left))
            for j in range(3):
                lo, hi = integral_w if j == 2 else (F(0), F(0))
                program.row({state["gyro_mean"][k][j]: 1}, l.rounded_box(lo/dt, hi/dt))
            for j in range(2):
                lo, hi = source.minus(primitive(right)[j], primitive(left)[j])
                program.row({state["body_integral"][k][j]: 1}, l.rounded_box(lo-vt[j]*dt, hi-vt[j]*dt))
    return witness


def challenge(solver, shared_moments=False):
    rejected = 0
    context, frames, attitudes, model, forces, sources = fixture(False)
    l.require(g.canonical(context, list(reversed(frames))) == frames, "input-order dependence")
    boundary = frames[0]["latest_end_us"]
    first_velocity = sources[1][0](boundary)[2]
    last_velocity = sources[2][0](frames[1]["latest_end_us"])[2]
    l.require(first_velocity != last_velocity, "source does not exercise different relative origins")
    for mutation in range(8):
        bad = copy.deepcopy(frames)
        if mutation == 0:
            bad[1]["epoch"] += 1
        elif mutation == 1:
            bad[1]["evaluated_us"] += 50001
        elif mutation == 2:
            bad[1]["support"][1]["sequence"] = bad[0]["support"][1]["sequence"]
            bad[1]["support"][1]["earliest_end_us"] += 1
            bad[1]["support"][1]["latest_end_us"] += 1
        elif mutation == 3:
            bad.append(copy.deepcopy(bad[1]))
        elif mutation == 4:
            bad = [bad[0], copy.deepcopy(bad[0])]
        elif mutation == 5:
            bad[1]["nodes"][0]["time_us"] += 1
        elif mutation == 6:
            bad[1]["gyro_attitude_support"][0]["clock_domain"] = [9]*16
        else:
            # Each frame alone remains fresh. At the second evaluation the
            # first frame's fast input is stale: never renew it with a new bus.
            bad[1]["evaluated_us"] = 1050001
        try:
            g.canonical(context, bad)
        except (ValueError, KeyError):
            rejected += 1
        else:
            raise ValueError("invalid temporal history accepted")
    results = []
    if solver:
        for nonzero in (False, True):
            context, frames, attitudes, model, forces, sources = fixture(nonzero)
            for cloned in ((False,) if shared_moments else (False, True)):
                p, current, diagnostics = g.build(context, frames, attitudes, model, forces, 30, cloned,
                                                   common_moment_refinement=shared_moments)
                truth = sources[2][0](frames[-1]["evaluated_us"])[2]
                axes = []
                for j, variable in enumerate(current):
                    lo, low = p.solve({variable: 1})
                    hi, high = p.solve({variable: 1}, -1)
                    l.require(F(lo) <= truth[j] <= F(hi), "continuous two-exposure reference excluded")
                    axes.append({"enclosure": [lo, hi], "min_info": low, "max_info": high})
                angle = l.radius(F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"]))
                angle_box = l.rounded_box(-angle, angle)
                actual = (F(1, 1000), F(-1, 500), F(1, 1000)) if nonzero else (F(0),)*3
                angles = set()
                fixed = consistency_witness(sources)

                def known_state(program, state, frame):
                    fixed(program, state, frame)
                    # Before late propagation, identify original acquisition
                    # variables; the separate consistency witness fixes them.
                    for variable, bound in enumerate(program.bounds):
                        if bound == angle_box and variable not in angles:
                            program.row({variable: 1}, l.rounded_box(actual[len(angles) % 3], actual[len(angles) % 3]))
                            angles.add(variable)

                witness, witness_current, _ = g.build(context, frames, attitudes, model, forces, 30, cloned,
                                                      witness=known_state, common_moment_refinement=shared_moments)
                l.require(len(angles) == (30 if cloned else 27), "unexpected original acquisition sharing")
                witness.solve({witness_current[0]: 1})
                l.require(diagnostics["shared_node_count"] == (0 if cloned else 1), "boundary state not shared")
                l.require(diagnostics["oldest_original_fast_age_us"] == 42000, "old support age renewed")
                results.append({"nonzero_original_attitude_errors": nonzero, "axes": axes, "diagnostics": diagnostics,
                                "closed_form_nodal_and_moment_consistency": True})
        for shared, cloned in ([] if shared_moments else zip(results[::2], results[1::2])):
            for narrow, broad in zip(shared["axes"], cloned["axes"]):
                l.require(narrow["enclosure"][1]-narrow["enclosure"][0] < F(9, 10)*(F(broad["enclosure"][1])-F(broad["enclosure"][0])),
                          "independent two-exposure challenge lost its temporal information gain")
    paths = [Path(__file__), Path(g.__file__), Path(g.a.__file__), Path(g.g.__file__), Path(l.__file__), Path(source.__file__)]
    if shared_moments:
        from support import native_moment_registry, native_refined_angular_graph
        paths.extend([Path(native_moment_registry.__file__), Path(native_refined_angular_graph.__file__), Path(native_refined_angular_graph.b.__file__)])
    return {"schema_version": 1, "kind": "E33_chronological_angular_graph_challenge_not_qualification",
            "source_sha256": {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths},
            "invalid_history_rejections": rejected, "input_order_canonical": True,
            "original_relative_endpoint_origins_retained": True,
            "naive_relative_origin_equality_contradicts_closed_form_source": True,
            "synthetic_depth_interval_m": [.194, .234],
            "synthetic_second_flow_extra_error_rad": .003,
            "retained_or_production_measurement_errors_changed": False,
            "common_moment_late_refinement": shared_moments,
            "truth_used_only_in_separate_consistency_screen": True, "results": results,
            "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    parser.add_argument("--shared-moments", action="store_true")
    args = parser.parse_args()
    l.require(args.self_test or args.self_test_solver, "select explicit challenge mode")
    print(json.dumps(challenge(args.self_test_solver, args.shared_moments), allow_nan=False))
