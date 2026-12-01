#!/usr/bin/env python3
"""E16 offline shared gyro/lever/camera-offset/body-motion outer relaxation.

HiGHS is optional and analysis-only. Exact-rational Lagrangian certificates
bound the STORED linear relaxation, not the unmodeled nonlinear physics.
No optimizer result is passed to an observer or used for control admission.
"""
import argparse
import copy
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
import sys
import time

import audit_native_horizon_lp as h
from audit_native_coupled_lp import box, boxes, intersection

KIND = "E16_shared_rotation_motion_graph_not_qualification"
GATES = Path(__file__).resolve().parents[2]/"docs/testing-baselines/gates"


def require(value, reason):
    if not value:
        raise ValueError(reason)


def digest(value):
    return hashlib.sha256(value).hexdigest()


def unique(items):
    result = {}
    for key, value in items:
        require(key not in result, "duplicate JSON key")
        result[key] = value
    return result


def midpoint(interval):
    return float((F(interval[0])+F(interval[1]))/2)


def subtract(a, b):
    return h.add(a, h.scale(b, -1))


def coeff_remainder(coefficients, values):
    result = (0., 0.)
    for coefficient, value in zip(coefficients, values):
        mid = midpoint(coefficient)
        result = h.add(result, h.product(subtract(coefficient, (mid, mid)), value))
    return result


def validate_frame(header, frame):
    require(frame["kind"] == "E16_rotation_exposure", "wrong rotation exposure kind")
    converted = dict(frame, kind="E8_exposure")
    h.validate_frame(header, converted)  # Common original evidence/graph validation only.
    alpha = frame["angular_acceleration_bound_radps2"]
    require(type(alpha) in (int, float) and math.isfinite(alpha) and alpha >= 0, "invalid angular derivative bound")
    boxes(frame["gyro_integral"], 3)
    boxes(frame["integrated_camera_matrix"], 4)
    support = {(r["role"], r["sequence"]): r for r in frame["support"]}
    def source(value, role):
        require(value["role"] == role and value["clock_domain"] == header["clock_domain"], "rotation source role/clock mismatch")
        original = support.get((role, value["sequence"]))
        require(original is not None and all(value[k] == original[k] for k in
                ("stream", "earliest_end_us", "latest_end_us")), "rotation source ID missing/conflicting")
    require(len(frame["gyro_attitude_support"]) == 2, "missing gyro-integral attitude endpoints")
    for row in frame["gyro_attitude_support"]:
        source(row, 4)
    for row in frame["nodes"]:
        boxes(row["gyro"], 3)
        boxes(row["lever_map"], 6)
        source(row["gyro_source"], 3)
        source(row["attitude_source"], 4)
    for k, row in enumerate(frame["edges"]):
        boxes(row["gyro"], 3)
        boxes(row["gyro_coefficient"], 6)
        boxes(row["nongyro_offset"], 2)
        source(row["gyro_source"], 3)
        source(row["attitude_source"], 4)
        dt = F(frame["nodes"][k+1]["time_us"]-frame["nodes"][k]["time_us"], 1000000)
        lo, hi = map(F, row["dt_s"])
        require(lo <= dt <= hi, "exact rotation span duration mismatch")


def validate(rows, replay=None, pinned=False):
    require(len(rows) >= 3, "incomplete rotation graph")
    header, frames, footer = rows[0], rows[1:-1], rows[-1]
    require(header["kind"] == KIND and header["schema_version"] == 1 and header["profile_revision"] == 1205,
            "unsupported rotation graph scope/profile")
    require(header["acquisition_uncertainty_us"] == 0, "uncertain timing unsupported; never substitute a midpoint")
    for key in ("truth_passed_to_dump", "qualification_admitted", "physical_operations", "per_sample_errors_assumed_constant",
                "all_continuous_time_nonlinear_constraints_represented", "original_model_bound"):
        require(header[key] is False, "unsupported rotation graph authority/model")
    require(header["coordinate_frame"] == "same_local_gravity_frame", "rotation graph frame mismatch")
    h.validate_header(dict(header, kind=h.KIND, shared_calibration_variables_explicit=False))
    require(type(header.get("analysis_period_us", 10000)) is int and header.get("analysis_period_us", 10000) in (5000, 10000), "unsupported rotation analysis cadence")
    if pinned:
        require(header["graph_policy_sha256"] == digest((GATES/"native-rotation-graph-development-v1.json").read_bytes()), "graph policy mismatch")
        for filename, key, array, field in (
            ("native-source-closure-development-v1.json", "source_closure_sha256", "approved_source_reports", "report_sha256"),
            ("native-source-composed-development-v1.json", "position_proof_sha256", "approved_position_reports", "position_report_sha256"),
            ("native-reference-motion-development-v1.json", "motion_proof_sha256", "approved_motion_reports", "motion_report_sha256")):
            declaration = json.loads((GATES/filename).read_bytes())
            require(any(r["source_trace_sha256"] == header["source_trace_sha256"] and r[field] == header[key] for r in declaration[array]),
                    "rotation graph source proof is not declared")
    require(footer["kind"] == "E16_complete" and footer["frames"] == footer["original_flow_queries"] == len(frames) and
            footer["all_original_queries_available"] is True, "incomplete/unavailable original graph campaign")
    previous = 0
    for frame in frames:
        validate_frame(header, frame)
        require(frame["sequence"] > previous, "duplicate/reordered rotation graph exposure")
        previous = frame["sequence"]
    if replay is not None:
        require(replay["truth_passed_to_observer"] is False and replay["qualification_admitted"] is False and replay["all_queries_available"] is True,
                "invalid source replay scope/availability")
        for key in ("packets_sha256", "source_trace_sha256", "analysis_period_us", "candidate_contract_sha256"):
            require(replay[key] == header[key], "graph/replay input identity mismatch")
        declaration = replay["continuous_source_declaration"]
        require(declaration["model_profile_revision"] == 1205 and declaration["source_report_sha256"] == header["source_closure_sha256"] and
                declaration["position_composition"]["position_report_sha256"] == header["position_proof_sha256"] and
                declaration["reference_motion"]["motion_report_sha256"] == header["motion_proof_sha256"], "graph/replay source declaration mismatch")
        queries = [q for q in declaration["queries"] if q["flow_exposure"]]
        require(len(queries) == len(frames) == replay["flow_queries"], "graph omitted original query")
        for query, frame in zip(queries, frames):
            require(query["analysis_time_us"] == frame["evaluated_us"] and query["velocity_available"] is True and
                    query["local_velocity_mps"] == frame["current_velocity"], "graph/query velocity mismatch")
    return header, frames


def force_rows(frame, additional_imu):
    node_at = {node["time_us"]: k for k, node in enumerate(frame["nodes"])}
    seen, result = set(), []
    for observation in additional_imu:
        start, end = observation["start_us"], observation["end_us"]
        require(type(start) is int and type(end) is int and start < end and
                start in node_at and end in node_at and (start, end) not in seen,
                "missing/duplicate force exposure graph endpoints")
        delta = boxes(observation["local_delta_velocity_mps"], 3)
        result.append((node_at[start], node_at[end], delta))
        seen.add((start, end))
    return result


def build(frame, shared, additional_imu=(), hook=None, program=None):
    additional_rows = force_rows(frame, additional_imu)
    # Optional caller-owned program is for offline chronological composition.
    # Default callers still assemble exactly one independent original graph.
    p = h.HorizonProgram() if program is None else program
    nodes, edges = frame["nodes"], frame["edges"]
    count = len(edges)
    dt = [F(nodes[k+1]["time_us"]-nodes[k]["time_us"], 1000000) for k in range(count)]
    alpha = F(frame["angular_acceleration_bound_radps2"])
    variables = {key: [[p.variable(node[key][axis]) for axis in range(2)] for node in nodes] for key in ("body", "IMU", "lever")}
    x, y, ell = [variables[k] for k in ("body", "IMU", "lever")]
    for k in range(count):
        for axis in range(2):
            p.row({y[k][axis]: 1, x[k][axis]: -1, ell[k][axis]: -1, ell[-1][axis]: 1}, (0, 0))
            p.row({x[k+1][axis]: 1, x[k][axis]: -1}, edges[k]["body_delta"][axis])
            p.row({y[k+1][axis]: 1, y[k][axis]: -1}, edges[k]["IMU_delta"][axis])
    # E25: optional, separately declared IMU-point integrated observations.
    # Existing callers pass none and assemble exactly the original graph.
    # Keep the articulated-point identity and ALL original edges above.
    for start, end, delta in additional_rows:
        for axis in range(2):
            p.row({y[end][axis]: 1, y[start][axis]: -1}, delta[axis])
    def gyro_family():
        w = [[p.variable(node["gyro"][axis]) for axis in range(3)] for node in nodes]
        mean = [[p.variable(edge["gyro"][axis]) for axis in range(3)] for edge in edges]
        for axis in range(3):
            for k, duration in enumerate(dt):
                radius = h.rounded(alpha*duration/2, True)
                # Integral mean is not the gyro at either endpoint.
                p.row({mean[k][axis]: 1, w[k][axis]: -1}, (-radius, radius))
                p.row({mean[k][axis]: 1, w[k+1][axis]: -1}, (-radius, radius))
                delta = h.rounded(alpha*duration, True)
                p.row({w[k+1][axis]: 1, w[k][axis]: -1}, (-delta, delta))
            p.row({mean[k][axis]: duration for k, duration in enumerate(dt)}, frame["gyro_integral"][axis])
        return w, mean
    w, lever_mean = gyro_family()
    offset_mean = lever_mean if shared else gyro_family()[1]
    for k, node in enumerate(nodes):
        for axis in range(2):
            coeff = node["lever_map"][3*axis:3*axis+3]
            row = {ell[k][axis]: 1}
            row.update({w[k][j]: -F(midpoint(coeff[j])) for j in range(3)})
            p.row(row, coeff_remainder(coeff, node["gyro"]))
    offset = [p.variable(v) for v in frame["offset"]]
    for axis in range(2):
        row, remainder = {offset[axis]: 1}, (0., 0.)
        for k, edge in enumerate(edges):
            coeff = edge["gyro_coefficient"][3*axis:3*axis+3]
            for j in range(3):
                row[offset_mean[k][j]] = -dt[k]*F(midpoint(coeff[j]))
            remainder = h.add(remainder, h.scale(h.add(edge["nongyro_offset"][axis], coeff_remainder(coeff, edge["gyro"])), dt[k]))
        p.row(row, remainder)
    z, point = [], []
    for k, edge in enumerate(edges):
        z.append([])
        point.append([])
        for axis in range(2):
            a = edge["body_a"][axis]
            left, right = nodes[k]["body"][axis], nodes[k+1]["body"][axis]
            pt = intersection(h.add(left, h.product(a, (0, h.rounded(dt[k], True)))),
                              subtract(right, h.product(a, (0, h.rounded(dt[k], True)))))
            bound = intersection(h.add(h.scale(left, dt[k]), h.scale(a, dt[k]**2/2)),
                                 h.add(h.scale(right, dt[k]), h.scale(a, -dt[k]**2/2)))
            variable = p.variable(bound)
            p.row({variable: 1, x[k][axis]: -dt[k]}, h.scale(a, dt[k]**2/2))
            p.row({variable: 1, x[k+1][axis]: -dt[k]}, h.scale(a, -dt[k]**2/2))
            z[k].append(variable)
            point[k].append(pt)
    endpoint = [p.variable(v) for v in frame["body_endpoint"]]
    current = [p.variable(v) for v in frame["current_velocity"]]
    for axis in range(2):
        p.row({current[axis]: 1, endpoint[axis]: -1}, frame["after"][axis])
    for axis in range(2):
        motion_row, remainder = {}, (0., 0.)
        for k, edge in enumerate(edges):
            coeff = edge["A"][2*axis:2*axis+2]
            for j in range(2):
                motion_row[z[k][j]] = F(midpoint(coeff[j]))
            remainder = h.add(remainder, h.scale(coeff_remainder(coeff, point[k]), dt[k]))
        p.row(motion_row, subtract(h.scale(frame["motion"][axis], -1), remainder))
        camera = frame["integrated_camera_matrix"][2*axis:2*axis+2]
        row = dict(motion_row)
        row[offset[axis]] = 1
        for j in range(2):
            row[endpoint[j]] = F(midpoint(camera[j]))
        error = h.add(remainder, coeff_remainder(camera, frame["body_endpoint"]))
        p.row(row, subtract(frame["angle"][axis], error))
    if hook is not None:
        hook(p, {"body": x, "IMU": y, "lever": ell, "gyro": w, "gyro_mean": lever_mean,
                 "body_integral": z, "body_point": point, "endpoint": endpoint, "current": current})
    return p, current


def solve(frame, shared):
    started = time.monotonic()
    program, current = build(frame, shared)
    result = []
    for variable in current:
        lo, low_info = program.solve({variable: 1})
        hi, high_info = program.solve({variable: 1}, -1)
        result.append({"enclosure": list(intersection((lo, hi), program.bounds[variable])), "min_info": low_info, "max_info": high_info})
    return {"shared_rotation": shared, "axes": result, "variables": len(program.bounds), "rows": len(program.rows),
            "elapsed_s": time.monotonic()-started, "enclosed_tiny_terms": program.enclosed_tiny_terms}


def analytic_fixture():
    header = dict(h.analytic_header(), kind=KIND, profile_revision=1205, acquisition_uncertainty_us=0,
                  all_continuous_time_nonlinear_constraints_represented=False, original_model_bound=False)
    frame = h.analytic_frame(1, 1020000)
    frame.update(kind="E16_rotation_exposure", profile_revision=1205, angular_acceleration_bound_radps2=0,
                 gyro_integral=[[0, 0]]*3,
                 integrated_camera_matrix=[[h.rounded(F(1, 50)), h.rounded(F(1, 50), True)], [0, 0], [0, 0],
                                           [h.rounded(F(1, 50)), h.rounded(F(1, 50), True)]])
    raw, attitude = [dict(next(s for s in frame["support"] if s["role"] == role), clock_domain=header["clock_domain"]) for role in (3, 4)]
    frame["gyro_attitude_support"] = [attitude, attitude]
    for node in frame["nodes"]:
        node.update(gyro=[[0, 0]]*3, lever_map=[[0, 0]]*6, gyro_source=raw, attitude_source=attitude)
    edge = frame["edges"][0]
    edge.update(gyro=[[0, 0]]*3, gyro_coefficient=[[0, 0]]*6, nongyro_offset=[[0, 0]]*2,
                gyro_source=raw, attitude_source=attitude, dt_s=[h.rounded(F(1, 50)), h.rounded(F(1, 50), True)])
    frame["angle"][0] = [h.rounded(F(1, 500)), h.rounded(F(1, 500), True)]
    return [header, frame, {"kind": "E16_complete", "frames": 1, "original_flow_queries": 1, "all_original_queries_available": True}]


def self_test(solver=False):
    # Coefficient uncertainty cannot be discarded at a zero midpoint.
    require(coeff_remainder([[-1, 1]], [[2, 3]]) == (-3, 3), "uncertain coefficient remainder")
    # A varying coefficient times changing-sign motion cannot be replaced by
    # coefficient(midpoint) times integral(motion).
    require(coeff_remainder([[0, 2]], [[-1, 1]]) == (-1, 1), "changing matrix remainder")
    original = analytic_fixture()
    validate(original)
    for mutation in range(7):
        bad = copy.deepcopy(original)
        if mutation == 0:
            bad[0]["acquisition_uncertainty_us"] = 1
        if mutation == 1:
            bad[1]["nodes"][0]["gyro_source"]["clock_domain"] = [9]*16
        if mutation == 2:
            bad[1]["edges"][0]["dt_s"] = [.01, .01]
        if mutation == 3:
            bad[-1]["frames"] = 2
        if mutation == 4:
            bad[1]["nodes"][0]["lever_map"] = [[0, 0]]*5
        if mutation == 5:
            bad[1]["support"].append(copy.deepcopy(bad[1]["support"][0]))
        if mutation == 6:
            bad[0]["qualification_admitted"] = True
        try:
            validate(bad)
        except ValueError:
            pass
        else:
            raise ValueError("invalid rotation graph accepted")
    if solver:
        for shared in (False, True):
            result = solve(original[1], shared)
            require(result["axes"][0]["enclosure"][0] <= .1 <= result["axes"][0]["enclosure"][1], "constant velocity graph containment")
            require(result["axes"][1]["enclosure"][0] <= 0 <= result["axes"][1]["enclosure"][1], "zero-axis graph containment")
        # Shared physical omega cancels an offset and lever term. Cloning
        # those variables loses cancellation but retains identical boxes.
        for shared in (False, True):
            p = h.HorizonProgram()
            a = p.variable((-1, 1))
            b = a if shared else p.variable((-1, 1))
            v = p.variable((-2, 2))
            row = {v: 1}
            row[a] = row.get(a, 0)+1
            row[b] = row.get(b, 0)-1
            p.row(row, (0, 0))
            lo, _ = p.solve({v: 1})
            hi, _ = p.solve({v: 1}, -1)
            require(hi-lo == (0 if shared else 4), "shared-variable cancellation/certificate")
    print("E16 rotation graph self-test passed; assembled relaxation only; control_admission=false")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("graph", nargs="?", type=Path)
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    parser.add_argument("--limit", type=int)
    args = parser.parse_args()
    if args.self_test or args.self_test_solver:
        require(args.graph is None and args.replay is None and args.limit is None, "self-test takes no inputs")
        self_test(args.self_test_solver)
        return
    require(args.graph is not None and args.replay is not None, "graph and original replay required")
    data, replay_data = args.graph.read_bytes(), args.replay.read_bytes()
    rows = [json.loads(line, object_pairs_hook=unique) for line in data.splitlines()]
    replay = json.loads(replay_data, object_pairs_hook=unique)
    require(replay["rotation_graph_dump_sha256"] == digest(data), "graph/replay checksum mismatch")
    header, frames = validate(rows, replay, True)
    require(args.limit is None or args.limit > 0, "invalid diagnostic pilot limit")
    selected = frames if args.limit is None else frames[:args.limit]
    source_paths = [Path(__file__), Path(h.__file__), Path(sys.modules[h.Program.__module__].__file__)]
    source_hashes = {str(path): digest(path.read_bytes()) for path in source_paths}
    started = time.monotonic()
    results, failures = [], []
    for frame in selected:
        try:
            unshared, shared = solve(frame, False), solve(frame, True)
            results.append({"sequence": frame["sequence"], "evaluated_us": frame["evaluated_us"],
                            "original": frame["current_velocity"], "unshared": unshared, "shared": shared})
        except (ValueError, RuntimeError) as error:
            failures.append({"sequence": frame["sequence"], "error": str(error)})
    require(all(digest(Path(path).read_bytes()) == value for path, value in source_hashes.items()), "LP audit source changed during execution")
    print(json.dumps({"kind": "E16_shared_rotation_linear_relaxation_audit_not_qualification", "schema_version": 1,
        "graph_sha256": digest(data), "replay_sha256": digest(replay_data), "auditor_sha256": digest(Path(__file__).read_bytes()),
        "source_trace_sha256": header["source_trace_sha256"], "dependency_source_sha256": source_hashes, "original_frame_count": len(frames),
        "scored_frame_count": len(selected), "all_original_frames_selected": len(selected) == len(frames),
        "results": results, "failures": failures, "elapsed_s": time.monotonic()-started,
        "stored_linear_relaxation_extrema_rationally_certified": True,
        "continuous_time_nonlinear_feasibility_proved": False, "result_fed_to_estimator": False,
        "qualification_admitted": False, "control_admission": False, "physical_operations": False}, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OverflowError, OSError, RuntimeError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(2)
