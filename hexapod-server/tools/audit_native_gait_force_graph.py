#!/usr/bin/env python3
"""E25 offline additional-force constraints on the retained E16 outer graph.

No raw packet rewriting, estimator feedback or truth-based parameter selection.
The optional LP backend certifies its stored relaxation, not full nonlinear
physical feasibility. Every original constraint/query remains represented.
"""
import argparse
import copy
from concurrent.futures import ProcessPoolExecutor
from fractions import Fraction as F
import hashlib
import json
import math
import multiprocessing
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import audit_native_rotation_graph as a
import score_native_source_declaration as scorer

ROOT = Path(__file__).resolve().parents[2]
POLICY = ROOT / "docs/testing-baselines/gates/native-gait-force-exposure-development-v1.json"
NORM_POLICY = ROOT / "docs/testing-baselines/gates/native-gait-force-norm-development-v1.json"
ANGULAR_POLICY = ROOT / "docs/testing-baselines/gates/native-shared-angular-lift-development-v1.json"
GYRO_POLICY = ROOT / "docs/testing-baselines/gates/native-linked-gyro-lift-development-v1.json"
TEMPORAL_POLICY = ROOT / "docs/testing-baselines/gates/native-temporal-angular-lift-development-v1.json"
REFINEMENT_POLICY = ROOT / "docs/testing-baselines/gates/native-derived-box-refinement-development-v1.json"
MOMENT_POLICY = ROOT / "docs/testing-baselines/gates/native-common-moment-refinement-development-v1.json"
COMPILED = sorted((ROOT / "hexapod-server/include/observation").rglob("*.hpp")) + [
    ROOT / "hexapod-server/tools/project_native_gait_force.cpp",
    ROOT / "hexapod-server/tests/support/native_qualification_adapter.hpp",
    ROOT / "hexapod-server/tests/support/native_qualification_forward.hpp"]


def sha(data):
    return hashlib.sha256(data).hexdigest()


def load(data):
    return json.loads(data, object_pairs_hook=a.unique)


def force_inputs(report, report_data, packets_data, motion_data, header, two_anchor=False):
    a.require(report == load(report_data), "decoded force report differs from its pinned bytes")
    policy = load(POLICY.read_bytes())
    a.require(policy["profile_revision"] == 1225 and policy["purpose"] == "development_not_qualification" and
              policy["integral_norm_error_mps"] == 1e-7 and policy["control_admission"] is False,
              "unsupported force declaration")
    a.require(any(row["source_trace_sha256"] == header["source_trace_sha256"] and row["report_sha256"] == sha(report_data)
                  for row in policy["approved_full_force_reports"]), "unapproved full force source report")
    a.require(report["kind"] == "E24_retained_reference_force_exposures_not_qualification" and report["schema_version"] == 1 and
              report["source_trace_sha256"] == header["source_trace_sha256"] and report["selection"] == "all_segments" and
              report["all_segments_attempted"] is True and report["full_source_generated"] is True and
              report["source_error_failures"] == 0 and report["source_error_target_mps"] == 1e-7 and
              report["processed_segments"] == report["total_source_segments"] == len(report["segments"]),
              "partial/failed force source cannot be projected")
    for key in ("old_packets_modified", "observer_invoked", "native_qualified", "control_authority", "physical_operations"):
        a.require(report[key] is False, "force source authority changed")
    a.require(sha(packets_data) == header["packets_sha256"] and sha(motion_data) == header["motion_proof_sha256"], "original input/proof mismatch")
    motion = load(motion_data)
    a.require(motion["source_trace_sha256"] == report["source_trace_sha256"] and motion["export_payload_sha256"] == report["export_payload_sha256"], "force reference mismatch")
    packets = [load(line) for line in packets_data.splitlines()]
    a.require(packets[0]["source_trace_sha256"] == header["source_trace_sha256"] and packets[0]["raw_and_attitude_period_us"] == 5000,
              "wrong raw source/cadence")
    attitudes = {}
    for row in packets[1:]:
        if row["role"] != "imu_quaternion":
            continue
        at = row["acquired_us"]
        a.require(at == row["earliest_end_us"] == row["latest_end_us"] and at not in attitudes, "uncertain/duplicate source attitude")
        a.require(len(row["values"]) == 6 and row["values"][4:] == [0, 0], "bad source quaternion shape")
        attitudes[at] = row
    rows, previous, norm = [], None, 0.0
    for index, row in enumerate(report["segments"], 1):
        start, end = row["start_us"], row["end_us"]
        a.require(row["segment"] == index and row["accepted_source_error"] is True and type(start) is int and type(end) is int and
                  end == start+5000 and (previous is None or start == previous) and start in attitudes, "force source gap/order/failure")
        interval = a.boxes(row["certified_integral_mps"], 3)
        values = row["sensor_axis_integral_mps"]
        a.require(type(values) is list and len(values) == 3 and all(type(v) in (int, float) and math.isfinite(v) for v in values), "bad source integral")
        radius2 = sum((max(abs(F(v)-F(lo)), abs(F(v)-F(hi)))**2 for v, (lo, hi) in zip(values, interval)), F(0))
        a.require(radius2 <= F(policy["integral_norm_error_mps"])**2, "source error allowance exceeded")
        cap = row["force_norm_upper_mps2"]
        a.require(type(cap) in (int, float) and math.isfinite(cap) and cap > 0, "missing/nonfinite whole-source force cap")
        norm = max(norm, cap)
        q = attitudes[start]
        rows.append({"start_us": start, "end_us": end, "sensor_axis_integral_mps": values,
                     "attitude_wxyz": q["values"][:4], "attitude_sequence": q["sequence"]})
        if two_anchor:
            a.require(end in attitudes and attitudes[end]["sequence"] > q["sequence"], "missing/reused end attitude observation")
            rows[-1].update(end_attitude_wxyz=attitudes[end]["values"][:4], end_attitude_sequence=attitudes[end]["sequence"])
        previous = end
    a.require(len(rows) > 0, "empty full force source")
    geometry = packets[0]["geometry"]
    result = {"kind": "E25_force_projection_inputs_not_qualification", "profile_revision": 1225,
            "declaration_sha256": sha(POLICY.read_bytes()), "source_trace_sha256": header["source_trace_sha256"],
            "force_report_sha256": sha(report_data), "packets_sha256": header["packets_sha256"],
            "motion_bounds": motion["continuous_reference_bounds"], "force_norm_bound_mps2": math.ceil(norm),
            "geometry": {"imu_origin_body_m": geometry["imu_origin_body_m"], "body_from_imu_wxyz": geometry["body_from_imu_wxyz"],
                         "local_from_vendor_wxyz": [1, 0, 0, 0]}, "observations": rows}
    if two_anchor:
        result["projection_anchor_rule"] = "both_observed_endpoints"
    return result


def norm_cap(report, observations, source_sha256, force_sha256):
    a.require(report["kind"] == "E28_complete_force_norm_refinement_not_qualification" and report["schema_version"] == 1 and
              report["source_trace_sha256"] == source_sha256 and report["original_force_report_sha256"] == force_sha256 and
              report["complete_source_certified"] is True and report["source_failures"] == 0 and
              report["processed_segments"] == report["total_source_segments"] == len(observations) == len(report["segments"]) and
              type(report["panels_per_segment"]) is int and 1 <= report["panels_per_segment"] <= 64, "incomplete/wrong norm certificate")
    for key in ("original_observations_changed", "physical_force_peak_measured", "observer_invoked", "control_admission", "physical_operations"):
        a.require(report[key] is False, "norm certificate authority changed")
    caps = []
    for k, (row, observation) in enumerate(zip(report["segments"], observations), 1):
        a.require(row["segment"] == k and row["start_us"] == observation["start_us"] and row["end_us"] == observation["end_us"] and
                  row["certified"] is True and row["panels"] == report["panels_per_segment"], "norm row mismatch/failure")
        values = [row[name] for name in ("original_norm_upper_mps2", "subdivided_norm_upper_mps2", "intersected_norm_upper_mps2")]
        a.require(all(type(v) in (int, float) and math.isfinite(v) and v > 0 for v in values) and values[2] == min(values[:2]), "invalid norm intersection")
        caps.append(values[2])
    a.require(caps and report["maximum_norm_upper_mps2"] == max(caps) and
              report["rounded_global_norm_cap_mps2"] == math.ceil(max(caps)), "non-global/fitted norm cap")
    return math.ceil(max(caps))


def refine_inputs(inputs, data):
    report, policy = load(data), load(NORM_POLICY.read_bytes())
    a.require(policy["profile_revision"] == 1226 and policy["inherits_declaration_sha256"] == sha(POLICY.read_bytes()) and
              policy["purpose"] == "development_not_qualification" and policy["control_admission"] is False, "wrong refined source declaration")
    cap = norm_cap(report, inputs["observations"], inputs["source_trace_sha256"], inputs["force_report_sha256"])
    a.require(any(row["source_trace_sha256"] == inputs["source_trace_sha256"] and row["force_report_sha256"] == inputs["force_report_sha256"] and
                  row["norm_report_sha256"] == sha(data) and row["global_force_norm_cap_mps2"] == cap for row in policy["approved_norm_reports"]), "unpinned refined cap")
    result = dict(inputs, profile_revision=1226, declaration_sha256=sha(NORM_POLICY.read_bytes()),
                  force_norm_bound_mps2=cap, force_norm_refinement_sha256=sha(data))
    return result


def projections(projector, inputs):
    raw = (json.dumps(inputs, sort_keys=True, separators=(",", ":"), allow_nan=False)+"\n").encode()
    with tempfile.TemporaryDirectory(prefix="native-e25-") as directory:
        path = Path(directory)/"projection-inputs.json"
        path.write_bytes(raw)
        output = load(subprocess.check_output([str(projector.resolve()), "--development-only", str(path)]))
    a.require(output["kind"] == "E25_force_projections_not_qualification" and output["profile_revision"] == inputs["profile_revision"] and
              output["input_sha256"] == sha(raw) and output["control_authority"] is False and output["physical_operations"] is False,
              "wrong force projection context")
    a.require(output["native_qualified"] is False and output["uncertainty_qualified"] is False, "force projection authority changed")
    a.require(output["projection_anchor_rule"] == inputs.get("projection_anchor_rule", "start_observation"), "anchor mode changed")
    a.require(output["compiled_source_sha256"] == {str(p.relative_to(ROOT)): sha(p.read_bytes()) for p in COMPILED}, "stale force projector binary")
    a.require(len(output["rows"]) == len(inputs["observations"]), "projection dropped force cells")
    for original, row in zip(inputs["observations"], output["rows"]):
        a.require(original["start_us"] == row["start_us"] and original["end_us"] == row["end_us"] and row["available"] is True,
                  "unavailable/shifted force projection; no fallback")
        a.boxes(row["local_delta_velocity_mps"], 3)
        if "projection_anchor_rule" in inputs:
            a.require(row["anchor_count"] == 2, "missing endpoint projection")
            first, last = (a.boxes(row[key], 3) for key in ("start_anchor_delta_velocity_mps", "end_anchor_delta_velocity_mps"))
            a.require(row["local_delta_velocity_mps"] == [list(a.intersection(x, y)) for x, y in zip(first, last)], "two-anchor constraint not the exact intersection")
    return output


def selected(frame, projected):
    start, end = frame["nodes"][0]["time_us"], frame["nodes"][-1]["time_us"]
    rows = [projected[t] for t in range(start, end, 5000)]
    a.require(len(rows) == 4 and rows[0]["start_us"] == start and rows[-1]["end_us"] == end, "missing full-exposure force evidence")
    return rows


def solve(frame, extra, hook=None):
    started = time.perf_counter()
    program, current = a.build(frame, True, extra, hook)
    result = solve_program(program, current, started)
    result.update(shared_rotation=True, force_cells=len(extra))
    if hook is not None:
        result["angular_lift"] = hook.diagnostics
    return result


def solve_program(program, current, started):
    axes = []
    for variable in current:
        lo, low = program.solve({variable: 1})
        hi, high = program.solve({variable: 1}, -1)
        axes.append({"enclosure": list(a.intersection((lo, hi), program.bounds[variable])), "min_info": low, "max_info": high})
    result = {"axes": axes, "variables": len(program.bounds),
              "rows": len(program.rows), "elapsed_s": time.perf_counter()-started, "enclosed_tiny_terms": program.enclosed_tiny_terms}
    return result


def score(replay, frames, results, variant, export, source, closure, profile_revision=1225):
    a.require(len(frames) == len(results) == replay["flow_queries"], "partial results cannot be scored")
    derived = copy.deepcopy(replay)
    queries = [row for row in derived["continuous_source_declaration"]["queries"] if row["flow_exposure"]]
    for query, frame, result in zip(queries, frames, results):
        a.require(result["sequence"] == frame["sequence"] and result["evaluated_us"] == frame["evaluated_us"] == query["analysis_time_us"], "query/result mismatch")
        values = []
        for axis_index, (axis, original) in enumerate(zip(result[variant]["axes"], frame["current_velocity"])):
            certificate = [axis["min_info"]["exact_rational_Lagrangian_bound"], axis["max_info"]["exact_rational_Lagrangian_bound"]]
            expected = list(a.intersection(certificate, original))
            if variant == "force_exposure":
                previous = result["baseline"]["axes"][axis_index]["enclosure"]
                a.require(axis["baseline_intersection"] == previous, "changed mandatory baseline constraint")
                expected = list(a.intersection(expected, previous))
                if "independent_force" in result:
                    original_force = result["independent_force"]["axes"][axis_index]["enclosure"]
                    a.require(axis["independent_force_intersection"] == original_force, "changed mandatory independent force constraint")
                    expected = list(a.intersection(expected, original_force))
                if "single_exposure" in result:
                    single_axis = result["single_exposure"]["axes"][axis_index]
                    single = single_axis["enclosure"]
                    single_certificate = [single_axis["min_info"]["exact_rational_Lagrangian_bound"],
                                          single_axis["max_info"]["exact_rational_Lagrangian_bound"]]
                    a.require(single == list(a.intersection(single_certificate, original)), "single-exposure certificate/result mismatch")
                    a.require(axis["single_exposure_intersection"] == single, "changed mandatory single-exposure constraint")
                    expected = list(a.intersection(expected, single))
                if "temporal_parent" in result:
                    parent_axis = result["temporal_parent"]["axes"][axis_index]
                    parent = parent_axis["enclosure"]
                    parent_certificate = [parent_axis["min_info"]["exact_rational_Lagrangian_bound"],
                                          parent_axis["max_info"]["exact_rational_Lagrangian_bound"]]
                    a.require(parent == list(a.intersection(parent_certificate, original)) and
                              axis["temporal_parent_intersection"] == parent, "changed mandatory chronological parent certificate")
                    expected = list(a.intersection(expected, parent))
            a.require(expected == axis["enclosure"], "certificate/result mismatch")
            values.append(expected)
        query["local_velocity_mps"] = values
    derived["candidate"] = "E25_offline_"+variant+"_not_an_online_estimator"
    derived["continuous_source_declaration"]["model_profile_revision"] = profile_revision
    return scorer.audit(json.dumps(derived, allow_nan=False).encode(), export, source, closure)


def evaluate_frame(frame, state):
    try:
        extra = selected(frame, state["by_start"])
        before = solve(frame, [])
        independent = solve(frame, extra) if state["angular_mode"] else None
        hook = None
        if state["angular_mode"]:
            from support import native_shared_angular_graph as angular
            raw = [state["raw_force"][row["start_us"]] for row in extra]
            hook = angular.AngularHook(frame, state["header"], state["attitudes"], state["model"], raw,
                                       state["force_cap"], state["angular_mode"] == "cloned", linked_gyro=state["linked_gyro"])
        after = solve(frame, extra, hook)
        single = None
        parent = None
        if state.get("refine_derived_bounds", False) and state.get("temporal_exposures", 1) == 1:
            from support import native_refined_angular_graph as refined
            common = None
            if state.get("shared_moments", False):
                from support import native_moment_registry as moments
                common = moments.MomentRegistry()
            single = after
            refined_hook = refined.RefinementHook(frame, state["header"], state["attitudes"], state["model"], raw,
                                                   state["force_cap"], linked_gyro=True,
                                                   moments=common)
            after = solve(frame, extra, refined_hook)
            for original, axis in zip(single["axes"], after["axes"]):
                axis["single_exposure_intersection"] = original["enclosure"]
                axis["enclosure"] = list(a.intersection(axis["enclosure"], original["enclosure"]))
        if state.get("temporal_exposures", 1) == 2:
            from support import native_temporal_angular_graph as temporal
            previous = state["previous_frames"].get(frame["sequence"])
            history = [frame] if previous is None else [previous, frame]
            inputs = {}
            for item in history:
                projected = selected(item, state["by_start"])
                inputs[item["sequence"]] = {"projected": projected,
                    "raw": [state["raw_force"][row["start_us"]] for row in projected]}
            single = after
            started = time.perf_counter()
            program, current, diagnostics = temporal.build(state["header"], history, state["attitudes"], state["model"], inputs,
                                                           state["force_cap"], state["clone_temporal_states"])
            after = solve_program(program, current, started)
            after["temporal_graph"] = diagnostics
            if state.get("shared_moments", False):
                parent = after
                started = time.perf_counter()
                program, current, diagnostics = temporal.build(state["header"], history, state["attitudes"], state["model"], inputs,
                                                               state["force_cap"], common_moment_refinement=True)
                after = solve_program(program, current, started)
                after["temporal_graph"] = diagnostics
                for original, axis in zip(parent["axes"], after["axes"]):
                    axis["temporal_parent_intersection"] = original["enclosure"]
                    axis["enclosure"] = list(a.intersection(axis["enclosure"], original["enclosure"]))
            for original, axis in zip(single["axes"], after["axes"]):
                axis["single_exposure_intersection"] = original["enclosure"]
                axis["enclosure"] = list(a.intersection(axis["enclosure"], original["enclosure"]))
        for old_axis, axis in zip(before["axes"], after["axes"]):
            axis["baseline_intersection"] = old_axis["enclosure"]
            axis["enclosure"] = list(a.intersection(axis["enclosure"], old_axis["enclosure"]))
        result = {"sequence": frame["sequence"], "evaluated_us": frame["evaluated_us"], "baseline": before, "force_exposure": after}
        if single:
            result["single_exposure"] = single
        if parent:
            result["temporal_parent"] = parent
        if independent:
            for original, axis in zip(independent["axes"], after["axes"]):
                axis["independent_force_intersection"] = original["enclosure"]
                axis["enclosure"] = list(a.intersection(axis["enclosure"], original["enclosure"]))
            result["independent_force"] = independent
        return {"result": result}
    except (ValueError, RuntimeError, KeyError, TypeError, ArithmeticError) as error:
        return {"failure": {"sequence": frame["sequence"], "evaluated_us": frame["evaluated_us"], "error": str(error)}}


_FRAME_STATE = None


def initialize_worker(state, guard):
    global _FRAME_STATE
    a.require(all(sha(Path(path).read_bytes()) == value for path, value in guard.items()), "graph worker source/input changed")
    _FRAME_STATE = state


def worker_frame(frame):
    return evaluate_frame(frame, _FRAME_STATE)


def evaluated_frames(frames, state, guard, workers):
    if workers == 1:
        for frame in frames:
            yield evaluate_frame(frame, state)
    else:
        # Explicit offline process parallelism, not different equations or
        # extra evidence. Map preserves the exact original frame ordering.
        with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context("spawn"),
                                 initializer=initialize_worker, initargs=(state, guard)) as pool:
            yield from pool.map(worker_frame, frames, chunksize=1)


def self_test(solver=False):
    fixture = a.analytic_fixture()
    frame = fixture[1]
    a.require(a.force_rows(frame, ()) == [], "empty extension adds force rows")
    cell = {"start_us": frame["nodes"][0]["time_us"], "end_us": frame["nodes"][-1]["time_us"], "local_delta_velocity_mps": [[0, 0]]*3}
    a.require(a.force_rows(frame, [cell]) == [(0, 1, [(0, 0)]*3)], "force edge mapping changed")
    for mutation in range(3):
        bad = copy.deepcopy(cell)
        if mutation == 0:
            bad["start_us"] += 1
        if mutation == 1:
            bad["end_us"] = bad["start_us"]
        if mutation == 2:
            bad["local_delta_velocity_mps"] = [[0, 0]]*2
        try:
            a.force_rows(frame, [bad])
        except ValueError:
            continue
        raise ValueError("invalid additional force constraint accepted")
    try:
        a.force_rows(frame, [cell, cell])
    except ValueError:
        pass
    else:
        raise ValueError("duplicate force observation accepted")
    norm_fixture = {"kind": "E28_complete_force_norm_refinement_not_qualification", "schema_version": 1,
                    "source_trace_sha256": "source", "original_force_report_sha256": "force",
                    "complete_source_certified": True, "source_failures": 0, "processed_segments": 1,
                    "total_source_segments": 1, "panels_per_segment": 16,
                    "segments": [{"segment": 1, "start_us": 1, "end_us": 2, "certified": True, "panels": 16,
                                  "original_norm_upper_mps2": 103, "subdivided_norm_upper_mps2": 35.1, "intersected_norm_upper_mps2": 35.1}],
                    "maximum_norm_upper_mps2": 35.1, "rounded_global_norm_cap_mps2": 36,
                    **{key: False for key in ("original_observations_changed", "physical_force_peak_measured", "observer_invoked", "control_admission", "physical_operations")}}
    observation = [{"start_us": 1, "end_us": 2}]
    a.require(norm_cap(norm_fixture, observation, "source", "force") == 36, "global norm rounding changed")
    for mutation in range(7):
        bad = copy.deepcopy(norm_fixture)
        if mutation == 0:
            bad["segments"][0]["certified"] = False
        if mutation == 1:
            bad["segments"][0]["end_us"] = 3
        if mutation == 2:
            bad["segments"][0]["intersected_norm_upper_mps2"] = float("nan")
        if mutation == 3:
            bad["processed_segments"] = 2
        if mutation == 4:
            bad["rounded_global_norm_cap_mps2"] = 35
        if mutation == 5:
            bad["physical_force_peak_measured"] = True
        if mutation == 6:
            bad["segments"][0]["segment"] = 2
        try:
            norm_cap(bad, observation, "source", "force")
        except ValueError:
            continue
        raise ValueError("invalid/incomplete/fitted norm certificate accepted")
    injected = [frame, dict(frame, sequence=frame["sequence"]+1)]
    serial = list(evaluated_frames(injected, {"by_start": {}}, {}, 1))
    parallel = list(evaluated_frames(injected, {"by_start": {}}, {}, 2))
    a.require(serial == parallel and len(parallel) == 2 and all("failure" in row for row in parallel), "parallel worker dropped/reordered failures")
    try:
        initialize_worker({}, {str(Path(__file__)): "0"*64})
    except ValueError:
        pass
    else:
        raise ValueError("changed worker source identity accepted")
    if solver:
        base, _ = a.build(frame, True)
        same, _ = a.build(frame, True, ())
        extended, _ = a.build(frame, True, [cell])
        a.require(base.bounds == same.bounds and base.rows == same.rows, "empty extension changed baseline graph")
        a.require(len(extended.rows) == len(base.rows)+2 and extended.bounds == base.bounds, "force rows replaced baseline constraints")
        result = solve(frame, [cell])
        a.require(result["axes"][0]["enclosure"][0] <= .1 <= result["axes"][0]["enclosure"][1], "constant velocity source excluded")
    print("E25-E31 graph extension self-test passed; 7 invalid norm certificates rejected; serial/parallel failure order identical; source mismatch rejected; all original constraints retained; control_admission=false")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("graph", "replay", "force-report", "packets", "motion-report", "motion-export", "source-trace", "source-closure", "projector"):
        parser.add_argument("--"+name, type=Path)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    parser.add_argument("--limit", type=int, help="diagnostic-only partial run; no full-reference score")
    parser.add_argument("--two-anchor", action="store_true", help="E27: intersect both actual endpoint attitude observations; offline only")
    parser.add_argument("--force-norm-report", type=Path, help="E29: explicitly declared profile 1226, independently pinned complete E28 norm certificate")
    parser.add_argument("--angular-lift", choices=("shared", "cloned"), help="E31 offline only: share actual attitude errors, or clone them between terms as an ablation")
    parser.add_argument("--frame-sequences", help="diagnostic-only comma-separated original sequence IDs; no complete score")
    parser.add_argument("--workers", type=int, default=1, help="1..4 deterministic offline processes; no estimator/deadline claim")
    parser.add_argument("--linked-gyro", action="store_true", help="E32 offline only: link consecutive original quaternion error variables to gyro integrals")
    parser.add_argument("--temporal-exposures", type=int, choices=(1, 2), default=1, help="E33 offline only: connect two adjacent original E32 exposure graphs")
    parser.add_argument("--clone-temporal-states", action="store_true", help="E33 ablation: retain independent E32 states and attitude registries between exposures")
    parser.add_argument("--refine-derived-bounds", action="store_true", help="E34 offline single-exposure pilot: propagate existing linear constraints, then add refined whole-cell moment hulls")
    parser.add_argument("--shared-moments", action="store_true", help="E35 offline only: refine the same physical moment variables; with two exposures, propagate after chronological linking")
    args = parser.parse_args()
    names = ("graph", "replay", "force_report", "packets", "motion_report", "motion_export", "source_trace", "source_closure", "projector")
    paths = [getattr(args, name) for name in names]
    if args.self_test or args.self_test_solver:
        a.require(not any(paths) and args.limit is None and not args.two_anchor and args.force_norm_report is None and args.angular_lift is None and args.frame_sequences is None and args.workers == 1 and not args.linked_gyro and args.temporal_exposures == 1 and not args.clone_temporal_states and not args.refine_derived_bounds and not args.shared_moments, "self-test takes no inputs")
        self_test(args.self_test_solver)
        return
    a.require(all(paths) and (args.limit is None or args.limit > 0) and 1 <= args.workers <= 4, "all nine source inputs/projector and bounded worker count required")
    a.require(not args.clone_temporal_states or args.temporal_exposures == 2, "temporal ablation requires the explicit two-exposure experiment")
    a.require(not args.shared_moments or (args.refine_derived_bounds and not args.clone_temporal_states),
              "common moments require explicit derived-bound refinement and shared physical states")
    dependency = [Path(__file__), Path(a.__file__), Path(a.h.__file__), Path(sys.modules[a.h.Program.__module__].__file__),
                  Path(scorer.__file__), *scorer.c._SOURCE_PATHS, POLICY, NORM_POLICY, *COMPILED]
    if args.force_norm_report:
        dependency.append(args.force_norm_report)
    angular_module = None
    if args.angular_lift:
        from support import native_shared_angular_graph as angular_module
        a.require(args.force_norm_report is not None and not args.two_anchor, "angular experiment requires explicit 1226 source; no mixed endpoint mode")
        policy = load(ANGULAR_POLICY.read_bytes())
        a.require(policy["purpose"] == "development_not_qualification" and policy["measurement_profile_revision"] == 1226 and
                  policy["inherits_force_norm_declaration_sha256"] == sha(NORM_POLICY.read_bytes()) and
                  policy["candidate_helper_sha256"] == sha(COMPILED[-2].read_bytes()) and policy["control_admission"] is False,
                  "unsupported angular policy or candidate model changed")
        dependency.extend([ANGULAR_POLICY, Path(angular_module.__file__), Path(angular_module.l.__file__),
                           Path(angular_module.l.m.__file__), Path(angular_module.l.m.p.__file__)])
    if args.linked_gyro:
        from support import native_linked_gyro_graph as gyro_module
        a.require(args.angular_lift is not None, "linked gyro requires the explicit angular-lift experiment")
        gyro_policy = load(GYRO_POLICY.read_bytes())
        a.require(gyro_policy["purpose"] == "development_not_qualification" and gyro_policy["measurement_profile_revision"] == 1226 and
                  gyro_policy["inherits_angular_declaration_sha256"] == sha(ANGULAR_POLICY.read_bytes()) and
                  gyro_policy["control_admission"] is False, "unsupported gyro endpoint declaration")
        dependency.extend([GYRO_POLICY, Path(gyro_module.__file__), Path(gyro_module.e.__file__)])
    if args.temporal_exposures == 2:
        from support import native_temporal_angular_graph as temporal_module
        a.require(args.angular_lift == "shared" and args.linked_gyro, "temporal experiment requires the original shared E32 graph")
        temporal_policy = load(TEMPORAL_POLICY.read_bytes())
        a.require(temporal_policy["purpose"] == "development_not_qualification" and
                  temporal_policy["measurement_profile_revision"] == 1226 and
                  temporal_policy["inherits_gyro_declaration_sha256"] == sha(GYRO_POLICY.read_bytes()) and
                  temporal_policy["maximum_exposures"] == 2 and
                  temporal_policy["maximum_original_fast_age_us"] == 50000 and
                  temporal_policy["maximum_original_range_age_us"] == 150000 and
                  temporal_policy["control_admission"] is False and temporal_policy["physical_operations"] is False,
                  "unsupported temporal angular declaration")
        dependency.extend([TEMPORAL_POLICY, Path(temporal_module.__file__)])
    if args.refine_derived_bounds:
        from support import native_refined_angular_graph as refinement_module
        a.require(args.angular_lift == "shared" and args.linked_gyro and (args.temporal_exposures == 1 or args.shared_moments),
                  "derived-box pilot requires the E32 graph or explicit common-moment chronological extension")
        refinement_policy = load(REFINEMENT_POLICY.read_bytes())
        a.require(refinement_policy["purpose"] == "development_not_qualification" and
                  refinement_policy["measurement_profile_revision"] == 1226 and
                  refinement_policy["inherits_gyro_declaration_sha256"] == sha(GYRO_POLICY.read_bytes()) and
                  refinement_policy["maximum_propagation_passes"] == 8 and
                  refinement_policy["control_admission"] is False and refinement_policy["physical_operations"] is False,
                  "unsupported derived-box refinement declaration")
        dependency.extend([REFINEMENT_POLICY, Path(refinement_module.__file__), Path(refinement_module.b.__file__)])
    if args.shared_moments:
        from support import native_moment_registry as moment_module
        moment_policy = load(MOMENT_POLICY.read_bytes())
        a.require(moment_policy["purpose"] == "development_not_qualification" and
                  moment_policy["measurement_profile_revision"] == 1226 and
                  moment_policy["inherits_refinement_declaration_sha256"] == sha(REFINEMENT_POLICY.read_bytes()) and
                  moment_policy["inherits_temporal_declaration_sha256"] == sha(TEMPORAL_POLICY.read_bytes()) and
                  moment_policy["maximum_propagation_passes"] == 8 and
                  moment_policy["control_admission"] is False and moment_policy["physical_operations"] is False,
                  "unsupported common physical moment declaration")
        dependency.extend([MOMENT_POLICY, Path(moment_module.__file__)])
    guard = {str(p): sha(p.read_bytes()) for p in dependency+paths}
    graph_data, replay_data, force_data, packets_data, motion_data, export, source, closure = [p.read_bytes() for p in paths[:-1]]
    replay = load(replay_data)
    a.require(replay["rotation_graph_dump_sha256"] == sha(graph_data), "graph/replay checksum mismatch")
    header, frames = a.validate([load(line) for line in graph_data.splitlines()], replay, True)
    inputs = force_inputs(load(force_data), force_data, packets_data, motion_data, header, args.two_anchor)
    if args.force_norm_report:
        inputs = refine_inputs(inputs, args.force_norm_report.read_bytes())
    projected = projections(args.projector, inputs)
    attitudes = angular_module.source_index([load(row) for row in packets_data.splitlines()]) if angular_module else None
    raw_force = {row["start_us"]: row for row in inputs["observations"]}
    by_start = {row["start_us"]: row for row in projected["rows"]}
    chosen = frames if args.limit is None else frames[:args.limit]
    if args.frame_sequences is not None:
        requested = [int(value) for value in args.frame_sequences.split(",")]
        a.require(args.limit is None and requested and len(set(requested)) == len(requested) and
                  set(requested) <= {frame["sequence"] for frame in frames}, "invalid/repeated diagnostic frame subset")
        chosen = [frame for frame in frames if frame["sequence"] in set(requested)]
    results, failures = [], []
    started = time.perf_counter()
    state = {"header": header, "by_start": by_start, "attitudes": attitudes,
             "model": projected.get("lift_model"), "raw_force": raw_force,
             "force_cap": inputs["force_norm_bound_mps2"], "angular_mode": args.angular_lift, "linked_gyro": args.linked_gyro}
    state.update(temporal_exposures=args.temporal_exposures, clone_temporal_states=args.clone_temporal_states,
                 refine_derived_bounds=args.refine_derived_bounds,
                 shared_moments=args.shared_moments,
                 previous_frames={frames[k]["sequence"]: frames[k-1] for k in range(1, len(frames))})
    for index, value in enumerate(evaluated_frames(chosen, state, guard, args.workers)):
        if "result" in value:
            a.require(value["result"]["sequence"] == chosen[index]["sequence"], "worker results reordered")
            results.append(value["result"])
        else:
            failures.append(value["failure"])
        if (index+1) % 64 == 0 or index+1 == len(chosen):
            print(json.dumps({"frames": index+1, "total": len(chosen), "failures": len(failures), "elapsed_s": time.perf_counter()-started}), file=sys.stderr, flush=True)
    scores = None
    if not failures and len(chosen) == len(frames):
        scores = {variant: score(replay, frames, results, variant, export, source, closure, inputs["profile_revision"]) for variant in ("baseline", "force_exposure")}
    a.require(guard == {str(p): sha(p.read_bytes()) for p in dependency+paths}, "source/input changed during graph audit")
    print(json.dumps({"kind": "E25_retained_force_exposure_outer_graph_not_qualification", "schema_version": 1,
        "profile_revision": inputs["profile_revision"], "source_trace_sha256": header["source_trace_sha256"], "original_frame_count": len(frames),
        "attempted_frames": len(chosen), "results": results, "failures": failures, "scores": scores,
        "selected_sequence_ids": [frame["sequence"] for frame in chosen],
        "offline_worker_count": args.workers, "deterministic_original_frame_order": True,
        "all_original_frames_attempted": len(chosen) == len(frames), "force_norm_bound_mps2": inputs["force_norm_bound_mps2"],
        "projection_anchor_rule": inputs.get("projection_anchor_rule", "start_observation"),
        "projection": projected, "source_and_input_sha256": guard, "elapsed_s": time.perf_counter()-started,
        "angular_lift_mode": args.angular_lift, "rotation_force_uncertainty_fully_shared": False,
        "temporal_exposures": args.temporal_exposures, "temporal_states_cloned": args.clone_temporal_states,
        "derived_bound_refinement": args.refine_derived_bounds,
        "common_physical_moments": args.shared_moments,
        "original_endpoint_errors_linked_to_gyro_integrals": args.linked_gyro,
        "original_acquisition_angle_shared_across_force_lever_camera": args.angular_lift == "shared", "stored_outer_LP_extrema_certified": True,
        "nonlinear_physical_feasibility_proved": False, "result_fed_to_estimator": False,
        "native_qualified": False, "control_admission": False, "physical_operations": False}, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OSError, OverflowError, RuntimeError, subprocess.CalledProcessError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(1)
