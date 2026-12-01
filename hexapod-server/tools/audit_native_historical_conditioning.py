#!/usr/bin/env python3
"""Bounded offline history-retention study; no runtime, freshness or authority change."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import sys
import time

import audit_native_gait_force_graph as force
import audit_native_attitude_norm as norm
from support import native_shared_angular_graph as angular
from support import native_temporal_angular_graph as original
from support import native_historical_conditioning as history

ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify(guard):
    for name, expected in guard.items():
        path = Path(name)
        if not path.is_absolute():
            force.a.require(path.parts[0] == "build-tests", "unsupported relative parent guard")
            path = ROOT/"hexapod-server"/path
        force.a.require(sha(path) == expected, "source/input changed: "+name)


def source_guard():
    tools = Path(__file__).resolve().parent
    paths = {Path(__file__).resolve()}
    for module in list(sys.modules.values()):
        filename = getattr(module, "__file__", None)
        if filename and Path(filename).resolve().is_relative_to(tools):
            paths.add(Path(filename).resolve())
    return {str(path): sha(path) for path in sorted(paths) if path.suffix == ".py"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("sensitivity", "parent", "graph", "packets", "force-report", "motion-report", "force-norm-report"):
        parser.add_argument("--"+name, required=True, type=Path)
    parser.add_argument("--sensitivity-sha256", required=True)
    parser.add_argument("--sequence", required=True, type=int)
    parser.add_argument("--depths", nargs="+", type=int, default=[2, 3, 4, 6], choices=range(2, 9))
    args = parser.parse_args()
    paths = [getattr(args, name) for name in ("sensitivity", "parent", "graph", "packets", "force_report", "motion_report", "force_norm_report")]
    guard = {str(path.resolve()): sha(path) for path in paths}
    guard.update(source_guard())
    force.a.require(sha(args.sensitivity) == args.sensitivity_sha256, "sensitivity checksum mismatch")
    sensitivity = force.load(args.sensitivity.read_bytes())
    force.a.require(sensitivity["kind"] == "C2_angular_calibration_partial_sensitivity_not_qualification" and
                    sensitivity["sequence"] == args.sequence and sensitivity["control_admission"] is False,
                    "wrong baseline sequence/scope")
    verify(sensitivity["source_and_input_sha256"])
    for path in paths[1:]:
        force.a.require(sensitivity["source_and_input_sha256"].get(str(path.resolve())) == sha(path),
                        "baseline did not pin input")
    parent = force.load(args.parent.read_bytes())
    verify(parent["source_and_input_sha256"])
    baseline = next(row for row in sensitivity["results"] if row["error_factor"] == "1")
    context, frames = force.a.validate([force.load(row) for row in args.graph.read_bytes().splitlines()])
    index = next(k for k, frame in enumerate(frames) if frame["sequence"] == args.sequence)
    force.a.require(index+1 >= max(args.depths), "insufficient original contiguous history")
    packets = [force.load(row) for row in args.packets.read_bytes().splitlines()]
    force.a.require(hashlib.sha256(args.packets.read_bytes()).hexdigest() == context["packets_sha256"],
                    "original packet checksum mismatch")
    inputs = force.refine_inputs(force.force_inputs(force.load(args.force_report.read_bytes()),
             args.force_report.read_bytes(), args.packets.read_bytes(), args.motion_report.read_bytes(), context),
             args.force_norm_report.read_bytes())
    raw = {row["start_us"]: row for row in inputs["observations"]}
    projected = {row["start_us"]: row for row in parent["projection"]["rows"]}
    attitudes = angular.source_index(packets)
    model = parent["projection"]["lift_model"]
    def forces_for(selected):
        result = {}
        for frame in selected:
            chosen = force.selected(frame, projected)
            result[frame["sequence"]] = {"projected": chosen, "raw": [raw[row["start_us"]] for row in chosen]}
        return result

    # First prove the generalized composition has not changed the frozen
    # two-exposure equations, boxes, variable order or objective.
    selected = frames[index-1:index+1]
    selected_forces = forces_for(selected)
    history.packet_admissions(history.canonical(context, selected), packets)
    base = force.a.h.HorizonProgram
    try:
        force.a.h.HorizonProgram = norm.NormProgram
        old, old_current, _ = original.build(context, selected, attitudes, model, selected_forces,
                    inputs["force_norm_bound_mps2"], common_moment_refinement=True)
    finally:
        force.a.h.HorizonProgram = base
    new, new_current, _ = history.build(context, selected, attitudes, model, selected_forces,
                                      inputs["force_norm_bound_mps2"], norm.NormProgram)
    old.apply_cuts(); new.apply_cuts()
    force.a.require(old.bounds == new.bounds and old.rows == new.rows and old_current == new_current,
                    "historical builder changed original two-exposure equations")
    started = time.perf_counter()
    solved = force.solve_program(new, new_current, started)
    expected = [row["enclosure"] for row in baseline["solve"]["axes"]]
    force.a.require([row["enclosure"] for row in solved["axes"]] == expected,
                    "exact original baseline not reproduced")
    results = [{"depth": 2, "status": "original_baseline_exactly_reproduced", "solve": solved,
                "combined_enclosure": expected}]
    combined = expected
    for depth in sorted(set(args.depths)-{2}):
        started = time.perf_counter()
        selected = history.canonical(context, frames[index-depth+1:index+1])
        receipt = history.packet_admissions(selected, packets)
        try:
            program, current, diagnostics = history.build(context, selected, attitudes, model,
                forces_for(selected), inputs["force_norm_bound_mps2"], norm.NormProgram)
            solved = force.solve_program(program, current, started)
            combined = [list(force.a.intersection(row["enclosure"], old_interval))
                        for row, old_interval in zip(solved["axes"], combined)]
            result = {"depth": depth, "status": "certified_stored_relaxation_outer_bounds_only",
                      "solve": solved, "diagnostics": diagnostics}
        except (ValueError, RuntimeError) as error:
            # Numerical failures are not evidence that a history is impossible.
            result = {"depth": depth, "status": "unresolved_retain_previous_outer_interval",
                      "error": str(error), "elapsed_s": time.perf_counter()-started}
        result.update(original_receipts=receipt, combined_enclosure=combined,
                      max_full_width_mps=max(hi-lo for lo, hi in combined))
        results.append(result)
    verify(guard); verify(sensitivity["source_and_input_sha256"]); verify(parent["source_and_input_sha256"])
    return {"schema_version": 1, "kind": "historical_conditioning_v1_development_not_qualification",
            "sequence": args.sequence, "source_trace_sha256": context["source_trace_sha256"],
            "two_exposure_model_and_bounds_exactly_reproduced": True,
            "retention_contract_changed_in_experiment_only": True,
            "old_observation_timestamps_or_error_bounds_changed": False,
            "supported_scope": "uninterrupted_single_synthetic_epoch; no fault recovery or marginalized prior",
            "current_query_us_unchanged": frames[index]["evaluated_us"],
            "results": results, "source_and_input_sha256": guard,
            "all_continuous_time_nonlinear_constraints_represented": False,
            "full_nonlinear_feasibility_proved": False, "native_qualification": False,
            "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    print(json.dumps(main(), allow_nan=False))
