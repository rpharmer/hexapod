#!/usr/bin/env python3
"""Offline necessary multi-span angular closure on a pinned history result."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import audit_native_historical_conditioning as audit
from support import native_gyro_span_closure as spans


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("history-report", "parent", "graph", "packets", "force-report", "motion-report", "force-norm-report"):
        parser.add_argument("--"+name, required=True, type=Path)
    parser.add_argument("--history-report-sha256", required=True)
    parser.add_argument("--depth", type=int, choices=(2, 8), required=True)
    args = parser.parse_args()
    paths = [getattr(args, name) for name in ("history_report", "parent", "graph", "packets", "force_report", "motion_report", "force_norm_report")]
    guard = {str(path.resolve()): audit.sha(path) for path in paths}
    guard.update(audit.source_guard())
    audit.force.a.require(audit.sha(args.history_report) == args.history_report_sha256, "history report checksum mismatch")
    report = audit.force.load(args.history_report.read_bytes())
    audit.force.a.require(report["kind"] == "historical_conditioning_v1_development_not_qualification" and
                          report["control_admission"] is False and report["two_exposure_model_and_bounds_exactly_reproduced"] is True,
                          "invalid historical baseline")
    audit.verify(report["source_and_input_sha256"])
    for path in paths[1:]:
        audit.force.a.require(report["source_and_input_sha256"].get(str(path.resolve())) == audit.sha(path),
                              "unbound original span input")
    old = next(row for row in report["results"] if row["depth"] == args.depth)
    audit.force.a.require(old["status"] in ("original_baseline_exactly_reproduced", "certified_stored_relaxation_outer_bounds_only"),
                          "unresolved history is not a span baseline")
    parent = audit.force.load(args.parent.read_bytes())
    audit.verify(parent["source_and_input_sha256"])
    context, frames = audit.force.a.validate([audit.force.load(row) for row in args.graph.read_bytes().splitlines()])
    index = next(k for k, frame in enumerate(frames) if frame["sequence"] == report["sequence"])
    selected = audit.history.canonical(context, frames[index-args.depth+1:index+1])
    audit.force.a.require(len(selected) == args.depth, "missing original history")
    packets = [audit.force.load(row) for row in args.packets.read_bytes().splitlines()]
    receipt = audit.history.packet_admissions(selected, packets)
    inputs = audit.force.refine_inputs(audit.force.force_inputs(audit.force.load(args.force_report.read_bytes()),
        args.force_report.read_bytes(), args.packets.read_bytes(), args.motion_report.read_bytes(), context), args.force_norm_report.read_bytes())
    raw = {row["start_us"]: row for row in inputs["observations"]}
    projected = {row["start_us"]: row for row in parent["projection"]["rows"]}
    forces = {}
    for frame in selected:
        chosen = audit.force.selected(frame, projected)
        forces[frame["sequence"]] = {"projected": chosen, "raw": [raw[row["start_us"]] for row in chosen]}
    attitudes = audit.angular.source_index(packets)
    model = parent["projection"]["lift_model"]
    captured = []
    def collect(program, state, frame):
        captured.append((state, frame))
    started = time.perf_counter()
    program, current, diagnostics = audit.history.build(context, selected, attitudes, model, forces,
                                       inputs["force_norm_bound_mps2"], audit.norm.NormProgram, witness=collect)
    audit.force.a.require(len(captured) == args.depth, "missing original span states")
    before_bounds, before_rows = list(program.bounds), list(program.rows)
    span_reports = [spans.constrain(program, state, frame, context, attitudes, model) for state, frame in captured]
    audit.force.a.require(program.bounds == before_bounds and program.rows[:len(before_rows)] == before_rows,
                          "span closure changed original variables or rows")
    solved, error = None, None
    combined = old["combined_enclosure"]
    try:
        solved = audit.force.solve_program(program, current, started)
        combined = [list(audit.force.a.intersection(row["enclosure"], previous))
                    for row, previous in zip(solved["axes"], combined)]
    except (ValueError, RuntimeError) as failure:
        error = str(failure)  # Retain the entire prior outer enclosure.
    audit.verify(guard); audit.verify(report["source_and_input_sha256"]); audit.verify(parent["source_and_input_sha256"])
    before = max(hi-lo for lo, hi in old["combined_enclosure"])
    after = max(hi-lo for lo, hi in combined)
    return {"schema_version": 1, "kind": "gyro_nonadjacent_span_closure_not_qualification",
            "sequence": report["sequence"], "depth": args.depth,
            "status": "certified_stored_relaxation_outer_bounds_only" if solved else "unresolved_retained_prior_outer_interval",
            "solve": solved, "error": error, "prior_max_full_width_mps": before,
            "combined_enclosure": combined, "max_full_width_mps": after,
            "relative_improvement": 1-after/before, "ten_percent_research_effort_screen_passed": after <= .9*before,
            "all_original_rows_and_bounds_retained": True, "new_independent_observations": 0,
            "span_reports": span_reports, "history_diagnostics": diagnostics, "original_receipts": receipt,
            "source_and_input_sha256": guard, "elapsed_s": time.perf_counter()-started,
            "nonlinear_physical_feasibility_proved": False, "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    print(json.dumps(main(), allow_nan=False))
