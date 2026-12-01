#!/usr/bin/env python3
"""E37 exact certificate accounting of a pinned E35 pilot, diagnostic only.

Signed Lagrangian contributions are NOT physical uncertainty variances or
nonlinear feasible-motion witnesses. Redundant finite bounds can produce large
cancelling contributions. No rows, domains or objective equations are changed.
"""
import argparse
from collections import defaultdict
from fractions import Fraction as F
import hashlib
import inspect
import json
from pathlib import Path
import time

import audit_native_gait_force_graph as a
from support import native_shared_angular_graph as angular
from support import native_temporal_angular_graph as temporal

BASE = a.a.h.HorizonProgram


class RecordedProgram(BASE):
    def __init__(self):
        super().__init__()
        self.provenance = []
        self.variable_provenance = []

    def variable(self, bounds):
        caller = inspect.currentframe().f_back
        self.variable_provenance.append((str(Path(caller.f_code.co_filename).resolve()),
                                         caller.f_lineno, "column_bound:"+caller.f_code.co_name))
        return super().variable(bounds)

    def row(self, entries, bounds):
        caller = inspect.currentframe().f_back
        source = Path(caller.f_code.co_filename)
        self.provenance.append((str(source.resolve()), caller.f_lineno, caller.f_code.co_name))
        return super().row(entries, bounds)


def account(program, objective, sign, dual, provenance):
    a.a.require(sign in (-1, 1) and len(dual) == len(program.rows) == len(provenance), "certificate dimensions")
    residual = [F(objective.get(k, 0))*sign for k in range(len(program.bounds))]
    groups = defaultdict(lambda: {"center": F(0), "radius_penalty": F(0), "terms": 0})
    def add(key, coefficient, bounds):
        lo, hi = map(F, bounds)
        row = groups[key]
        row["center"] += coefficient*(lo+hi)/2
        row["radius_penalty"] += abs(coefficient)*(hi-lo)/2
        row["terms"] += int(bool(coefficient))
    for y, (entries, bounds), origin in zip(dual, program.rows, provenance):
        y = F(y)
        if y:
            add(origin, y, bounds)
            for variable, coefficient in entries.items():
                residual[variable] -= y*F(coefficient)
    origins = getattr(program, "variable_provenance", [("column_residual", 0, "exact_remaining_coefficient")]*len(program.bounds))
    for coefficient, bounds, origin in zip(residual, program.bounds, origins):
        if coefficient:
            add(origin, coefficient, bounds)
    lower = sum((row["center"]-row["radius_penalty"] for row in groups.values()), F(0))
    return lower, groups


def solve(program, variable):
    answers, decompositions = [], []
    for sign in (1, -1):
        bound, info = program.solve({variable: 1}, sign)
        lower, groups = account(program, {variable: 1}, sign,
                                program.h.getSolution().row_dual, program.provenance)
        expected = a.a.h.rounded(lower) if sign == 1 else a.a.h.rounded(-lower, True)
        a.a.require(expected == bound == info["exact_rational_Lagrangian_bound"], "exact certificate accounting mismatch")
        answers.append(bound);decompositions.append((lower, groups))
    rows = []
    identities = set(decompositions[0][1]) | set(decompositions[1][1])
    total = F(0)
    for origin in sorted(identities):
        width, items = F(0), []
        for _, groups in decompositions:
            group = groups.get(origin, {"center": F(0), "radius_penalty": F(0), "terms": 0})
            width -= group["center"]-group["radius_penalty"]
            items.append({k: float(v) if isinstance(v, F) else v for k, v in group.items()})
        total += width
        path, line, function = origin
        source = Path(path)
        text = source.read_text().splitlines()[line-1].strip() if line and source.is_file() else ""
        rows.append({"source": path, "line": line, "function": function, "source_text": text,
                     "signed_width_contribution_mps": float(width), "min_and_negative_max": items})
    exact_width = -sum((item[0] for item in decompositions), F(0))
    a.a.require(total == exact_width, "group sums not equal to exact certificate width")
    return {"enclosure": answers, "exact_unrounded_width": str(exact_width),
            "rows": sorted(rows, key=lambda row: -abs(row["signed_width_contribution_mps"]))}


def self_test():
    class Fake:
        rows = [({0: 1}, (2, 3))]
        bounds = [(0, 10)]
    lower, groups = account(Fake(), {0: 1}, 1, [1], [("toy", 1, "row")])
    upper, _ = account(Fake(), {0: 1}, -1, [-1], [("toy", 1, "row")])
    a.a.require(lower == 2 and upper == -3 and groups[("toy", 1, "row")]["radius_penalty"] == F(1, 2), "exact toy accounting")
    class Redundant:
        rows = [({0: 1}, (0, 10)), ({0: 1}, (0, 10))]
        bounds = [(2, 3)]
    lower, groups = account(Redundant(), {0: 1}, 1, [1000, -1000], [("a", 1, "row"), ("b", 2, "row")])
    a.a.require(lower == -9998 and sum(row["radius_penalty"] for row in groups.values()) > 10000,
                "redundant-bound cancellation counterexample lost")
    print("E37 exact certificate-accounting tests pass; signed contributions are not noise variances")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    for name in ("report", "graph", "packets", "force-report", "motion-report", "force-norm-report"):
        parser.add_argument("--"+name, type=Path)
    parser.add_argument("--report-sha256")
    parser.add_argument("--sequence", type=int)
    args = parser.parse_args()
    own_guard = a.sha(Path(__file__).read_bytes())
    if args.self_test:
        self_test();return
    paths = [getattr(args, key) for key in ("report", "graph", "packets", "force_report", "motion_report", "force_norm_report")]
    a.a.require(all(path is not None for path in paths) and args.sequence is not None, "explicit pinned pilot and inputs required")
    data = args.report.read_bytes()
    a.a.require(a.sha(data) == args.report_sha256, "pilot checksum mismatch")
    report = a.load(data)
    a.a.require(report["common_physical_moments"] is True and report["temporal_exposures"] == 2 and
                report["temporal_states_cloned"] is False and report["derived_bound_refinement"] is True and
                report["failures"] == [] and report["control_admission"] is False, "requires successful explicit E35 temporal pilot")
    guard = report["source_and_input_sha256"]
    a.a.require(all(a.sha(Path(path).read_bytes()) == value for path, value in guard.items()), "pilot source/input changed")
    a.a.require(all(guard.get(str(path.resolve())) == a.sha(path.read_bytes()) for path in paths[1:]), "input not in pinned pilot")
    graph = [a.load(line) for line in args.graph.read_bytes().splitlines()]
    header, frames = a.a.validate(graph)
    selected = next((frame for frame in frames if frame["sequence"] == args.sequence), None)
    a.a.require(selected is not None and args.sequence in report["selected_sequence_ids"], "unscored pilot query")
    index = frames.index(selected)
    history = frames[max(0, index-1):index+1]
    fdata, pdata, mdata = args.force_report.read_bytes(), args.packets.read_bytes(), args.motion_report.read_bytes()
    inputs = a.refine_inputs(a.force_inputs(a.load(fdata), fdata, pdata, mdata, header), args.force_norm_report.read_bytes())
    a.a.require(inputs["force_norm_bound_mps2"] == report["force_norm_bound_mps2"], "force-cap identity")
    raw = {row["start_us"]: row for row in inputs["observations"]}
    projected = {row["start_us"]: row for row in report["projection"]["rows"]}
    forces = {}
    for frame in history:
        chosen = a.selected(frame, projected)
        forces[frame["sequence"]] = {"projected": chosen, "raw": [raw[row["start_us"]] for row in chosen]}
    attitudes = angular.source_index([a.load(line) for line in pdata.splitlines()])
    model, cap = report["projection"]["lift_model"], inputs["force_norm_bound_mps2"]
    started = time.perf_counter()
    normal, expected, _ = temporal.build(header, history, attitudes, model, forces, cap, common_moment_refinement=True)
    captures = []
    def capture(p, state, frame):
        captures.append(state)
    try:
        a.a.h.HorizonProgram = RecordedProgram
        program, current, diagnostics = temporal.build(header, history, attitudes, model, forces, cap,
            witness=capture, common_moment_refinement=True)
    finally:
        a.a.h.HorizonProgram = BASE
    a.a.require(normal.bounds == program.bounds and normal.rows == program.rows and expected == current,
                "instrumentation changed equations, domains or objectives")
    current_results = [solve(program, variable) for variable in current]
    endpoint_results = [solve(program, variable) for variable in captures[-1]["endpoint"]]
    a.a.require(all(a.sha(Path(path).read_bytes()) == value for path, value in guard.items()), "inputs changed during accounting")
    a.a.require(a.sha(Path(__file__).read_bytes()) == own_guard, "accounting source changed during audit")
    source_paths = {Path(__file__), *(Path(row[0]) for row in program.provenance),
                    *(Path(row[0]) for row in program.variable_provenance)}
    print(json.dumps({"schema_version": 1, "kind": "E37_exact_outer_certificate_accounting_not_qualification",
        "pilot_sha256": a.sha(data), "sequence": args.sequence, "source_trace_sha256": header["source_trace_sha256"],
        "current": current_results, "exposure_endpoint": endpoint_results, "graph": diagnostics,
        "model_identical_with_and_without_instrumentation": True, "exact_group_sum_checks": True,
        "signed_contributions_are_physical_uncertainty_variances": False,
        "nonlinear_feasibility_proved": False, "control_admission": False, "physical_operations": False,
        "source_sha256": {str(p): a.sha(p.read_bytes()) for p in sorted(source_paths)},
        "elapsed_s": time.perf_counter()-started}, allow_nan=False))


if __name__ == "__main__":
    main()
