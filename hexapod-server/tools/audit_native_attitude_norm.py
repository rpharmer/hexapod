#!/usr/bin/env python3
"""E38 necessary Cayley-error ball cuts on a pinned E35 graph, offline only.

The sensor angle allowance is unchanged. This intersects the old coordinate
box with supporting halfspaces of the SAME Euclidean ball, not a smaller ball.
All old variables, rows and certificates remain. This is not an online method.
"""
import argparse
from fractions import Fraction as F
import inspect
import itertools
import json
import math
from pathlib import Path
import time

import audit_native_gait_force_graph as a
import audit_native_temporal_angular_graph as source
from support import native_shared_angular_graph as angular
from support import native_small_angle_lift as l
from support import native_temporal_angular_graph as temporal

BASE = a.a.h.HorizonProgram


def directions():
    result = []
    for row in itertools.product(range(-2, 3), repeat=3):
        nonzero = [v for v in row if v]
        if nonzero and nonzero[0] > 0 and math.gcd(*row) == 1:
            result.append(row)
    return result


def radius_in_direction(bound, direction):
    norm = l.m.sqrt_endpoint(F(sum(v*v for v in direction)), True)
    return l.h.rounded(F(bound)*norm, True)


class NormProgram(BASE):
    def __init__(self):
        super().__init__()
        self.angle_groups = {}
        self.norm_cut_count = 0
        self.cuts_applied = False

    def variable(self, bounds):
        caller = inspect.currentframe().f_back
        owner = caller.f_back
        value = super().variable(bounds)
        if caller.f_code.co_name == "<genexpr>" and owner.f_code.co_name == "get":
            registry = owner.f_locals.get("self")
            if isinstance(registry, l.AttitudeVariables):
                key = (id(registry), owner.f_locals["family"])
                group = self.angle_groups.setdefault(key, {"variables": [], "radius": registry.bound})
                group["variables"].append(value)
        return value

    def apply_cuts(self):
        if self.cuts_applied:
            return
        self.cuts_applied = True
        old_bounds, old_rows = list(self.bounds), list(self.rows)
        for group in self.angle_groups.values():
            variables, radius = group["variables"], group["radius"]
            l.require(len(variables) == 3 and len(set(variables)) == 3, "malformed physical attitude family")
            for direction in directions():
                if sum(bool(v) for v in direction) == 1:
                    continue  # Already present as the original coordinate box.
                bound = radius_in_direction(radius, direction)
                self.row(dict(zip(variables, direction)), (-bound, bound))
                self.norm_cut_count += 1
        l.require(self.bounds == old_bounds and self.rows[:len(old_rows)] == old_rows,
                  "norm cuts changed old variables, bounds or rows")

    def solve(self, objective, sign=1):
        self.apply_cuts()
        return super().solve(objective, sign)


def challenge(solver):
    checked = 0
    radius = F(1, 200)
    for point in itertools.product(range(-4, 5), repeat=3):
        v = [radius*F(x, 4) for x in point]
        if sum(x*x for x in v) > radius*radius:
            continue
        for direction in directions():
            bound = radius_in_direction(radius, direction)
            l.require(abs(sum(x*d for x, d in zip(v, direction))) <= F(bound), "legal ball point excluded")
            checked += 1
    corner = [radius]*3
    l.require(sum(corner) > F(radius_in_direction(radius, (1, 1, 1))), "box-only corner not separated")
    results = None
    if solver:
        try:
            a.a.h.HorizonProgram = NormProgram
            results = source.challenge(True, shared_moments=True)
        finally:
            a.a.h.HorizonProgram = BASE
    return {"kind": "E38_same_attitude_ball_outer_polytope_challenge_not_qualification", "schema_version": 1,
            "exact_rational_ball_checks": checked, "directions": len(directions()),
            "old_ball_radius_unchanged": True, "synthetic_box_corner_separated": True,
            "continuous_source_and_nonzero_error_challenge": results,
            "control_admission": False, "physical_operations": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    for name in ("report", "graph", "packets", "force-report", "motion-report", "force-norm-report"):
        parser.add_argument("--"+name, type=Path)
    parser.add_argument("--report-sha256")
    parser.add_argument("--sequence", type=int)
    args = parser.parse_args()
    own_guard = a.sha(Path(__file__).read_bytes())
    if args.self_test or args.self_test_solver:
        print(json.dumps(challenge(args.self_test_solver), allow_nan=False));return
    paths = [getattr(args, key) for key in ("report", "graph", "packets", "force_report", "motion_report", "force_norm_report")]
    l.require(all(p is not None for p in paths) and args.sequence is not None, "explicit pinned E35 inputs required")
    data = args.report.read_bytes();report = a.load(data)
    l.require(a.sha(data) == args.report_sha256 and report["common_physical_moments"] is True and
              report["temporal_exposures"] == 2 and report["temporal_states_cloned"] is False and
              report["failures"] == [] and report["control_admission"] is False, "wrong pilot scope/checksum")
    guard = report["source_and_input_sha256"]
    l.require(all(a.sha(Path(p).read_bytes()) == digest for p, digest in guard.items()), "pilot source/input changed")
    l.require(all(guard.get(str(p.resolve())) == a.sha(p.read_bytes()) for p in paths[1:]), "unbound pilot input")
    header, frames = a.a.validate([a.load(line) for line in args.graph.read_bytes().splitlines()])
    index = next((k for k, frame in enumerate(frames) if frame["sequence"] == args.sequence), None)
    l.require(index is not None and args.sequence in report["selected_sequence_ids"], "unscored pilot query")
    history = frames[max(0, index-1):index+1]
    fdata, pdata, mdata = args.force_report.read_bytes(), args.packets.read_bytes(), args.motion_report.read_bytes()
    inputs = a.refine_inputs(a.force_inputs(a.load(fdata), fdata, pdata, mdata, header), args.force_norm_report.read_bytes())
    raw = {row["start_us"]: row for row in inputs["observations"]}
    projected = {row["start_us"]: row for row in report["projection"]["rows"]}
    forces = {}
    for frame in history:
        chosen = a.selected(frame, projected)
        forces[frame["sequence"]] = {"projected": chosen, "raw": [raw[row["start_us"]] for row in chosen]}
    attitudes = angular.source_index([a.load(line) for line in pdata.splitlines()])
    model, cap = report["projection"]["lift_model"], inputs["force_norm_bound_mps2"]
    l.require(cap == report["force_norm_bound_mps2"], "force-cap identity")
    started = time.perf_counter()
    normal, expected, _ = temporal.build(header, history, attitudes, model, forces, cap, common_moment_refinement=True)
    try:
        a.a.h.HorizonProgram = NormProgram
        p, current, diagnostics = temporal.build(header, history, attitudes, model, forces, cap, common_moment_refinement=True)
    finally:
        a.a.h.HorizonProgram = BASE
    l.require(normal.bounds == p.bounds and normal.rows == p.rows and expected == current,
              "angle identification changed original graph")
    before = a.solve_program(normal, expected, started)
    after = a.solve_program(p, current, started)
    l.require(p.angle_groups and p.norm_cut_count and normal.rows == p.rows[:len(normal.rows)], "old graph not retained")
    for old, axis in zip(before["axes"], after["axes"]):
        axis["original_certificate_intersection"] = old["enclosure"]
        axis["enclosure"] = list(a.a.intersection(axis["enclosure"], old["enclosure"]))
    l.require(all(a.sha(Path(path).read_bytes()) == digest for path, digest in guard.items()) and
              a.sha(Path(__file__).read_bytes()) == own_guard, "source changed during norm-cut audit")
    print(json.dumps({"schema_version": 1, "kind": "E38_same_attitude_ball_pilot_not_qualification",
        "pilot_sha256": a.sha(data), "sequence": args.sequence, "source_trace_sha256": header["source_trace_sha256"],
        "original": before, "same_ball_polytope": after, "graph": diagnostics,
        "physical_angle_families": len(p.angle_groups), "additional_rows": p.norm_cut_count,
        "directions": len(directions()), "ball_radius_unchanged": True, "all_original_rows_and_bounds_retained": True,
        "nonlinear_feasibility_proved": False, "control_admission": False, "physical_operations": False,
        "auditor_sha256": own_guard, "source_and_input_sha256": guard,
        "elapsed_s": time.perf_counter()-started}, allow_nan=False))


if __name__ == "__main__":
    main()
