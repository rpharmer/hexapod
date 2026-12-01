#!/usr/bin/env python3
"""Offline linear-relaxation oracle. Never imported by the server/observer.

Requires highspy only for solving. Numerical LP results are diagnostic, not
certified nonlinear continuous-time physical enclosures or control admission.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path


def box(value):
    if not isinstance(value, list) or len(value) != 2:
        raise ValueError("box shape")
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in value) or value[0] > value[1]:
        raise ValueError("invalid box")
    return tuple(value)


def boxes(values, count):
    if not isinstance(values, list) or len(values) != count:
        raise ValueError("matrix shape")
    return [box(x) for x in values]


def validate(data):
    if data.get("schema_version") != 1 or data.get("kind") != "E7_coupled_increment_linear_relaxation_not_qualification":
        raise ValueError("unsupported graph schema")
    if data.get("acquisition_uncertainty_us") != 0:
        raise ValueError("uncertain acquisition unsupported by this diagnostic; no midpoint substitution")
    if data.get("truth_passed_to_dump") is not False or data.get("qualification_admitted") is not False:
        raise ValueError("scope mismatch")
    if data.get("physical_operations") is not False or data.get("all_continuous_time_nonlinear_constraints_represented") is not False:
        raise ValueError("diagnostic scope mismatch")
    if type(data.get("original_flow_sequence")) is not int or data["original_flow_sequence"] <= 0:
        raise ValueError("flow identity")
    for key in ("packets_sha256", "candidate_contract_sha256", "source_trace_sha256"):
        value = data[key]
        if not isinstance(value, str) or len(value) != 64 or any(c not in "0123456789abcdef" for c in value):
            raise ValueError("invalid context digest")
    edges, nodes = data["edges"], data["nodes"]
    if not 1 <= len(edges) <= 64 or len(nodes) != len(edges) + 1:
        raise ValueError("graph dimensions")
    for k, node in enumerate(nodes):
        if type(node["time_us"]) is not int or node["time_us"] <= 0 or (k and node["time_us"] <= nodes[k-1]["time_us"]):
            raise ValueError("node time order")
        for key in ("body", "IMU", "lever"):
            boxes(node[key], 2)
    for k, edge in enumerate(edges):
        dt = box(edge["dt_s"])
        seconds = (nodes[k+1]["time_us"] - nodes[k]["time_us"]) * 1e-6
        if dt[0] <= 0 or not dt[0] <= seconds <= dt[1]:
            raise ValueError("edge duration")
        for key in ("body_a", "body_delta", "IMU_delta"):
            boxes(edge[key], 2)
        boxes(edge["A"], 4)
    for key in ("body", "IMU"):
        if any(box(value) != (0, 0) for value in nodes[-1][key]):
            raise ValueError("relative endpoint must be zero")
    boxes(data["selected_body_motion_integral"], 2)
    if nodes[-1]["time_us"] != data["original_flow_latest_end_us"] or data["original_flow_latest_end_us"] != data["original_flow_earliest_end_us"]:
        raise ValueError("exposure endpoint mismatch")
    return data


def add(a, b):
    return a[0] + b[0], a[1] + b[1]


def scale(a, value):
    return tuple(sorted((a[0]*value, a[1]*value)))


def product(a, b):
    values = [x*y for x in a for y in b]
    return min(values), max(values)


def intersection(a, b):
    result = max(a[0], b[0]), min(a[1], b[1])
    if result[0] > result[1]:
        raise ValueError("empty diagnostic intersection")
    return result


class Program:
    def __init__(self):
        import highspy
        import numpy as np
        self.hs, self.np = highspy, np
        self.h = highspy.Highs()
        for name, value in (("output_flag", False), ("threads", 1), ("parallel", "off"), ("solver", "simplex"),
                            ("primal_feasibility_tolerance", 1e-9), ("dual_feasibility_tolerance", 1e-9)):
            if self.h.setOptionValue(name, value) != highspy.HighsStatus.kOk:
                raise RuntimeError("HiGHS option rejected")
        self.bounds, self.rows = [], []

    def variable(self, bounds):
        bounds = box(list(bounds))
        if self.h.addVar(*bounds) != self.hs.HighsStatus.kOk:
            raise RuntimeError("HiGHS variable rejected")
        self.bounds.append(bounds)
        return len(self.bounds)-1

    def row(self, entries, bounds):
        entries = {i: c for i, c in entries.items() if c}
        if self.h.addRow(bounds[0], bounds[1], len(entries), self.np.asarray(list(entries), dtype=self.np.int32),
                         self.np.asarray(list(entries.values()), dtype=float)) != self.hs.HighsStatus.kOk:
            raise RuntimeError("HiGHS row rejected")
        self.rows.append((entries, bounds))

    def solve(self, objective, sign=1):
        for k in range(len(self.bounds)):
            self.h.changeColCost(k, objective.get(k, 0)*sign)
        self.h.run()
        if self.h.getModelStatus() != self.hs.HighsModelStatus.kOptimal:
            raise RuntimeError("LP relaxation not optimal: " + self.h.modelStatusToString(self.h.getModelStatus()))
        solution, info = self.h.getSolution(), self.h.getInfo()
        x = solution.col_value
        violation = max([0.] + [max(lo-x[k], x[k]-hi) for k, (lo, hi) in enumerate(self.bounds)])
        for entries, (lo, hi) in self.rows:
            value = math.fsum(c*x[k] for k, c in entries.items())
            violation = max(violation, lo-value, value-hi)
        return math.fsum(c*x[k] for k, c in objective.items()), {
            "max_checked_primal_violation": violation,
            "reported_primal_infeasibility": info.max_primal_infeasibility,
            "reported_dual_infeasibility": info.max_dual_infeasibility,
            "simplex_iterations": info.simplex_iteration_count,
        }


def audit(data):
    validate(data)
    p = Program()
    nodes, edges, n = data["nodes"], data["edges"], len(data["edges"])
    fields = {key: [[p.variable(node[key][axis]) for axis in range(2)] for node in nodes] for key in ("body", "IMU", "lever")}
    x, y, lever = fields["body"], fields["IMU"], fields["lever"]
    for k in range(n):
        for axis in range(2):
            p.row({y[k][axis]: 1, x[k][axis]: -1, lever[k][axis]: -1, lever[n][axis]: 1}, (0, 0))
            p.row({x[k+1][axis]: 1, x[k][axis]: -1}, edges[k]["body_delta"][axis])
            p.row({y[k+1][axis]: 1, y[k][axis]: -1}, edges[k]["IMU_delta"][axis])
    integral, point_bounds = [], []
    for k, edge in enumerate(edges):
        dt = (nodes[k+1]["time_us"] - nodes[k]["time_us"]) * 1e-6
        integral.append([])
        point_bounds.append([])
        for axis in range(2):
            a, left, right = edge["body_a"][axis], nodes[k]["body"][axis], nodes[k+1]["body"][axis]
            point = intersection(add(left, product(a, (0, dt))), add(right, scale(product(a, (0, dt)), -1)))
            bounds = intersection(add(scale(left, dt), scale(a, dt*dt/2)), add(scale(right, dt), scale(a, -dt*dt/2)))
            j = p.variable(bounds)
            p.row({j: 1, x[k][axis]: -dt}, scale(a, dt*dt/2))
            p.row({j: 1, x[k+1][axis]: -dt}, scale(a, -dt*dt/2))
            integral[k].append(j)
            point_bounds[k].append(point)
    results = []
    for row in range(2):
        objective, remainder = {}, (0., 0.)
        for k, edge in enumerate(edges):
            dt = (nodes[k+1]["time_us"] - nodes[k]["time_us"]) * 1e-6
            for axis in range(2):
                a = edge["A"][2*row+axis]
                mid = sum(a)*.5
                objective[integral[k][axis]] = -mid
                remainder = add(remainder, scale(product((a[0]-mid, a[1]-mid), point_bounds[k][axis]), -dt))
        low, low_info = p.solve(objective)
        high, high_info = p.solve(objective, -1)
        relaxed = low+remainder[0], high+remainder[1]
        retained = intersection(relaxed, data["selected_body_motion_integral"][row])
        results.append({"row": row, "linear_objective_range": [low, high], "changing_matrix_remainder": remainder,
                        "numerical_relaxation_range": relaxed, "intersection_with_original_motion": retained,
                        "original_full_width": data["selected_body_motion_integral"][row][1]-data["selected_body_motion_integral"][row][0],
                        "intersected_full_width": retained[1]-retained[0], "min_info": low_info, "max_info": high_info})
    return {"schema_version": 1, "kind": "E7_global_linear_relaxation_diagnostic_not_qualification", "solver": "HiGHS", "solver_version": p.h.version(),
            "variables": len(p.bounds), "constraints": len(p.rows), "results": results,
            "continuous_time_nonlinear_feasibility_proved": False, "floating_point_dual_bounds_certified": False,
            "fed_back_to_observer": False, "qualification_admitted": False}


def analytic_fixture():
    """One span, fixed A=I, zero lever, a in [-1,1]: H in [-1/2,1/2]."""
    return {"schema_version": 1, "kind": "E7_coupled_increment_linear_relaxation_not_qualification",
            "acquisition_uncertainty_us": 0, "truth_passed_to_dump": False, "qualification_admitted": False,
            "physical_operations": False, "all_continuous_time_nonlinear_constraints_represented": False,
            "packets_sha256": "a"*64, "candidate_contract_sha256": "b"*64, "source_trace_sha256": "c"*64,
            "original_flow_sequence": 1, "original_flow_earliest_end_us": 2000000, "original_flow_latest_end_us": 2000000,
            "nodes": [{"time_us": 1000000, "body": [[-1, 1], [-1, 1]], "IMU": [[-1, 1], [-1, 1]], "lever": [[0, 0], [0, 0]]},
                      {"time_us": 2000000, "body": [[0, 0], [0, 0]], "IMU": [[0, 0], [0, 0]], "lever": [[0, 0], [0, 0]]}],
            "edges": [{"dt_s": [1, 1], "body_a": [[-1, 1], [-1, 1]], "body_delta": [[-1, 1], [-1, 1]],
                       "IMU_delta": [[-1, 1], [-1, 1]], "A": [[1, 1], [0, 0], [0, 0], [1, 1]]}],
            "selected_body_motion_integral": [[-.5, .5], [-.5, .5]]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", nargs="?", type=Path)
    parser.add_argument("--self-test-schema", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    args = parser.parse_args()
    if args.self_test_schema:
        validate(analytic_fixture())
        for value in ([0], [1, 0], [0, float("nan")], [False, 1]):
            try:
                box(value)
            except ValueError:
                continue
            raise AssertionError("invalid box accepted")
        for data in ({}, {"schema_version": 1, "kind": "E7_coupled_increment_linear_relaxation_not_qualification", "acquisition_uncertainty_us": 1}):
            try:
                validate(data)
            except (KeyError, ValueError):
                continue
            raise AssertionError("invalid schema accepted")
        for mutation in range(7):
            data = copy.deepcopy(analytic_fixture())
            if mutation == 0:
                del data["nodes"][0]["lever"]
            elif mutation == 1:
                data["nodes"][-1]["body"][0] = [-1, 1]
            elif mutation == 2:
                data["edges"][0]["dt_s"] = [.1, .2]
            elif mutation == 3:
                data["original_flow_latest_end_us"] += 1
            elif mutation == 4:
                data["physical_operations"] = True
            elif mutation == 5:
                data["packets_sha256"] = "invalid"
            else:
                data["edges"][0]["IMU_delta"][0] = [0, float("inf")]
            try:
                validate(data)
            except (KeyError, ValueError):
                continue
            raise AssertionError("corrupt coupled graph accepted")
        print(json.dumps({"schema_self_test": "pass", "qualification_admitted": False}))
        return
    if args.self_test_solver:
        p = Program()
        x, y = p.variable((0, 1)), p.variable((0, 1))
        p.row({x: 1, y: 1}, (0, 1))
        low, _ = p.solve({x: 1, y: 1})
        high, _ = p.solve({x: 1, y: 1}, -1)
        if abs(low) > 1e-9 or abs(high-1) > 1e-9:
            raise AssertionError("LP analytic optimum mismatch")
        data = analytic_fixture()
        result = audit(data)
        for row in result["results"]:
            if max(abs(a-b) for a, b in zip(row["numerical_relaxation_range"], [-.5, .5])) > 1e-9:
                raise AssertionError("coupled integral analytic optimum mismatch")
        # Zero IMU impulse and a rigid zero lever force both endpoint body
        # velocities to zero; the endpoint-only integral relaxation still
        # allows an interior acceleration excursion. This must NOT be called
        # proof of a feasible continuous-time trajectory.
        data["edges"][0]["IMU_delta"] = [[0, 0], [0, 0]]
        result = audit(data)
        for row in result["results"]:
            if max(abs(a-b) for a, b in zip(row["numerical_relaxation_range"], [-.5, .5])) > 1e-9:
                raise AssertionError("linear relaxation was silently made a nonlinear proof")
        print(json.dumps({"solver_self_test": "pass", "solver_version": p.h.version(), "qualification_admitted": False}))
        return
    if args.fixture is None:
        parser.error("fixture required")
    content = args.fixture.read_bytes()
    data = json.loads(content, parse_constant=lambda value: (_ for _ in ()).throw(ValueError("nonfinite JSON")))
    result = audit(data)
    result["fixture_sha256"] = hashlib.sha256(content).hexdigest()
    print(json.dumps(result, allow_nan=False, sort_keys=True))


if __name__ == "__main__":
    main()
