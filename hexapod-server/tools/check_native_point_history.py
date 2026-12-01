#!/usr/bin/env python3
"""Rebuild point-only history rows and replay all exact LP certificates."""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path

import audit_native_point_history as a
import check_native_calibrated_history as reference


def replay_certificate(bounds, rows, cert):
    need = a.lift.require
    variable, sign = cert["objective"], cert["sign"]
    need(type(variable) is int and 0 <= variable < len(bounds) and type(sign) is int and sign in (1, -1), "invalid certificate objective")
    lower = a.exact_bound(bounds, rows, {variable: 1}, sign, cert["row_dual"])
    need(cert["exact_lower"] == [str(lower.numerator), str(lower.denominator)], "exact dual bound changed")
    need((F(cert["bound"]) <= lower if sign == 1 else F(cert["bound"]) >= -lower), "certificate is not outward")
    return lower


def check(report):
    need = a.lift.require
    need(report["kind"] == "E16_point_only_shared_history_not_native_or_direct_replay_score" and
         report["extra_force_observations"] == 0 and report["truth_read"] is False and report["control_authority"] is False, "wrong point-only scope")
    need(a.sha(a.__file__) == report["audit_sha256"], "audit source changed")
    for name, expected in {**report["inputs_sha256"], **report["source_sha256"]}.items():
        need(a.sha(name) == expected, "input/source guard mismatch")
    paths = list(report["inputs_sha256"])
    need(len(paths) == 3, "input role count changed")
    graph = [json.loads(line) for line in Path(paths[0]).read_text().splitlines()]
    packets = [json.loads(line) for line in Path(paths[1]).read_text().splitlines()]
    replay = json.loads(Path(paths[2]).read_bytes())
    frames = [f for f in graph[1:-1] if report["sequence"]-report["frames"] < f["sequence"] <= report["sequence"]]
    admissions = a.history.packet_admissions(a.history.canonical(graph[0], frames), packets)
    p, endpoint, current, info = a.point_graph(graph[0], frames, a.angular.source_index(packets), replay["angular_model"], a.rotation.h.HorizonProgram)
    need(info == report["metadata"] and admissions == report["admissions"], "rebuilt context differs")
    need(report["objective_variables"] == {"endpoint": list(endpoint), "current": list(current)}, "objective time/frame changed")
    rows = [[[[int(k), value] for k, value in row.items()], box] for row, box in p.rows]
    need(json.loads(json.dumps(p.bounds)) == report["model"]["bounds"] and json.loads(json.dumps(rows)) == report["model"]["rows"], "point-only rows/bounds changed")
    expected = {(v, sign) for family in (endpoint, current) for v in family for sign in (1, -1)}
    seen = set()
    for cert in report["model"]["certificates"]:
        key = cert["objective"], cert["sign"]
        need(key in expected and key not in seen, "missing/duplicate/wrong objective")
        seen.add(key)
        replay_certificate(p.bounds, p.rows, cert)
    need(seen == expected, "incomplete certificate bundle")
    for name, variables in (("endpoint", endpoint), ("current", current)):
        for axis, variable in enumerate(variables):
            pair = [next(c["bound"] for c in report["model"]["certificates"] if c["objective"] == variable and c["sign"] == sign) for sign in (1, -1)]
            need(pair == report["enclosures_mps"][name][axis], "reported bound not certified")
    return {"rows_rebuilt": len(rows), "variables_rebuilt": len(p.bounds), "exact_certificates_replayed": len(seen), "extra_force_observations": 0}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--artifact", type=Path, required=True)
    for key in ("motion-export", "source-trace"):
        p.add_argument("--"+key, type=Path, required=True)
    args = p.parse_args();report = json.loads(args.artifact.read_bytes())
    result = check(report)
    # Truth is loaded only AFTER the algebra/source audit has finished.
    header, knots, _, _ = reference.motion.load_verified_motion(args.motion_export.read_bytes(), args.source_trace.read_bytes())
    a.lift.require(header["source_trace_sha256"] == report["source_trace_sha256"], "wrong reference source")
    for name, time in (("endpoint", report["estimate_time_us"]), ("current", report["analysis_time_us"])):
        actual = reference.local_velocity_at(knots, time)
        a.lift.require(all(F(lo) <= actual[k] <= F(hi) for k, (lo, hi) in enumerate(report["enclosures_mps"][name])), "exact source excluded")
    result.update({"artifact_sha256": a.sha(args.artifact), "exact_fixed_local_reference_contained": True,
        "truth_passed_to_optimizer": False, "control_authority": False})
    print(json.dumps(result))


if __name__ == "__main__":main()
