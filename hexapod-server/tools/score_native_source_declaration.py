#!/usr/bin/env python3
"""Post-replay exact-reference interval containment; no observer inputs.

All expected queries (including unavailable ones) remain in the score. No
containment epsilon, midpoint surrogate or warmup-window deletion is added.
The source closure/declaration remains a synthetic development experiment.
"""
import argparse
import bisect
from fractions import Fraction as F
import json
from pathlib import Path
import sys

import audit_native_position_enclosure as p
import audit_native_motion_enclosure as m
import audit_native_source_closure as c


def interval(x):
    p.require(type(x) is list and len(x) == 2, "invalid replay enclosure")
    lo, hi = map(p.fraction, x)
    p.require(lo <= hi, "reversed replay enclosure")
    return lo, hi


def score_queries(queries, knots, geometry, period):
    p.require(type(period) is int and period in (5000, 10000), "unsupported analysis cadence")
    times = [k["time_us"] for k in knots]
    expected = [t+2000 for t in range(times[0], times[-1]+1, period) if t+2000 <= times[-1]]
    p.require([q["analysis_time_us"] for q in queries] == expected, "truncated/reordered analysis queries")
    reference = [c.reference_segment(knots[i-1], knots[i]) for i in range(1, len(knots))]
    misses, height_unavailable, velocity_unavailable, flows = [], 0, 0, 0
    max_h, max_v = F(0), F(0)
    for q in queries:
        time_us = q["analysis_time_us"]
        flow = time_us-2000-times[0] >= 20000 and (time_us-2000-times[0]) % 20000 == 0
        p.require(q["flow_exposure"] is flow and type(q["height_available"]) is bool and type(q["velocity_available"]) is bool,
                  "invalid query availability/exposure identity")
        j = min(len(reference)-1, max(0, bisect.bisect_right(times, time_us)-1))
        pc, qc, dt = reference[j]
        point = c.reference_point(pc, qc, dt, F(time_us-times[j], times[j+1]-times[j]), geometry)
        if not q["height_available"]:
            height_unavailable += 1
        else:
            lo, hi = interval(q["height_m"])
            max_h = max(max_h, hi-lo)
            if lo > point["position"][2].lo or hi < point["position"][2].hi:
                misses.append({"time_us": time_us, "role": "height"})
        if flow:
            flows += 1
            if not q["velocity_available"]:
                velocity_unavailable += 1
            else:
                p.require(type(q["local_velocity_mps"]) is list and len(q["local_velocity_mps"]) == 2, "velocity enclosure dimension")
                for axis in range(2):
                    lo, hi = interval(q["local_velocity_mps"][axis])
                    max_v = max(max_v, hi-lo)
                    if lo > point["velocity"][axis].lo or hi < point["velocity"][axis].hi:
                        misses.append({"time_us": time_us, "role": "velocity", "axis": axis})
        else:
            p.require(q["velocity_available"] is False, "non-exposure velocity silently added")
    return {"queries": len(queries), "flow_queries": flows, "height_unavailable": height_unavailable,
            "flow_unavailable": velocity_unavailable, "containment_misses": misses,
            "max_height_full_width_m": p.up(max_h), "max_current_velocity_full_width_mps": p.up(max_v),
            "all_available_and_contained": not misses and height_unavailable == velocity_unavailable == 0,
            "reference_is_an_interval_not_midpoint": True, "containment_epsilon": 0,
            "initial_or_hard_queries_removed": False, "truth_passed_to_observer": False}


def audit(replay, export, source, closure):
    h, knots, _, _ = m.load_verified_motion(export, source)
    report, proof = json.loads(replay), json.loads(closure)
    declaration = report["continuous_source_declaration"]
    p.require(report["source_trace_sha256"] == h["source_trace_sha256"] == proof["source_trace_sha256"], "source mismatch")
    p.require(declaration["source_report_sha256"] == p.digest(closure) and proof["full_packet_motion_contract_certified"] is True,
              "source proof/declaration mismatch")
    p.require(report["packets_sha256"] == proof["numeric_witness_scoring"]["packets_sha256"] and
              report["truth_sha256"] == proof["numeric_witness_scoring"]["truth_sha256"], "replay witness mismatch")
    p.require(proof["numeric_witness_scoring"]["all_numeric_witnesses_pass"] is True and
              declaration["control_admission"] is False and declaration["original_model_bound"] is False and
              declaration["original_measurement_errors_and_geometry_preserved"] is True and report["truth_passed_to_observer"] is False,
              "wrong proof/control scope")
    result = score_queries(declaration["queries"], knots, h["geometry"], report["analysis_period_us"])
    return {"kind": "E13_exact_continuous_reference_interval_score_not_qualification", "schema_version": 1,
            "source_trace_sha256": h["source_trace_sha256"], "replay_sha256": p.digest(replay),
            "source_closure_sha256": p.digest(closure), "auditor_source_sha256": p.digest(Path(__file__).read_bytes()),
            "continuous_reference_implementation_sha256": p.digest(Path(c.__file__).read_bytes()),
            "profile_revision": declaration["model_profile_revision"], **result,
            "estimator_qualified": False, "uncertainty_qualified": False, "control_admission": False,
            "physical_operations": False}


def self_test():
    knots = [{"time_us": 1000000+i*5000, "position": [0, 0, .14], "velocity": [0, 0, 0],
              "acceleration": [0, 0, 0], "quaternion": [1, 0, 0, 0], "omega": [0, 0, 0], "alpha": [0, 0, 0]} for i in range(9)]
    geometry = {"gravity_mps2": 9.80665, "imu_origin_body_m": [.04, -.025, .04], "sonar_origin_body_m": [.02, -.01, .015], "range_bias_m": .005}
    queries = [{"analysis_time_us": 1002000+i*10000, "height_available": True, "height_m": [.13, .15],
                "flow_exposure": i == 2, "velocity_available": i == 2, "local_velocity_mps": [[-.01, .01], [-.01, .01]]} for i in range(4)]
    result = score_queries(queries, knots, geometry, 10000)
    p.require(result["queries"] == 4 and result["flow_queries"] == 1 and result["all_available_and_contained"], "constant interval reference score")
    bad = json.loads(json.dumps(queries))
    bad[0]["height_m"] = [0, .1]
    p.require(not score_queries(bad, knots, geometry, 10000)["all_available_and_contained"], "out-of-bound state accepted")
    bad[0]["height_available"] = False
    p.require(score_queries(bad, knots, geometry, 10000)["height_unavailable"] == 1, "unavailable query omitted")
    try:
        score_queries(queries[1:], knots, geometry, 10000)
    except ValueError:
        pass
    else:
        raise ValueError("truncated score accepted")
    print("continuous-reference interval scorer self-test passed; no control admission")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replay", nargs="?", type=Path)
    parser.add_argument("--motion-export", type=Path)
    parser.add_argument("--source-trace", type=Path)
    parser.add_argument("--source-closure", type=Path)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        p.require(all(x is None for x in (args.replay, args.motion_export, args.source_trace, args.source_closure)), "self-test takes no inputs")
        self_test()
    else:
        p.require(all(x is not None for x in (args.replay, args.motion_export, args.source_trace, args.source_closure)), "all replay/source inputs required")
        print(json.dumps(audit(args.replay.read_bytes(), args.motion_export.read_bytes(), args.source_trace.read_bytes(), args.source_closure.read_bytes()), allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OverflowError, OSError) as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(2)
