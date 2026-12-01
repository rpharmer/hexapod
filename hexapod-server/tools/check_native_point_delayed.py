#!/usr/bin/env python3
"""Post-replay exact fixed-local source containment, never observer input."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path

import check_native_calibrated_history as reference


def need(value, why):
    if not value:
        raise ValueError(why)


def digest(blob):
    return hashlib.sha256(blob).hexdigest()


def interval(pair):
    need(type(pair) is list and len(pair) == 2 and all(type(x) in (int, float) for x in pair), "invalid interval")
    lo, hi = map(F, pair)
    need(lo <= hi, "reversed interval")
    return lo, hi


def audit(report, packets, contract, knots):
    need(report["kind"] == "declared_point_delayed_replay_not_native_qualification" and report["schema_version"] == 1, "wrong report")
    for name in ("control_authority", "native_qualified", "truth_read", "physical_input_contract_satisfied", "precise_force_span_observations"):
        need(report[name] is False, "authority/input class changed")
    flows = [p for p in packets[1:] if p["role"] == "flow"]
    need(len(flows) == contract["flow_count"] == len(report["queries"]), "query schedule truncated")
    need(report["packets"] == len(packets)-1 == contract["packet_count"], "packet schedule truncated")
    need(report["retained_flow_count"] == contract["retained_flow_count"], "history policy changed")
    misses, available, history_available, retained, current_reference_unavailable = [], 0, 0, [], []
    for flow, q in zip(flows, report["queries"]):
        need(q["original_flow"] == flow and q["sequence"] == flow["sequence"], "original evidence changed")
        need(q["analysis_time_us"] == q["logical_replay_availability_us"] == flow["arrival_us"], "analysis/arrival retimed")
        need(q["estimate_earliest_us"] == flow["earliest_end_us"] and q["estimate_latest_us"] == flow["latest_end_us"], "estimate time collapsed or moved")
        need(type(q["available"]) is bool and type(q["history_available"]) is bool and type(q["current_available"]) is bool, "invalid availability")
        retained.append(flow["sequence"]);retained = retained[-contract["retained_flow_count"]:]
        need(q["history_sequences"] == retained and q["source_fault"] is False, "lost history or source fault")
        actual_endpoint = reference.local_velocity_at(knots, flow["acquired_us"])
        current_time = q["analysis_time_us"]
        if knots[0]["time_us"] <= current_time <= knots[-1]["time_us"]:
            actual_current = reference.local_velocity_at(knots, current_time)
        else:
            # Keep this query. There is no licensed source continuation after
            # the last knot, even if the replay predicts beyond it.
            actual_current = None
            current_reference_unavailable.append(flow["sequence"])
        for name, flag, truth in (("endpoint_velocity_mps", q["available"], actual_endpoint),
                                  ("current_velocity_mps", q["current_available"], actual_current),
                                  ("history_endpoint_velocity_mps", q["history_available"], actual_endpoint)):
            if not flag:
                need(name not in q, "unavailable output retained a payload")
                continue
            need(type(q[name]) is list and len(q[name]) == 2, "wrong planar dimensions")
            for axis in range(2):
                lo, hi = interval(q[name][axis])
                if truth is not None and not lo <= truth[axis] <= hi:
                    misses.append({"sequence": flow["sequence"], "output": name, "axis": axis})
        available += q["available"];history_available += q["history_available"]
        if q["available"] and q["history_available"]:
            for old, narrowed in zip(q["endpoint_velocity_mps"], q["history_endpoint_velocity_mps"]):
                a, b = interval(old);lo, hi = interval(narrowed)
                need(a <= lo <= hi <= b, "history intersection widened its original endpoint")
    need(available == report["available"] and history_available == report["history_available"], "availability count changed")
    return {"flow_queries": len(flows), "available": available, "unavailable": len(flows)-available,
            "history_available": history_available, "containment_misses": misses,
            "current_reference_unavailable_sequences": current_reference_unavailable,
            "containment_epsilon": 0, "reference_frame": "fixed_local_identity_registration_not_rotating_body",
            "all_queries_preserved": True, "current_gate_rescored": False, "physical_qualification": False}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("replay", "packets", "contract", "motion-export", "source-trace", "motion-declaration"):
        p.add_argument("--"+name, type=Path, required=True)
    args = p.parse_args()
    blobs = {name: getattr(args, name).read_bytes() for name in vars(args)}
    report, contract, declaration = (json.loads(blobs[name]) for name in ("replay", "contract", "motion_declaration"))
    need(digest(blobs["contract"]) == report["contract_sha256"] and digest(blobs["packets"]) == report["packets_sha256"] == contract["packets_sha256"], "report/input checksum mismatch")
    need(digest(blobs["motion_declaration"]) == contract["motion_declaration_sha256"] == report["motion_declaration_sha256"], "motion declaration changed")
    header, knots, _, footer = reference.motion.load_verified_motion(blobs["motion_export"], blobs["source_trace"])
    need(header["source_trace_sha256"] == report["source_trace_sha256"] == declaration["source_trace_sha256"] and footer["payload_sha256"] == declaration["export_payload_sha256"], "independent source identity mismatch")
    packets = [json.loads(line) for line in blobs["packets"].splitlines()]
    result = audit(report, packets, contract, knots)
    need(not result["containment_misses"], "point model excluded the independent exact source")
    result.update({"kind": "point_delayed_exact_source_score_not_qualification", "input_sha256": {name: digest(blob) for name, blob in blobs.items()}, "truth_passed_to_observer": False})
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
