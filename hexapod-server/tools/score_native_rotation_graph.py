#!/usr/bin/env python3
"""E17 post-score the E16 assembled outer relaxation; never observer input."""
import argparse
import copy
import json
from pathlib import Path
import sys

import audit_native_rotation_graph as a
import score_native_source_declaration as s


def replace_queries(replay, frames, results, variant):
    a.require(variant in ("shared", "unshared"), "unknown rotation graph variant")
    a.require(len(frames) == len(results) == replay["flow_queries"], "rotation result omitted original observations")
    out = copy.deepcopy(replay)
    flow_queries = [q for q in out["continuous_source_declaration"]["queries"] if q["flow_exposure"]]
    a.require(len(flow_queries) == len(frames), "truncated original replay queries")
    for query, frame, result in zip(flow_queries, frames, results):
        a.require(result["sequence"] == frame["sequence"] and result["evaluated_us"] == frame["evaluated_us"] == query["analysis_time_us"] and
                  result["original"] == frame["current_velocity"] == query["local_velocity_mps"] and query["velocity_available"] is True,
                  "rotation result/source query mismatch")
        solved = result[variant]
        a.require(solved["shared_rotation"] is (variant == "shared") and len(solved["axes"]) == 2, "wrong relaxation variant/dimensions")
        values = []
        for original, axis in zip(result["original"], solved["axes"]):
            low = axis["min_info"]["exact_rational_Lagrangian_bound"]
            high = axis["max_info"]["exact_rational_Lagrangian_bound"]
            a.box([low, high])
            expected = list(a.intersection((low, high), original))
            a.require(expected == axis["enclosure"], "saved enclosure does not match certificate/prior intersection")
            values.append(expected)
        query["local_velocity_mps"] = values
    out["candidate"] = "offline_"+variant+"_rotation_linear_relaxation_not_an_online_estimator"
    return out


def audit(graph_data, replay_data, result_data, export, source, closure):
    rows = [json.loads(row, object_pairs_hook=a.unique) for row in graph_data.splitlines()]
    replay, result = [json.loads(value, object_pairs_hook=a.unique) for value in (replay_data, result_data)]
    a.require(result["kind"] == "E16_shared_rotation_linear_relaxation_audit_not_qualification" and result["schema_version"] == 1 and
              result["graph_sha256"] == replay["rotation_graph_dump_sha256"] == a.digest(graph_data) and
              result["replay_sha256"] == a.digest(replay_data), "LP/source checksum mismatch")
    for key in ("result_fed_to_estimator", "qualification_admitted", "control_admission", "physical_operations", "continuous_time_nonlinear_feasibility_proved"):
        a.require(result[key] is False, "wrong relaxation authority/proof scope")
    a.require(result["all_original_frames_selected"] is True and result["stored_linear_relaxation_extrema_rationally_certified"] is True and
              not result["failures"] and result["original_frame_count"] == result["scored_frame_count"] == len(result["results"]),
              "missing/failed/uncertified original relaxation query")
    header, frames = a.validate(rows, replay, True)
    scores = {}
    for variant in ("unshared", "shared"):
        derived = replace_queries(replay, frames, result["results"], variant)
        scores[variant] = s.audit(json.dumps(derived, allow_nan=False).encode(), export, source, closure)
    return {"kind": "E17_shared_rotation_exact_reference_score_not_qualification", "schema_version": 1,
        "graph_sha256": a.digest(graph_data), "replay_sha256": a.digest(replay_data), "LP_result_sha256": a.digest(result_data),
        "source_trace_sha256": header["source_trace_sha256"], "scorer_sha256": a.digest(Path(__file__).read_bytes()),
        "original_velocity_full_width_mps": replay["max_current_velocity_full_width_mps"], "scores": scores,
        "all_queries_available_and_contained": all(v["all_available_and_contained"] for v in scores.values()),
        "no_initial_or_hard_queries_removed": True, "containment_epsilon": 0,
        "stored_LP_certificate_is_not_complete_physical_qualification": True,
        "online_deadline_qualified": False, "observer_invoked": False, "result_fed_to_estimator": False,
        "control_admission": False, "physical_operations": False}


def self_test():
    frame = {"sequence": 1, "evaluated_us": 1022000, "current_velocity": [[-1, 1], [-1, 1]]}
    replay = {"flow_queries": 1, "continuous_source_declaration": {"queries": [
        {"analysis_time_us": 1022000, "flow_exposure": True, "velocity_available": True, "local_velocity_mps": frame["current_velocity"]}]}}
    result = {"sequence": 1, "evaluated_us": 1022000, "original": frame["current_velocity"], "shared": {"shared_rotation": True, "axes": [
        {"enclosure": [0, .1], "min_info": {"exact_rational_Lagrangian_bound": 0}, "max_info": {"exact_rational_Lagrangian_bound": .1}}]*2}}
    derived = replace_queries(replay, [frame], [result], "shared")
    a.require(derived["continuous_source_declaration"]["queries"][0]["local_velocity_mps"] == [[0, .1], [0, .1]], "saved relaxation projection")
    for k in range(3):
        bad = copy.deepcopy(result)
        if k == 0:
            bad["sequence"] = 2
        if k == 1:
            bad["shared"]["axes"][0]["enclosure"] = [0, .01]
        if k == 2:
            bad["shared"]["shared_rotation"] = False
        try:
            replace_queries(replay, [frame], [bad], "shared")
        except ValueError:
            pass
        else:
            raise ValueError("changed certificate/query identity accepted")
    print("E17 saved rotation relaxation scorer self-test passed; no estimator selection")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("graph", nargs="?", type=Path)
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--result", type=Path)
    parser.add_argument("--motion-export", type=Path)
    parser.add_argument("--source-trace", type=Path)
    parser.add_argument("--source-closure", type=Path)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    paths = (args.graph, args.replay, args.result, args.motion_export, args.source_trace, args.source_closure)
    if args.self_test:
        a.require(not any(paths), "self-test takes no files")
        self_test()
    else:
        a.require(all(paths), "graph/replay/result/export/source/closure required")
        print(json.dumps(audit(*(path.read_bytes() for path in paths)), allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OverflowError, OSError, RuntimeError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(2)
