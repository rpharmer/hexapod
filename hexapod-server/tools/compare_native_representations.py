#!/usr/bin/env python3
"""E15 OFFLINE comparison of two equations of the SAME declared model.

This is intersection of independently necessary constraints, never of distinct
fault hypotheses. No result is passed to a worker/observer. Reference states
are used only after intersection, by the existing exact interval scorer.
"""
import argparse
import copy
from fractions import Fraction as F
import json
from pathlib import Path
import sys
import time

import audit_native_position_enclosure as p
from audit_native_reference_motion import unique
import score_native_source_declaration as scorer


def decode(data):
    return json.loads(data, object_pairs_hook=unique)


def intersect(a, b):
    # Validate even when a later unavailability will block the observation.
    x, y = scorer.interval(a), scorer.interval(b)
    low, high = max(x[0], y[0]), min(x[1], y[1])
    return None if low > high else [float(low), float(high)]


def combine(left, right):
    p.require(left["candidate"] == "integrated-coupled-impulse" and right["candidate"] == "integrated-imu-recentered",
              "comparison requires the two explicit necessary-equation candidates")
    for report in (left, right):
        for key in ("truth_passed_to_observer", "qualification_admitted", "physical_operations", "production_default_changed"):
            p.require(report[key] is False, "invalid comparison scope")
        p.require(report["velocity_semantics"] == "current_at_analysis_time", "velocity semantics mismatch")
    for key in ("packets_sha256", "truth_sha256", "source_trace_sha256", "analysis_period_us", "raw_and_attitude_period_us", "queries", "flow_queries"):
        p.require(left[key] == right[key], "comparison input/schedule mismatch")
    a, b = left["continuous_source_declaration"], right["continuous_source_declaration"]
    for key in ("policy_sha256", "source_report_sha256", "model_profile_revision", "original_input_profile_revision", "position_composition", "reference_motion"):
        p.require(a[key] == b[key], "cannot intersect different declared models")
    p.require(a["model_profile_revision"] == 1205, "comparison supports only the explicitly enclosed reference model")
    for declaration in (a, b):
        p.require(declaration["original_model_bound"] is False and declaration["control_admission"] is False and
                  declaration["physical_motion_qualified"] is False and declaration["original_measurement_errors_and_geometry_preserved"] is True,
                  "invalid source declaration scope")
    p.require(len(a["queries"]) == len(b["queries"]) == left["queries"] and a["queries"], "incomplete query comparison")
    result = copy.deepcopy(left)
    result["candidate"] = "offline_same_model_necessary_equation_intersection_not_an_estimator"
    narrowed, empty, unavailable, width_before, width_after, previous = 0, 0, 0, F(0), F(0), 0
    for out, other in zip(result["continuous_source_declaration"]["queries"], b["queries"]):
        for key in ("analysis_time_us", "flow_exposure"):
            p.require(out[key] == other[key], "unaligned comparison queries")
        p.require(type(out["analysis_time_us"]) is int and out["analysis_time_us"] > previous and type(out["flow_exposure"]) is bool,
                  "invalid chronological query")
        previous = out["analysis_time_us"]
        for role, field, vector in (("height", "height_m", False), ("velocity", "local_velocity_mps", True)):
            flag = role+"_available"
            p.require(type(out[flag]) is bool and type(other[flag]) is bool, "invalid availability")
            ready = out[flag] and other[flag]
            original = out.get(field)
            out[flag] = ready
            if not ready:
                out.pop(field, None)
                if role == "height" or out["flow_exposure"]:
                    unavailable += 1
                continue
            if vector:
                p.require(type(original) is list and len(original) == len(other[field]) == 2, "invalid planar dimensions")
                value = [intersect(x, y) for x, y in zip(original, other[field])]
                if any(x is None for x in value):
                    out[flag] = False
                    out.pop(field, None)
                    empty += 1
                    continue
                for old, new in zip(original, value):
                    lo, hi = scorer.interval(old)
                    low, high = scorer.interval(new)
                    width_before = max(width_before, hi-lo)
                    width_after = max(width_after, high-low)
                    narrowed += low > lo or high < hi
            else:
                value = intersect(original, other[field])
                if value is None:
                    out[flag] = False
                    out.pop(field, None)
                    empty += 1
                    continue
            out[field] = value
    return result, {"velocity_axes_narrowed": narrowed, "empty_intersections": empty,
                    "mandatory_unavailable_observations": unavailable,
                    "maximum_original_velocity_full_width_mps": p.up(width_before),
                    "maximum_intersected_velocity_full_width_mps": p.up(width_after)}


def self_test():
    proof = {"policy_sha256": "policy", "source_report_sha256": "source", "model_profile_revision": 1205,
             "original_input_profile_revision": 1003, "position_composition": {}, "reference_motion": {},
             "original_model_bound": False, "control_admission": False, "physical_motion_qualified": False,
             "original_measurement_errors_and_geometry_preserved": True,
             "queries": [{"analysis_time_us": 1002000, "flow_exposure": True, "height_available": True,
                          "height_m": [.13, .15], "velocity_available": True, "local_velocity_mps": [[-1, 1], [-1, 1]]}]}
    left = {"candidate": "integrated-coupled-impulse", "velocity_semantics": "current_at_analysis_time",
            "packets_sha256": "packets", "truth_sha256": "truth", "source_trace_sha256": "source",
            "analysis_period_us": 10000, "raw_and_attitude_period_us": 5000, "queries": 1, "flow_queries": 1,
            "continuous_source_declaration": proof}
    for key in ("truth_passed_to_observer", "qualification_admitted", "physical_operations", "production_default_changed"):
        left[key] = False
    right = copy.deepcopy(left)
    right["candidate"] = "integrated-imu-recentered"
    right["continuous_source_declaration"]["queries"][0]["local_velocity_mps"][0] = [0, 2]
    result, stats = combine(left, right)
    p.require(stats["velocity_axes_narrowed"] == 1 and result["continuous_source_declaration"]["queries"][0]["local_velocity_mps"][0] == [0, 1], "necessary equation intersection")
    bad = copy.deepcopy(right)
    bad["continuous_source_declaration"]["queries"][0]["local_velocity_mps"][0] = [2, 3]
    p.require(combine(left, bad)[1]["empty_intersections"] == 1, "inconsistent constraints hidden")
    bad["continuous_source_declaration"]["queries"][0]["velocity_available"] = False
    p.require(combine(left, bad)[1]["mandatory_unavailable_observations"] == 1, "unavailable observation dropped")
    for key in ("source_report_sha256", "model_profile_revision", "reference_motion"):
        bad = copy.deepcopy(right)
        bad["continuous_source_declaration"][key] = "different"
        try:
            combine(left, bad)
        except ValueError:
            pass
        else:
            raise ValueError("different model/fault hypothesis accepted")
    print("E15 same-model necessary equation comparison self-test passed; no estimator selected")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("left", nargs="?", type=Path)
    parser.add_argument("right", nargs="?", type=Path)
    parser.add_argument("--motion-export", type=Path)
    parser.add_argument("--source-trace", type=Path)
    parser.add_argument("--source-closure", type=Path)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    paths = (args.left, args.right, args.motion_export, args.source_trace, args.source_closure)
    if args.self_test:
        p.require(not any(paths), "self-test takes no files")
        self_test()
        return
    p.require(all(paths), "both replays, motion export, source trace and source closure required")
    started = time.monotonic()
    a, b = args.left.read_bytes(), args.right.read_bytes()
    result, statistics = combine(decode(a), decode(b))
    score = scorer.audit(json.dumps(result, allow_nan=False).encode(), args.motion_export.read_bytes(),
                         args.source_trace.read_bytes(), args.source_closure.read_bytes())
    print(json.dumps({"kind": "E15_offline_same_model_representation_comparison_not_qualification", "schema_version": 1,
        "left_sha256": p.digest(a), "right_sha256": p.digest(b), "tool_sha256": p.digest(Path(__file__).read_bytes()),
        "source_trace_sha256": result["source_trace_sha256"], **statistics, "exact_reference_score": score,
        "no_fault_alternatives_intersected": True, "initial_or_hard_queries_removed": False,
        "p99_of_combined_online_algorithm_measured": False, "observer_invoked": False, "result_fed_to_estimator": False,
        "control_admission": False, "physical_operations": False, "elapsed_s": time.monotonic()-started}, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OverflowError, OSError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(2)
