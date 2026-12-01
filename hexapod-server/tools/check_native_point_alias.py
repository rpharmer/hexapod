#!/usr/bin/env python3
"""Independent rational replay of the exported C2 ambiguity histories."""
import argparse
from fractions import Fraction as Q
import hashlib
import json
from pathlib import Path


def need(value, reason):
    if not value:raise ValueError(reason)


def fraction(pair):
    need(type(pair) is list and len(pair) == 2 and all(type(x) is str for x in pair), "bad rational")
    return Q(int(pair[0]), int(pair[1]))


def evaluate(segment, time_us):
    left, right = segment["start_us"], segment["end_us"]
    need(type(left) is int and type(right) is int and left <= time_us <= right, "outside polynomial support")
    x, v, a, j = map(fraction, segment["x_v_a_jerk_exact"])
    t = Q(time_us-left, 1000000)
    return (x+t*(v+t*(a/2+t*j/6)), v+t*(a+t*j/2), a+t*j)


def at(path, time_us):
    found = [evaluate(s, time_us) for s in path if s["start_us"] <= time_us <= s["end_us"]]
    need(found and all(x == found[0] for x in found), "missing/discontinuous history")
    return found[0]


def check(report):
    need(report["kind"] == "exact_point_and_exposure_alias_not_physical_robot_qualification" and
         report["production_or_control_changed"] is False and report["physical_MTF_temporal_response_proved"] is False and
         report["full_robot_dynamics_or_specific_turn_fixture_feasibility_proved"] is False, "proof scope changed")
    need(report["point_period_us"] == 5000 and report["flow_exposure_us"] == 20000 and report["point_arrival_delay_us"] == 2000 and
         report["logical_query_us"] == 162000 and report["latest_available_acquisition_us"] == 160000 and
         report["unchanged_full_width_gate_mps"] == .12, "time/gate contract changed")
    cap, force, rate = map(Q, (report["declared_body_cap_mps2"], report["declared_force_cap_mps2"], report["declared_force_rate_mps3"]))
    gravity = Q("9.80665");segments = 0
    paths = report["histories"]
    need(set(paths) == {"free_initial_negative", "free_initial_positive", "known_rest_negative", "known_rest_positive"}, "missing history")
    for name, path in paths.items():
        need(path and path[0]["start_us"] == 0 and path[-1]["end_us"] == 180000, "source interval changed")
        previous = None
        for s in path:
            segments += 1
            need(s["end_us"] > s["start_us"], "empty/reversed segment")
            if previous is not None:
                need(previous["end_us"] == s["start_us"] and evaluate(previous, previous["end_us"]) == evaluate(s, s["start_us"]), "not C2 contiguous")
            jerk = fraction(s["x_v_a_jerk_exact"][3]);need(abs(jerk) <= rate, "force derivative exceeded")
            for t in (s["start_us"], s["end_us"]):
                acceleration = evaluate(s, t)[2]
                need(abs(acceleration) <= cap and acceleration**2+gravity**2 <= force**2, "force/acceleration cap exceeded")
            previous = s
        if name.startswith("known_rest"):
            need(at(path, 0) == (0, 0, 0), "trusted initial rest not retained")
        for t in range(0, 160001, 5000):need(at(path, t)[2] == 0, "point accelerometer distinguishes histories")
        for t in range(20000, 160001, 20000):need(at(path, t)[0] == at(path, t-20000)[0], "flow exposure distinguishes histories")
    need(len(report["identical_point_samples"]) == 33 and len(report["identical_flow_exposures"]) == 8, "observation schedule changed")
    for t, sample in zip(range(0, 160001, 5000), report["identical_point_samples"]):
        need(sample == {"acquired_us": t, "horizontal_force_mps2": 0, "vertical_force_mps2": str(gravity),
                        "gyro_radps": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]}, "point observation changed")
    for t, sample in zip(range(20000, 160001, 20000), report["identical_flow_exposures"]):
        need(sample == {"end_us": t, "duration_us": 20000, "normalized_image_integral_rad": [0, 0]}, "flow observation changed")
    widths = {}
    for prefix in ("free_initial", "known_rest"):
        values = [at(paths[prefix+"_"+sign], 162000)[1] for sign in ("negative", "positive")]
        gap = abs(values[0]-values[1]);need(gap > Q(".12"), "pair no longer exceeds the unchanged gate")
        declared = report if prefix == "free_initial" else report["known_rest_start_pair"]
        need(list(map(fraction, declared["current_velocity_exact_mps"])) == values and fraction(declared["current_separation_exact_mps"]) == gap, "separation not bound to histories")
        widths[prefix] = [str(gap.numerator), str(gap.denominator)]
    return {"continuous_segments_replayed": segments, "identical_point_checks": 132, "identical_flow_checks": 32,
            "separations_exact_mps": widths, "rational_arithmetic_only": True, "no_calibration_or_noise_needed": True,
            "source_motion_model_counterexample_not_physical_robot_proof": True, "control_authority": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__);parser.add_argument("artifact", type=Path)
    args = parser.parse_args();blob = args.artifact.read_bytes();result = check(json.loads(blob))
    result["artifact_sha256"] = hashlib.sha256(blob).hexdigest()
    print(json.dumps(result))


if __name__ == "__main__":main()
