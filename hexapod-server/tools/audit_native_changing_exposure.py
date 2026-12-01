#!/usr/bin/env python3
"""E22 independent changing-axis source, quadrature certificate and replay score.

No hardware, old-packet rewriting or truth-fed estimator. Source generation
uses outward intervals around explicit rational polynomials, not the observer.
"""
import argparse
import copy
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import audit_native_motion_enclosure as m
import audit_native_position_enclosure as p
from support import native_force_quadrature as q
from support import native_source_quadrature as image

ROOT = Path(__file__).resolve().parents[2]
POLICY = ROOT / "docs/testing-baselines/gates/native-changing-exposure-development-v1.json"
RUNNER = ROOT / "hexapod-server/tools/replay_native_changing_exposure.cpp"
COMPILED = sorted((ROOT / "hexapod-server/include/observation").rglob("*.hpp")) + [RUNNER,
    ROOT / "hexapod-server/tests/support/native_qualification_adapter.hpp",
    ROOT / "hexapod-server/tests/support/native_qualification_forward.hpp"]
SOURCES = [Path(__file__), Path(q.__file__), Path(image.__file__), Path(m.__file__), Path(p.__file__), POLICY, *COMPILED]


def hashes(paths):
    return {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}


def bounds(interval):
    return [float(interval.lo), float(interval.hi)]


def centres(intervals):
    values = [float((x.lo+x.hi)/2) for x in intervals]
    radius_squared = sum((max(abs(F(v)-x.lo), abs(F(v)-x.hi))**2 for v, x in zip(values, intervals)), F(0))
    return values, m.sqrt_endpoint(radius_squared, True)


def generate():
    spec = json.loads(POLICY.read_bytes())
    p.require(spec["profile_revision"] == 1224 and spec["source_origin_us"] == 1000000
              and spec["raw_period_us"] == 5000 and spec["flow_duration_us"] == 20000
              and spec["query_delay_us"] == 2000 and spec["last_flow_elapsed_us"] == 120000,
              "unsupported source schedule")
    position = [[F(v) for v in row] for row in spec["continuous_position_power"]]
    orientation = [[F(v) for v in row] for row in spec["continuous_unnormalized_quaternion_power"]]
    geometry = {"gravity_mps2": 9.80665, "imu_origin_body_m": [.04, -.025, .04],
        "sonar_origin_body_m": [.02, -.01, .015], "camera_origin_body_m": [.035, .01, .04],
        "body_from_imu_wxyz": [1, 0, 0, 0], "body_from_sonar_wxyz": [1, 0, 0, 0],
        "body_from_camera_wxyz": [0, 1, 0, 0], "range_bias_m": .005}
    end = F(spec["last_flow_elapsed_us"]+spec["query_delay_us"], 1000000)
    domain_position = q.derivatives(position, F(0), end)
    whole = q.source_jets(domain_position, q.derivatives(orientation, F(0), end), geometry)
    caps = {"force_norm_bound_mps2": m.norm_bound([v.c[0] for v in whole["force"]]),
            "force_rate_bound_mps3": m.norm_bound([v.c[1] for v in whole["force"]]),
            "attitude_rate_bound_radps": m.norm_bound([v.c[0] for v in whole["gyro"]]),
            "angular_acceleration_bound_radps2": m.norm_bound([v.c[0] for v in whole["alpha"]]),
            "range_rate_bound_mps": whole["range"][0].c[1].abs_max(),
            "body_acceleration_bound_mps2": max(v.abs_max() for v in domain_position[2][:2])}
    for key, cap in caps.items():
        p.require(cap <= F(spec[key]), "continuous source exceeds declared "+key)
    vertical = domain_position[1][2]
    p.require(F(spec["vertical_velocity_interval_mps"][0]) <= vertical.lo <= vertical.hi <= F(spec["vertical_velocity_interval_mps"][1]), "vertical bound fails")
    height = domain_position[0][2]
    p.require(F(spec["height_interval_m"][0]) <= height.lo <= height.hi <= F(spec["height_interval_m"][1]), "height bound fails")
    # Prove axes actually change, instead of labelling a constant-axis yaw as
    # noncommuting. Point intervals enclose independent source derivatives.
    initial = q.source_jets(q.derivatives(position, F(0), F(0)), q.derivatives(orientation, F(0), F(0)), geometry)
    last = q.source_jets(q.derivatives(position, end, end), q.derivatives(orientation, end, end), geometry)
    cross = m.cross([v.c[0] for v in initial["gyro"]], [v.c[0] for v in last["gyro"]])
    cross_squared_lower = sum((v.square().lo for v in cross), F(0))
    p.require(cross_squared_lower > F(1, 10000), "changing-axis source is vacuous")
    packet = {"kind": "E22_changing_axis_exposure_measurements_not_qualification", "profile_revision": 1224,
              "declaration_sha256": hashlib.sha256(POLICY.read_bytes()).hexdigest(), "geometry": geometry,
              "samples": [], "exposures": [], "flows": []}
    proof = {"continuous_caps": {key: float(value) for key, value in caps.items()},
             "gyro_axis_cross_squared_lower": float(cross_squared_lower), "point_error_maxima": {},
             "force_integral_error_norm_upper_mps": 0.0, "flow_integral_error_max_rad": 0.0,
             "force_quadrature_remainder_max_mps": 0.0, "image_quadrature_remainder_max_rad": 0.0,
             "references": []}
    for us in range(0, spec["last_flow_elapsed_us"]+1, 5000):
        t = F(us, 1000000)
        point = q.source_jets(q.derivatives(position, t, t), q.derivatives(orientation, t, t), geometry)
        row = {"time_us": 1000000+us}
        for key, allowance in (("force", spec["raw_force_error_mps2"]), ("gyro", spec["raw_gyro_error_radps"]),
                               ("quaternion", spec["attitude_error_rad"]), ("range", spec["range_error_m"])):
            value, error = centres([x.c[0] for x in point[key]])
            # Normalizing the emitted near-unit quaternion can at most
            # double its vector error; 8*error bounds its orientation angle
            # here (error < 0.1), including the double-cover representation.
            p.require(error < F(1, 10), "point error too large for quaternion bound")
            if key == "quaternion":
                error *= 8
            p.require(error <= F(allowance), "point measurement allowance exceeded")
            row[key] = value
            proof["point_error_maxima"][key] = max(proof["point_error_maxima"].get(key, 0.0), float(error))
        packet["samples"].append(row)
    pending = [m.I(), m.I()]
    for us in range(0, spec["last_flow_elapsed_us"], 5000):
        integrals, remainders = q.integrate(position, orientation, geometry, F(us, 1000000), F(us+5000, 1000000), spec["quadrature_panels_per_force_cell"])
        force, error = centres(integrals["force"])
        p.require(error <= F(spec["force_integral_norm_error_mps"]), "force exposure error budget exceeded")
        proof["force_integral_error_norm_upper_mps"] = max(proof["force_integral_error_norm_upper_mps"], float(error))
        proof["force_quadrature_remainder_max_mps"] = max(proof["force_quadrature_remainder_max_mps"], *map(float, remainders["force"]))
        proof["image_quadrature_remainder_max_rad"] = max(proof["image_quadrature_remainder_max_rad"], *map(float, remainders["image"]))
        packet["exposures"].append({"start_us": 1000000+us, "end_us": 1000000+us+5000, "sensor_axis_integral_mps": force})
        pending = [a+b for a, b in zip(pending, integrals["image"])]
        if (us+5000) % 20000 == 0:
            centre, _ = centres(pending)
            raw = [x/.001 for x in centre]
            # Certify the actual emitted raw->angular binary64 mapping too.
            mapped = [float(x*.001) for x in raw]
            for value, interval in zip(mapped, pending):
                error = max(abs(F(value)-interval.lo), abs(F(value)-interval.hi))
                p.require(error <= F(spec["flow_integral_error_rad"]), "flow quadrature/mapping allowance exceeded")
                proof["flow_integral_error_max_rad"] = max(proof["flow_integral_error_max_rad"], float(error))
            end_us = 1000000+us+5000
            packet["flows"].append({"end_us": end_us, "raw": raw})
            now = F(end_us-1000000+2000, 1000000)
            # Truth is kept outside the measurement artifact and never sent
            # to the C++ estimator or used to select its inputs/settings.
            truth = q.derivatives(position, now, now)[1]
            proof["references"].append({"now_us": end_us+2000, "planar_velocity_mps": [bounds(x) for x in truth[:2]]})
            pending = [m.I(), m.I()]
    return packet, proof


def score(result, packet, proof, compiled_hashes, source_sha):
    p.require(result["kind"] == "E22_changing_exposure_replay_not_qualification", "wrong replay type")
    p.require(result["compiled_source_sha256"] == compiled_hashes, "stale replay/source manifest")
    p.require(result["measurement_sha256"] == source_sha, "replay consumed different measurements")
    for flag in ("control_authority", "native_qualified", "uncertainty_qualified", "hardware_io"):
        p.require(result[flag] is False, "scope/authority changed")
    p.require(len(result["queries"]) == len(proof["references"]) == len(packet["flows"]), "incomplete query stream")
    maxima = {"instantaneous": [0.0, 0.0], "with_exposure": [0.0, 0.0]}
    unavailable, narrower = 0, 0
    for row, reference in zip(result["queries"], proof["references"]):
        p.require(row["now_us"] == reference["now_us"], "query time/order changed")
        p.require(type(row["available"]) is bool, "invalid availability flag")
        if not row["available"]:
            unavailable += 1
            continue
        for key in maxima:
            p.require(len(row[key]) == 2, "wrong planar output dimension")
            for axis, value in enumerate(row[key]):
                lo, hi = map(p.fraction, value)
                truth_lo, truth_hi = map(p.fraction, reference["planar_velocity_mps"][axis])
                p.require(lo <= truth_lo <= truth_hi <= hi, "whole reference interval excluded")
                maxima[key][axis] = max(maxima[key][axis], p.up(hi-lo))
        for axis in range(2):
            a, b = row["instantaneous"][axis], row["with_exposure"][axis]
            p.require(a[0] <= b[0] <= b[1] <= a[1], "original constraints discarded")
            narrower += b[1]-b[0] < a[1]-a[0]
    p.require(unavailable == 0, "unavailable changing-axis query")
    p.require(p.fraction(result["compute_p99_us"]) > 0 and result["negative_replay_checks"] == 7, "invalid cost/negative screen")
    return {"queries_scored": len(result["queries"]), "reference_misses": 0, "unavailable": unavailable,
            "maximum_full_widths_mps": maxima, "narrowed_axes": narrower,
            "compute_p99_us": result["compute_p99_us"], "negative_replay_checks": result["negative_replay_checks"]}


def negative_score_tests(result, packet, proof, compiled, source_sha):
    for kind in range(7):
        bad = copy.deepcopy(result)
        if kind == 0:
            bad["queries"].pop()
        if kind == 1:
            bad["queries"][0]["now_us"] += 1
        if kind == 2:
            bad["queries"][0]["with_exposure"][0] = [100, 101]
        if kind == 3:
            bad["control_authority"] = True
        if kind == 4:
            bad["compiled_source_sha256"] = {}
        if kind == 5:
            bad["measurement_sha256"] = "0"*64
        if kind == 6:
            bad["queries"][0]["available"] = False
        try:
            score(bad, packet, proof, compiled, source_sha)
        except ValueError:
            continue
        raise ValueError("invalid score report accepted")


def compare_baseline(baseline, result, packet, proof, source_sha):
    p.require(baseline["measurement_sha256"] == source_sha, "baseline measurements differ")
    previous = baseline["replay_result"]
    p.require(baseline["source_sha256"][str(POLICY.relative_to(ROOT))] == hashlib.sha256(POLICY.read_bytes()).hexdigest(), "baseline declaration differs")
    original_sources = previous["compiled_source_sha256"]
    current_sources = result["compiled_source_sha256"]
    p.require(set(original_sources) == set(current_sources), "baseline compiled-source scope changed")
    changed = [key for key in original_sources if original_sources[key] != current_sources[key]]
    p.require(changed == ["hexapod-server/include/observation/experimental/native_force_exposure.hpp"],
              "identical-input comparison changed more than the explicit rotation-bound implementation")
    old_score = score(previous, packet, proof, original_sources, source_sha)
    for old, new in zip(previous["queries"], result["queries"]):
        p.require(old["instantaneous"] == new["instantaneous"], "instantaneous ablation changed")
        for a, b in zip(old["with_exposure"], new["with_exposure"]):
            p.require(a[0] <= b[0] <= b[1] <= a[1], "accumulated rotation update expanded a previous interval")
    return {"same_measurements_and_parameters": True, "changed_compiled_source": changed,
            "old_score": old_score, "all_original_query_intervals_retained_or_narrowed": True,
            "baseline_code_is_historical_not_current": True}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--measurement-output", type=Path, help="new JSON artifact; refuses overwrite")
    parser.add_argument("--baseline-report", type=Path, help="historical E22 report for identical-input E23 comparison")
    args = parser.parse_args()
    before = hashes(SOURCES)
    started = time.perf_counter()
    self_tests = q.self_test() if args.self_test else {}
    packet, proof = generate()
    raw = (json.dumps(packet, sort_keys=True, allow_nan=False, separators=(",", ":"))+"\n").encode()
    source_sha = hashlib.sha256(raw).hexdigest()
    report = {"kind": "E22_changing_axis_source_audit_not_qualification", "measurement_sha256": source_sha,
              "source_generation_seconds": time.perf_counter()-started, "source_proof": proof,
              "source_self_tests": self_tests,
              "profile_revision": 1224, "native_qualified": False, "uncertainty_qualified": False,
              "control_authority": False, "hardware_io": False}
    if args.measurement_output:
        with args.measurement_output.open("xb") as output:
            output.write(raw)
    if args.replay:
        with tempfile.TemporaryDirectory(prefix="native-e22-") as directory:
            filename = Path(directory)/"measurements.json"
            filename.write_bytes(raw)
            result = json.loads(subprocess.check_output([str(args.replay.resolve()), str(filename)]))
        report["score"] = score(result, packet, proof, hashes(COMPILED), source_sha)
        if args.self_test:
            negative_score_tests(result, packet, proof, hashes(COMPILED), source_sha)
            report["negative_score_checks"] = 7
        if args.baseline_report:
            baseline_bytes = args.baseline_report.read_bytes()
            report["identical_input_comparison"] = compare_baseline(json.loads(baseline_bytes), result, packet, proof, source_sha)
            report["baseline_report_sha256"] = hashlib.sha256(baseline_bytes).hexdigest()
        report["replay_result"] = result
        report["replay_sha256"] = hashlib.sha256(args.replay.read_bytes()).hexdigest()
    else:
        p.require(args.baseline_report is None, "baseline comparison requires replay")
    p.require(hashes(SOURCES) == before, "source changed during audit")
    report["source_sha256"] = before
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OSError, subprocess.CalledProcessError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(1)
