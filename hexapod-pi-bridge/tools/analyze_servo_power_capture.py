#!/usr/bin/env python3
"""Read-only statistics for aggregate servo-rail JSON captures; never actuate."""

import argparse
import json
import math
from pathlib import Path
import statistics


COMPLETED = {"bench_neutral_completed_not_load_qualified", "bench_hold_completed_not_motion_qualified",
             "bench_trial_completed_not_motion_qualified", "relay_only_observation_pass"}
STOPPED = {"bench_neutral_stopped", "bench_trial_stopped", "relay_only_observation_stopped"}
PHASES = {"relay_startup", "start", "small_move", "return", "outputs_disabled",
          "rail_startup_pwm_off", "powered_pwm_off", "motor_enable",
          "neutral_rail_startup", "neutral_baseline", "neutral_stage", "neutral_hold"}
NEUTRAL_ORDER = (5, 4, 3, 2, 1, 0, 11, 10, 9, 8, 7, 6, 17, 16, 15, 14, 13, 12)


def unique_pairs(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key: {key}")
        result[key] = value
    return result


def reject_constant(value):
    raise ValueError(f"non-finite JSON constant: {value}")


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def read_capture(path, baseline=False):
    document = json.loads(Path(path).read_text(encoding="utf-8"),
                          object_pairs_hook=unique_pairs, parse_constant=reject_constant)
    if not isinstance(document, dict):
        raise ValueError("capture must be an object")
    if "schema_version" in document and (
            type(document["schema_version"]) is not int or document["schema_version"] != 1):
        raise ValueError("unsupported schema version")
    capture = document.get("relay_only") if baseline else None
    if capture is None:
        capture = document.get("capture", document.get("hold", document))
    if not isinstance(capture, dict) or capture.get("status") not in COMPLETED | STOPPED:
        raise ValueError("unknown or missing capture status")
    samples = capture.get("sample_history")
    if not isinstance(samples, list) or (not samples and capture["status"] in COMPLETED):
        raise ValueError("missing sample history")
    normalized = []
    previous = -1
    previous_stage = 0
    for sample in samples:
        if not isinstance(sample, dict):
            raise ValueError("invalid sample")
        t = sample.get("elapsed_s")
        v = sample.get("voltage_v", sample.get("rail_voltage_v"))
        i = sample.get("current_a", sample.get("rail_current_a"))
        phase = sample.get("phase", "outputs_disabled" if baseline else None)
        if not all(finite_number(x) for x in (t, v, i)) or \
                t < 0 or t <= previous or phase not in PHASES:
            raise ValueError("non-finite, out-of-order or invalid sample")
        previous = t
        normalized.append({"elapsed_s": t, "voltage_v": v, "current_a": i,
                           "phase": phase})
        if capture["status"].startswith("bench_neutral_"):
            stage = sample.get("stage")
            if type(stage) is not int or not 0 <= stage <= 18 or \
                    stage < previous_stage or stage > previous_stage + 1 or \
                    sample.get("joint_indices") != list(NEUTRAL_ORDER[:stage]) or \
                    not finite_number(sample.get("commanded_angle_rad")) or \
                    sample["commanded_angle_rad"] != 0 or \
                    phase not in ("neutral_rail_startup", "neutral_baseline", "neutral_stage", "neutral_hold"):
                raise ValueError("invalid neutral stage, prefix, order or zero target")
            if phase in ("neutral_rail_startup", "neutral_baseline") and stage != 0:
                raise ValueError("neutral rail baseline must have no PWM")
            previous_stage = stage
            normalized[-1]["stage"] = stage
    return capture, normalized


def integral(samples, function):
    return sum((b["elapsed_s"] - a["elapsed_s"]) *
               (function(a) + function(b)) / 2
               for a, b in zip(samples, samples[1:]))


def tail_window(samples, duration):
    start = max(samples[0]["elapsed_s"], samples[-1]["elapsed_s"] - duration)
    result = []
    for a, b in zip(samples, samples[1:]):
        if a["elapsed_s"] < start < b["elapsed_s"]:
            fraction = (start - a["elapsed_s"]) / (b["elapsed_s"] - a["elapsed_s"])
            result.append({"elapsed_s": start,
                           **{k: a[k] + fraction * (b[k] - a[k])
                              for k in ("current_a", "voltage_v")}})
            break
    result.extend(s for s in samples if s["elapsed_s"] >= start)
    return result


def phase_statistics(samples, settling_threshold_a=0.2):
    duration = samples[-1]["elapsed_s"] - samples[0]["elapsed_s"]
    current_area = integral(samples, lambda s: s["current_a"])
    i_squared_time = integral(samples, lambda s: s["current_a"] ** 2)
    tail = tail_window(samples, 0.1)
    tail_duration = tail[-1]["elapsed_s"] - tail[0]["elapsed_s"]
    last_above = max((index for index, s in enumerate(samples)
                      if s["current_a"] > settling_threshold_a), default=-1)
    candidate = samples[last_above + 1] if last_above + 1 < len(samples) else None
    settled = candidate is not None and \
        samples[-1]["elapsed_s"] - candidate["elapsed_s"] >= 0.1 - 1e-9
    return {"samples": len(samples), "observed_duration_s": duration,
            "peak_current_a": max(s["current_a"] for s in samples),
            "mean_current_a": current_area / duration if duration else samples[0]["current_a"],
            "rms_current_a": math.sqrt(i_squared_time / duration)
            if duration else abs(samples[0]["current_a"]),
            "min_voltage_v": min(s["voltage_v"] for s in samples),
            "max_voltage_v": max(s["voltage_v"] for s in samples),
            "max_sample_gap_s": max((b["elapsed_s"] - a["elapsed_s"]
                                     for a, b in zip(samples, samples[1:])), default=0),
            "estimated_electrical_energy_j": integral(
                samples, lambda s: s["current_a"] * s["voltage_v"]),
            "estimated_i_squared_time_a2s": i_squared_time,
            "tail_observed_duration_s": tail_duration,
            "tail_mean_current_a": integral(tail, lambda s: s["current_a"]) / tail_duration
            if tail_duration else tail[0]["current_a"],
            "tail_peak_current_a": max(s["current_a"] for s in tail),
            "settling_threshold_a": settling_threshold_a,
            "settled_at_elapsed_s": candidate["elapsed_s"] if settled else None}


def analyze(paths, baseline_path=None, settling_threshold_a=0.2):
    baseline = None
    if baseline_path:
        capture, samples = read_capture(baseline_path, baseline=True)
        powered = [s for s in samples if s["voltage_v"] >= 4.5]
        if not powered:
            raise ValueError("baseline has no powered samples")
        baseline = {"path": str(baseline_path), "status": capture["status"],
                    **phase_statistics(powered, settling_threshold_a)}
    reports = []
    for path in paths:
        capture, samples = read_capture(path)
        phases = {}
        groups = {"cold_start_and_centering": [s for s in samples
                    if s["phase"] in ("relay_startup", "start") and s["voltage_v"] >= 4.5]}
        groups.update({phase: [s for s in samples if s["phase"] == phase]
                       for phase in ("small_move", "return", "rail_startup_pwm_off",
                                     "powered_pwm_off", "motor_enable")})
        neutral = capture["status"].startswith("bench_neutral_")
        if neutral:
            groups.update({phase: [s for s in samples if s["phase"] == phase and
                                  (phase != "neutral_rail_startup" or s["voltage_v"] >= 4.5)]
                           for phase in ("neutral_rail_startup", "neutral_baseline", "neutral_hold")})
            groups.update({f"neutral_stage_{stage:02d}": [s for s in samples
                           if s["phase"] == "neutral_stage" and s["stage"] == stage]
                           for stage in sorted({s["stage"] for s in samples if s["phase"] == "neutral_stage"})})
        for name, group in groups.items():
            if not group:
                continue
            phases[name] = phase_statistics(group, settling_threshold_a)
            if baseline:
                phases[name]["mean_above_baseline_a"] = (
                    phases[name]["mean_current_a"] - baseline["mean_current_a"])
                phases[name]["peak_above_baseline_a"] = (
                    phases[name]["peak_current_a"] - baseline["mean_current_a"])
        joint_indices = capture.get("joint_indices")
        if joint_indices is None and "joint_index" in capture:
            joint_indices = [capture["joint_index"]]
        count = capture.get("enabled_channels_during_trial",
                            len(joint_indices) if isinstance(joint_indices, list) else None)
        if neutral and (type(count) is not int or not 0 <= count <= 18 or
                joint_indices != list(NEUTRAL_ORDER[:count]) or
                (samples and count != samples[-1]["stage"])):
            raise ValueError("neutral capture count must match final observed prefix")
        if not neutral and count == 2 and (not isinstance(joint_indices, list) or len(joint_indices) != 2 or
                any(type(i) is not int or not 0 <= i < 18 for i in joint_indices) or
                joint_indices[0] >= joint_indices[1]):
            raise ValueError("paired capture requires exactly two canonical joint IDs")
        reports.append({"path": str(path), "status": capture["status"],
                        "censored": capture["status"] in STOPPED,
                        "no_observed_samples": not samples,
                        "shutdown_confirmed": capture.get("shutdown_confirmed"),
                        "enabled_channels_during_trial": count,
                        "joint_indices": joint_indices,
                        "sequence_kind": "neutral_staged" if neutral else "fixed_outputs",
                        "phases": phases})
    if any(r["sequence_kind"] == "neutral_staged" for r in reports):
        identity = reports[0]["joint_indices"]
        if any(r["sequence_kind"] != "neutral_staged" or r["joint_indices"] != identity
               for r in reports):
            raise ValueError("do not pool staged neutral with fixed or different-prefix trials")
    elif any(r["enabled_channels_during_trial"] == 2 for r in reports):
        identity = reports[0]["joint_indices"]
        if any(r["enabled_channels_during_trial"] != 2 or r["joint_indices"] != identity
               for r in reports):
            raise ValueError("do not pool paired captures with single-servo or different-pair trials")
    summary = {}
    for phase in {key for report in reports for key in report["phases"]}:
        present = [r for r in reports if phase in r["phases"]]
        complete = [r["phases"][phase] for r in present if not r["censored"]]
        peaks = [p["peak_current_a"] for p in complete]
        summary[phase] = {"recorded_trials": len(present),
                          "completed_trials": len(complete),
                          "censored_trials": sum(r["censored"] for r in present),
                          "completed_peak_min_a": min(peaks) if peaks else None,
                          "completed_peak_median_a": statistics.median(peaks) if peaks else None,
                          "completed_peak_max_a": max(peaks) if peaks else None}
    return {"schema_version": 1, "sample_source": "aggregate_servo_rail",
            "baseline": baseline, "trials": reports, "phase_summary": summary,
            "qualification": "not_qualified_for_simultaneous_enable",
            "limitations": ["Sampled peaks can miss faster excursions.",
                            "Electrical integrals use interpolation between observed samples.",
                            "Baseline subtraction requires matched hardware and is not per-servo sensing.",
                            "Group statistics require comparable conditions; small runs do not establish p99."]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures", nargs="+")
    parser.add_argument("--baseline")
    parser.add_argument("--settling-threshold-a", type=float, default=0.2)
    args = parser.parse_args()
    if not math.isfinite(args.settling_threshold_a) or args.settling_threshold_a < 0:
        parser.error("settling threshold must be finite and non-negative")
    try:
        result = analyze(args.captures, args.baseline, args.settling_threshold_a)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    print(json.dumps(result, sort_keys=True, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
