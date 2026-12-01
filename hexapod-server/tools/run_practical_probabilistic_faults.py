"""Fixed software-only negative replay matrix; never an accuracy admission.

Validate an intact generated bundle FIRST, then explicitly mutate its public
stream outside the nominal model. Preserve the original bundle and every log.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import subprocess

from audit_practical_probabilistic_contract import CONTRACT, read_json
from check_practical_probabilistic_trial import causal_messages, load_bundle
from run_practical_probabilistic_development import candidate_json, write

ROOT = Path(__file__).resolve().parents[2]


def fault_cases(original):
    start = original["trial_start_us"]
    cases = []

    def add(name, inputs, probes=(), returncode=0, minimum_rejected=0, limitation=None):
        inputs["events"].sort(key=lambda e:(e["delivered_us"], e["acquired_end_us"], e["kind"], e["sequence"]))
        cases.append({"name": name, "inputs": inputs, "probes": probes, "returncode": returncode,
                      "minimum_rejected": minimum_rejected, "limitation": limitation})

    add("nominal_control", copy.deepcopy(original), [(2500000, (True, True, True))])
    for source, expected in (("flow", (True, False, True)), ("range", (False, False, True)), ("imu", (False, False, False))):
        data = copy.deepcopy(original)
        data["events"] = [e for e in data["events"] if not (e["kind"] == source and start+2000000 <= e["acquired_end_us"] <= start+3000000)]
        add(source+"_one_second_dropout", data, [(2500000, expected), (3500000, (True, True, True))])
    data = copy.deepcopy(original)
    data["events"] = [e for e in data["events"] if not start+2000000 <= e["acquired_end_us"] <= start+2300000]
    add("all_sources_gap_requires_restart", data, [(2150000, (False, False, False)), (3500000, (False, False, False))],
        minimum_rejected=1, limitation="No supported automatic reinitialization after a >50 ms complete acquisition gap; remains unavailable, never silently resets to rest.")
    for name in ("late_within_lag", "stale_identity", "mutated_identity", "future_acquisition", "invalid_pitch", "invalid_range", "wrong_exposure_operator", "wrong_epoch"):
        data = copy.deepcopy(original)
        kind = "flow" if name in ("late_within_lag", "wrong_exposure_operator") else "range" if name == "invalid_range" else "imu"
        event = next(e for e in data["events"] if e["kind"] == kind and e["acquired_end_us"] == start+2000000)
        if name == "late_within_lag":
            event["delivered_us"] = event["acquired_end_us"]+150000
            add(name, data, [(2500000, (True, True, True))])
            continue
        if name == "stale_identity":
            event = copy.deepcopy(next(e for e in data["events"] if e["kind"] == "imu" and e["acquired_end_us"] == start))
            event["delivered_us"] = start+2000000
            data["events"].append(event)
        elif name == "mutated_identity":
            event = copy.deepcopy(event)
            event["delivered_us"] += 1
            event["values"][6] += .5
            data["events"].append(event)
        elif name == "future_acquisition":
            event["delivered_us"] = event["acquired_end_us"]-1
        elif name == "invalid_pitch":
            event["values"][1] = .8
        elif name == "invalid_range":
            event["values"][0] = -1
        elif name == "wrong_exposure_operator":
            event["acquired_start_us"] = event["acquired_end_us"]
        else:
            event["epoch"] = 2
            add(name, data, returncode=2, limitation="This fixed-epoch offline executable rejects restart/epoch transitions; runtime restart integration is not implemented.")
            continue
        add(name, data, [(2050000, (False, False, False)), (2500000, (True, True, True))], minimum_rejected=1)
    data = copy.deepcopy(original)
    data["profile_id"] = "unknown_physical_sensor"
    add("unsupported_source_profile", data, returncode=2)
    # A model-mismatch diagnostic, NOT a guaranteed fault-detection test. The
    # injected angular-rate bias is equivalent to translation at nominal .18 m
    # camera height on the stationary reference. Other scenarios are labelled.
    data = copy.deepcopy(original)
    for event in data["events"]:
        if event["kind"] == "flow":
            event["values"][0] += .05/.18*.02
    add("indistinguishable_flow_bias", data, limitation="Constant optical-flow bias can be followed as real velocity; no detection guarantee or coverage admission.")
    return cases


def statuses(row):
    return (row["estimate"]["status"]["height"] == "valid", row["estimate"]["status"]["velocity"] == "valid", row["auxiliary"]["tilt_status"] == "valid")


def run_faults(bundle_dir, candidate, output_dir, timeout=120):
    inputs, references, _, manifest = load_bundle(bundle_dir, read_json(ROOT/CONTRACT))
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=False)
    candidate = Path(candidate).resolve()
    result = {"scope": "fixed_negative_replays_outside_nominal_distribution_not_qualification", "trial": inputs["trial"],
              "scenario": manifest["scenario"], "original_input_sha256": manifest["artifact_sha256"]["inputs.json"],
              "candidate_sha256": hashlib.sha256(candidate.read_bytes()).hexdigest(),
              "driver_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(), "cases": [],
              "software_qualified": False, "uncertainty_qualified": False, "hardware_qualified": False, "control_authority": False}
    for case in fault_cases(inputs):
        directory = out/case["name"]
        directory.mkdir()
        messages = "".join(json.dumps(m, allow_nan=False)+"\n" for m in causal_messages(case["inputs"]))
        (directory/"public-input.jsonl").write_text(messages)
        try:
            child = subprocess.run([str(candidate)], input=messages, text=True, capture_output=True, timeout=timeout)
        except subprocess.TimeoutExpired as error:
            def text(x):
                return x.decode(errors="replace") if isinstance(x, bytes) else (x or "")
            (directory/"candidate.jsonl").write_text(text(error.stdout))
            (directory/"candidate.stderr").write_text(text(error.stderr))
            write(directory/"case.json", {"name": case["name"], "checks_pass": False, "reason": "timeout", "control_authority": False})
            write(out/"faults.json", {**result, "incomplete": True, "checks_pass": False})
            raise
        (directory/"candidate.jsonl").write_text(child.stdout)
        (directory/"candidate.stderr").write_text(child.stderr)
        rows = [candidate_json(line) for line in child.stdout.splitlines()]
        by_time = {row["estimate"]["query_us"]: row for row in rows}
        checks = [{"name": "expected_exit", "pass": child.returncode == case["returncode"]}]
        if child.returncode == 0:
            checks.append({"name": "complete_query_schedule", "pass": [r["estimate"]["query_us"] for r in rows] == inputs["queries_us"]})
        checks.append({"name": "no_authority", "pass": all(r["diagnostics"]["control_authority"] is False for r in rows)})
        invalid_publications = 0
        for row in rows:
            est, aux = row["estimate"], row["auxiliary"]
            q, done = est["query_us"], est["completed_us"]
            age = lambda t, limit: 0 < t <= q <= done and done-t <= limit and done-q <= 50000
            h, v, tilt = statuses(row)
            invalid_publications += bool(h and (not age(est["last_fast_us"], 50000) or not age(est["last_range_us"], 150000)))
            invalid_publications += bool(v and (not age(est["last_fast_us"], 50000) or not age(est["last_range_us"], 150000) or not age(row["diagnostics"]["last_flow_us"], 50000)))
            invalid_publications += bool(tilt and not age(est["last_fast_us"], 50000))
            if (h or v) and est["mean_h_vx_vy"] is None or tilt and aux["tilt_rp_rad"] is None:
                invalid_publications += 1
        checks.append({"name": "no_falsely_fresh_publication", "pass": invalid_publications == 0})
        rejected = rows[-1]["diagnostics"]["rejected_events"] if rows else 0
        if case["returncode"] == 0:
            checks.append({"name": "expected_rejection_visible", "pass": rejected >= case["minimum_rejected"]})
        for offset, expected in case["probes"]:
            row = by_time.get(inputs["trial_start_us"]+offset)
            actual = statuses(row) if row else None
            checks.append({"name": f"publication_probe_{offset}", "pass": actual == expected, "expected_h_v_t": expected, "observed_h_v_t": actual})
        errors = []
        for ref in references:
            row = by_time.get(ref["query_us"])
            if ref["query_us"]-inputs["trial_start_us"] >= 2000000 and row and row["estimate"]["mean_h_vx_vy"] is not None:
                mean = row["estimate"]["mean_h_vx_vy"]
                errors.append(math.hypot(mean[1]-ref["velocity_xy_mps"][0], mean[2]-ref["velocity_xy_mps"][1]))
        record = {"name": case["name"], "returncode": child.returncode, "expected_returncode": case["returncode"],
                  "public_input_sha256": hashlib.sha256(messages.encode()).hexdigest(), "scheduled_queries": len(inputs["queries_us"]), "emitted_queries": len(rows),
                  "rejected_events": rejected, "invalid_publications": invalid_publications,
                  "checks": checks, "checks_pass": all(c["pass"] for c in checks), "limitation": case["limitation"],
                  "velocity_error_rmse_mps_including_unavailable": math.sqrt(sum(e*e for e in errors)/len(errors)) if errors else None,
                  "retained_peak": max((r["diagnostics"]["retained"] for r in rows), default=0),
                  "last_replay_applications_peak": max((r["diagnostics"]["last_replay_applications"] for r in rows), default=0),
                  "control_authority": False}
        write(directory/"case.json", record)
        result["cases"].append(record)
        write(out/("progress-"+str(len(result["cases"]))+".json"), result)
    result["checks_pass"] = all(c["checks_pass"] for c in result["cases"])
    result["unscored"] = ["production_worker_queue_and_deadline_injection", "full_hardware_source_restart", "biased_model_coverage", "qualification"]
    write(out/"faults.json", result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle-dir", type=Path, required=True)
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--timeout", type=int, default=120)
    args = parser.parse_args()
    try:
        result = run_faults(args.bundle_dir, args.candidate, args.output_dir, args.timeout)
        print(json.dumps({"scope": result["scope"], "checks_pass": result["checks_pass"], "cases": [{"name": c["name"], "checks_pass": c["checks_pass"]} for c in result["cases"]], "control_authority": False}, indent=2))
        return 0 if result["checks_pass"] else 1
    except (ValueError, KeyError, OSError, subprocess.TimeoutExpired) as error:
        parser.exit(2, f"fault replay failed: {error}\n")


if __name__ == "__main__":
    raise SystemExit(main())
