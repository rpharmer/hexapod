#!/usr/bin/env python3
"""Read-only software-observation delivery check. Never scores or activates control."""
import argparse
import json
import math
from pathlib import Path
from audit_practical_native_captures import audit, decode as strict_json
from verify_practical_block_qualification import checksum, check_junit
from run_practical_block_holdout import preflight, validate_rows

BASELINE_SHA = "20405ae5c30c8446fc439704f10fc50989dab070c7e356babe78e53c4a9441af"
CONTINUOUS_CONTRACT_SHA = "ab5e7232696cba8ede8f96c191ff7d7e459964dd3e5579afff2cac94c9e86086"


def require(ok, why):
    if not ok:raise ValueError(why)


def number(value, low, high):
    return type(value) in (int, float) and math.isfinite(value) and low <= value <= high


def profile(row, threads):
    require(row.get("role") == "continuous_owned_source_actual_server_profile" and type(row.get("duration_s")) is int and row.get("duration_s") == 12
            and type(row.get("background_load_threads")) is int and row.get("background_load_threads") == threads, "wrong profile scope")
    require(all(type(row.get(k)) is int and row[k] == 1922 for k in ("source_events", "processed", "timed_events")), "incomplete input timing")
    require(number(row.get("availability"), .95, 1) and number(row.get("after_six_second_availability"), .95, 1), "availability failed")
    require(type(row.get("valid_packets")) is int and row["valid_packets"] >= 100, "wire path not exercised")
    for k in ("deadline_misses", "lost", "stale_completions", "worker_terminal"):
        require(type(row.get(k)) is int and row[k] == 0, "runtime fault")
    for k in ("max_queue_us", "max_compute_us", "max_combined_us", "cached_read_p99_us"):
        require(type(row.get(k)) is int and 0 <= row[k] <= 50000, "deadline/cost failed")
    for k in ("active_estimate_polluted", "calibrated_regions", "native_qualified", "control_authority"):
        require(row.get(k) is False, "scope or authority changed")
    require(row.get("profile_gates_passed") is True, "profile failed")
    return row


def long_run(rows):
    require(len(rows) == 4, "incomplete continuous functional run")
    for i, row in enumerate(rows[:3]):
        require(row.get("role") == "continuous_functional_profile" and type(row.get("profile")) is int and row.get("profile") == i
                and all(type(row.get(k)) is int for k in ("duration_s", "events", "queries"))
                and row.get("duration_s") == 600 and row.get("events") == 96002 and row.get("queries") == 599601, "wrong continuous profile")
        require(number(row.get("availability"), .99, 1) and type(row.get("available_queries")) is int
                and 0 <= row["available_queries"] <= 599601
                and abs(row["available_queries"]/599601-row["availability"]) < 1e-6, "continuous availability failed")
        for name, limit in (("height_rmse_m", .01), ("height_max_error_m", .02), ("velocity_rmse_mps", .03), ("velocity_max_error_mps", .06)):
            require(number(row.get(name), 0, limit), "continuous point accuracy failed")
        require(type(row.get("processor_bytes")) is int and 0 < row["processor_bytes"] <= 20480, "unbounded processor state")
        require(row.get("gates_passed") is True and row.get("uncertainty_qualified") is False
                and row.get("control_authority") is False, "functional result became a confidence claim")
    last = rows[3]
    require(last.get("role") == "continuous_functional_faults_and_limit" and last.get("unavailable_probes_passed") is True
            and type(last.get("recovery_us")) is list and len(last["recovery_us"]) == 3
            and all(type(x) is int and 0 < x <= 600000 for x in last["recovery_us"]), "continuous recovery failed")
    require(number(last.get("persistent_range_bias_followed_m"), .025, float("inf")), "bias limitation hidden")
    require(last.get("gates_passed") is True and all(last.get(k) is False for k in
            ("statistical_coverage_scored", "native_qualified", "control_authority")), "continuous scope changed")
    return rows


def cadence(rows, phase=False):
    expected = ((10, 3), (10, 9), (20, 3)) if phase else ((10, 0), (20, 0), (40, 0))
    require(len(rows) == 3, "missing rate/phase characterization")
    for row, (period, offset) in zip(rows, expected):
        require(row.get("role") == ("native_phase_software_characterization" if phase else "native_rate_software_characterization")
                and row.get("imu_period_ms") == period and (not phase or row.get("imu_phase_ms") == offset)
                and row.get("queries") == 9601 and row.get("duration_s") == 10, "wrong rate/phase case")
        available = row.get("available_queries")
        require(type(available) is int and 0 <= available <= 9601 and number(row.get("availability"), 0, 1)
                and abs(available/9601-row["availability"]) < 1e-6, "invalid rate availability")
        supported = row["availability"] >= .99
        require(row.get("availability_gate") == .99 and row.get("availability_gate_passed") is supported, "rate failure hidden")
        require(number(row.get("height_rmse_m"), 0, .01) and number(row.get("velocity_rmse_mps"), 0, .03), "rate available-point accuracy failed")
        require(supported == (period == 10 or not phase and period == 20), "unexpected rate result; inspect, do not relabel")
        require(row.get("native_qualified") is False and row.get("control_authority") is False, "rate test granted authority")
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("long-run", "cadence-screen", "phase-screen", "clean-profile", "contended-profile", "server-junit", "runtime-junit", "visualiser-junit", "output"):
        p.add_argument("--"+name, type=Path, required=True)
    args = p.parse_args();root = Path(__file__).resolve().parents[2]
    hardware = root/"docs/testing-baselines/hardware"
    baseline = hardware/"practical-block-scoped-qualification-2026-10-22.json"
    require(checksum(baseline) == BASELINE_SHA, "prior qualification record changed")
    manifest_path = hardware/"practical-block-heldout-freeze-2026-10-22.json"
    manifest = strict_json(manifest_path.read_text());preflight(manifest, root, root/"hexapod-server/build-tests/bench_practical_block_outputs")
    results = hardware/"practical-block-heldout-2026-10-22"
    original = strict_json((results/"report.json").read_text())
    rows = [strict_json(x) for x in (results/"stdout.jsonl").read_text().splitlines() if x.strip()]
    require((results/"frozen-manifest.json").read_bytes() == manifest_path.read_bytes()
            and original.get("manifest_sha256") == checksum(manifest_path) and original.get("results") == rows
            and original.get("launches") == 1 and original.get("complete") is True and original.get("source_unchanged") is True
            and original.get("timed_out") is False and original.get("returncode") == 0 and validate_rows(rows, manifest), "frozen pass invalid")
    contract = hardware/"practical-continuous-processing-contract-v1-2026-10-22.json"
    require(checksum(contract) == CONTINUOUS_CONTRACT_SHA, "functional contract changed after execution")
    continuous = long_run([strict_json(x) for x in args.long_run.read_text().splitlines() if x.strip()])
    rates = cadence([strict_json(x) for x in args.cadence_screen.read_text().splitlines() if x.strip()])
    phases = cadence([strict_json(x) for x in args.phase_screen.read_text().splitlines() if x.strip()], True)
    clean = profile(strict_json(args.clean_profile.read_text()), 0)
    contended = profile(strict_json(args.contended_profile.read_text()), 2)
    counts = {
        "server": check_junit(args.server_junit, 51, ("practical_continuous_source", "practical_continuous_processing",
            "practical_native_evidence", "practical_native_audit", "practical_v1_source_fidelity", "practical_v1_equivalence", "practical_software_delivery_verifier")),
        "runtime": check_junit(args.runtime_junit, 10, ("robot_runtime_freshness_gate_matrix", "safety_supervisor_transitions")),
        "visualiser": check_junit(args.visualiser_junit, 20, ("test_practical_observation",))}
    inventory = hardware/"practical-native-capture-inventory-2026-10-22.json"
    native = audit(inventory.read_bytes(), root)
    require(native == strict_json((hardware/"practical-native-capture-audit-2026-10-22.json").read_text()), "native audit no longer reproduces")
    paths = [baseline, manifest_path, results/"report.json", results/"stdout.jsonl", contract, inventory,
             hardware/"practical-native-capture-audit-2026-10-22.json", args.long_run, args.cadence_screen, args.phase_screen, args.clean_profile, args.contended_profile,
             args.server_junit, args.runtime_junit, args.visualiser_junit]
    paths += list((root/"hexapod-server/include/observation/practical_v1").glob("*.hpp"))
    paths += [root/x for x in ("hexapod-server/include/observation/native_evidence.hpp", "hexapod-server/src/observation/practical_v1.cpp",
        "hexapod-server/tools/audit_practical_native_captures.py", "hexapod-server/tools/verify_practical_software_delivery.py",
        "hexapod-server/build-tests/libhexapod_practical_observation_v1.a", "hexapod-server/build-tests/test_practical_continuous_source",
        "hexapod-server/build-tests/bench_practical_continuous", "hexapod-server/build-tests/bench_practical_continuous_server")]
    out = {"schema_version": 1, "date": "2026-10-22", "role": "P6_S_software_observation_delivery_not_native_or_control_admission",
           "bounded_software_observation_delivery_passed": True, "continuous_point_observation_software_checks_passed": True,
           "coverage_scope": "prior frozen bounded synthetic contract only; no new continuous/native confidence qualification",
           "regressions": counts, "continuous_functional": continuous, "runtime_profiles": {"clean": clean, "contended": contended},
           "native_rate_characterization": rates, "native_phase_characterization": phases,
           "native_cadence_admitted": False,
           "native_blocked_premises": native["blocked_premises"], "native_qualified": False, "continuous_uncertainty_qualified": False,
           "software_admission_passed": False, "uncertainty_qualified": False, "control_authority": False,
           "normal_runtime_producer_selected": False, "physical_validation_deferred": True, "scorer_invocations": 0,
           "source_and_evidence_sha256": {str(path.relative_to(root)) if path.is_relative_to(root) else str(path): checksum(path) for path in paths}}
    with args.output.open("x") as dest:json.dump(out, dest, indent=2, allow_nan=False);dest.write("\n")
    print(json.dumps({k: out[k] for k in ("bounded_software_observation_delivery_passed", "continuous_point_observation_software_checks_passed",
        "native_qualified", "continuous_uncertainty_qualified", "software_admission_passed", "control_authority", "scorer_invocations")}, sort_keys=True))
    return 0


if __name__ == "__main__":raise SystemExit(main())
