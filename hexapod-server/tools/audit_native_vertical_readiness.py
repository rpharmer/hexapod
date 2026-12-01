#!/usr/bin/env python3
"""Read-only DEVELOPMENT preflight, never a native/95%-coverage admission tool."""
import argparse
import hashlib
import json
import math
import os
import re
import stat

PROFILES = {"combined_100hz", "combined_wider_bounds", "combined_25hz_diagnostic",
            "exact_timing_software_oracle", "unmodelled_flow_bias_outside_contract", "combined_reversal_100hz", "combined_reversal_wider_bounds"}
NOMINAL = ("combined_100hz", "combined_wider_bounds", "combined_reversal_100hz", "combined_reversal_wider_bounds")
FIELDS = {"scope", "profile", "cycles", "height_ready", "vertical_ready", "flow_queries", "flow_ready", "truth_outside_flow",
          "cycle_p99_ns", "cycle_max_ns", "raw_period_cycles", "height_error_bound_rms_m", "velocity_error_bound_rms_mps",
          "height_error_bound_p95_m", "velocity_error_bound_p95_mps", "outside_contract_flow_bias_mps", "maximum_full_width",
          "exact_timing_software_oracle", "native_qualified", "control_authority"}


def unique_pairs(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate JSON key")
        result[key] = value
    return result


def audit(rows):
    if len(rows) != len(PROFILES):
        raise ValueError("complete seven-profile development report required")
    indexed = {}
    for row in rows:
        if not isinstance(row, dict) or set(row) != FIELDS:
            raise ValueError("exact versioned development fields required")
        name = row.get("profile")
        if name not in PROFILES or name in indexed:
            raise ValueError("unknown or duplicate development profile")
        if row.get("scope") != "native_development_not_qualification" or row.get("native_qualified") is not False or row.get("control_authority") is not False:
            raise ValueError("incorrect scope or authority")
        for key in ("cycles", "height_ready", "vertical_ready", "flow_queries", "flow_ready", "truth_outside_flow", "cycle_p99_ns", "cycle_max_ns", "raw_period_cycles"):
            if type(row.get(key)) is not int or row[key] < 0:
                raise ValueError("invalid integer metric")
        if not row["cycles"] or not row["flow_queries"] or row["flow_queries"] > row["cycles"] or row["height_ready"] > row["cycles"] or row["vertical_ready"] > row["cycles"] or row["flow_ready"] > row["flow_queries"] or row["truth_outside_flow"] > row["flow_ready"]:
            raise ValueError("inconsistent availability counts")
        for key in ("height_error_bound_rms_m", "velocity_error_bound_rms_mps", "height_error_bound_p95_m", "velocity_error_bound_p95_mps", "outside_contract_flow_bias_mps"):
            value = row.get(key)
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError("invalid finite error metric")
        widths = row.get("maximum_full_width")
        if not isinstance(widths, list) or len(widths) != 3 or any(type(v) not in (int, float) or not math.isfinite(v) or v < 0 for v in widths):
            raise ValueError("invalid enclosure widths")
        cycles = 600 if name.startswith("combined_reversal_") else 240
        if row["cycles"] != cycles or row["flow_queries"] != cycles // 2 or row["cycle_max_ns"] < row["cycle_p99_ns"] or row["raw_period_cycles"] != (4 if name == "combined_25hz_diagnostic" else 1):
            raise ValueError("incorrect versioned scenario or timing")
        if row["exact_timing_software_oracle"] is not (name == "exact_timing_software_oracle") or row["outside_contract_flow_bias_mps"] != (.05 if name == "unmodelled_flow_bias_outside_contract" else 0):
            raise ValueError("incorrect diagnostic/oracle/fault scenario")
        indexed[name] = row
    guarantees = {}
    for name in NOMINAL:
        row = indexed[name]
        guarantees[name] = {
            "height_sufficient_error_bound": row["height_error_bound_rms_m"] <= .010 and row["height_error_bound_p95_m"] <= .020,
            "velocity_sufficient_error_bound": row["velocity_error_bound_rms_mps"] <= .030 and row["velocity_error_bound_p95_mps"] <= .060,
            "availability_screen": row["height_ready"] / row["cycles"] >= .95 and row["vertical_ready"] / row["cycles"] >= .95 and row["flow_ready"] / row["flow_queries"] >= .95,
            "conditional_flow_containment": row["truth_outside_flow"] == 0,
            "reference_host_cycle_p99_screen": row["cycle_p99_ns"] <= 50_000_000,
        }
    return {"schema_version": 2, "scenario_contract": "seven-profile-v2", "format": "native_vertical_development_preflight",
            "development_guarantees": guarantees,
            "sufficient_development_screen": all(all(v.values()) for v in guarantees.values()),
            "point_accuracy_scored": False, "statistical_95_coverage_scored": False,
            "independent_qualification_trials": 0, "continuous_software_admission": False,
            "native_qualified": False, "uncertainty_qualified": False, "control_authority": False,
            "outside_contract_fault": {"flow_bias_mps": indexed["unmodelled_flow_bias_outside_contract"]["outside_contract_flow_bias_mps"],
                                       "truth_outside_flow": indexed["unmodelled_flow_bias_outside_contract"]["truth_outside_flow"]},
            "remaining": ["freeze independent continuous uncertainty/point-or-set output contract before scoring",
                          "development error-bound screens do not qualify a statistical confidence region",
                          "physical timing/mount/noise/flow-unit evidence remains unqualified",
                          "app rollout gate remains closed; no normal runtime source is selected"]}


def regular_bytes(path, maximum_bytes=1_048_576):
    if type(maximum_bytes) is not int or not 0 < maximum_bytes <= 8_388_608:
        raise ValueError("bounded offline size limit required")
    if not hasattr(os, "O_PATH"):
        raise ValueError("bounded offline input requires Linux/WSL")
    fd = os.open(path, os.O_PATH | os.O_NOFOLLOW | os.O_CLOEXEC)
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_size > maximum_bytes:
            raise ValueError("bounded regular report file required")
        reader = os.open(f"/proc/self/fd/{fd}", os.O_RDONLY | os.O_CLOEXEC)
        with os.fdopen(reader, "rb") as stream:
            data = stream.read(maximum_bytes+1)
        if len(data) > maximum_bytes:
            raise ValueError("report grew beyond limit")
        return data
    finally:
        os.close(fd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input")
    parser.add_argument("--report", help="new output file; never overwrite evidence")
    args = parser.parse_args()
    data = regular_bytes(args.input)
    rows = []
    summaries = 0
    for line in data.decode("utf-8").splitlines():
        if re.fullmatch(r"native_development checks=[1-9][0-9]* no_confidence_claim=true control_authority=false", line):
            summaries += 1
        else:
            rows.append(json.loads(line, object_pairs_hook=unique_pairs))
    if summaries != 1:
        raise ValueError("one complete development summary required")
    report = audit(rows)
    report["input_sha256"] = hashlib.sha256(data).hexdigest()
    output = json.dumps(report, indent=2, allow_nan=False) + "\n"
    if args.report:
        fd = os.open(args.report, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_CLOEXEC, 0o600)
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            stream.write(output)
    print(output, end="")


if __name__ == "__main__":
    main()
