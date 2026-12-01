#!/usr/bin/env python3
"""Compare native raw receipt cadence with an explicit software profile.

No device access, settings change, timing inference or native fusion admission.
The requested rate is a declaration, not readback. Leading/trailing silence is
reported separately; this diagnostic's gap limit is between receipt groups.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
from analyze_yahboom_rate_trial import raw_capture, statistics, require, equivalent, read_regular_bytes, read_jsonl
from analyze_yahboom_rate_trial import analyze as analyze_rate_trial, analyze_configuration


def read_profile(path):
    data = read_regular_bytes(path, 16384)
    def pairs(items):
        result = {}
        for key, value in items:
            require(key not in result, "duplicate profile key")
            result[key] = value
        return result
    def constant(_):
        raise ValueError("non-finite profile constant")
    return data, json.loads(data, object_pairs_hook=pairs, parse_constant=constant)


def validate(profile):
    require(type(profile) is dict and set(profile) == {"schema_version", "format", "profile_id", "scope", "requested_hz",
            "request_evidence", "required_channels", "minimum_receipt_groups", "minimum_observed_hz", "maximum_observed_hz",
            "maximum_group_gap_us", "maximum_batched_fraction", "gap_basis", "acquisition_timing_qualified", "qualified_for_control"}, "profile keys")
    require(type(profile["schema_version"]) is int and profile["schema_version"] == 1 and profile["format"] == "yahboom_receipt_profile" and
            profile["scope"] == "wire_receipt_characterization_only" and profile["request_evidence"] == "profile_declaration_not_readback" and
            profile["gap_basis"] == "between_receipt_groups_only", "profile schema/scope")
    require(type(profile["profile_id"]) is str and 0 < len(profile["profile_id"]) <= 80, "invalid profile ID")
    require(type(profile["requested_hz"]) is int and 10 <= profile["requested_hz"] <= 100, "invalid requested rate")
    require(equivalent(profile["required_channels"], [4, 22, 38, 50]), "profile requires all four current-module channels")
    for key in ("minimum_receipt_groups", "maximum_group_gap_us"):
        require(type(profile[key]) is int and 0 < profile[key] <= 1000000, "invalid group/gap bound")
    for key in ("minimum_observed_hz", "maximum_observed_hz", "maximum_batched_fraction"):
        require(type(profile[key]) in (int, float) and math.isfinite(profile[key]), "invalid numeric profile bound")
    require(0 < profile["minimum_observed_hz"] <= profile["requested_hz"] <= profile["maximum_observed_hz"] <= 1000 and
            0 <= profile["maximum_batched_fraction"] < 1, "invalid profile envelope")
    require(profile["acquisition_timing_qualified"] is False and profile["qualified_for_control"] is False, "profile cannot grant authority")


def assess(profile, measured):
    validate(profile)
    require(type(measured.get("channels")) is list and equivalent([item.get("kind") for item in measured["channels"]], [4, 22, 38, 50]),
            "missing, duplicate or reordered receipt channels")
    channels = []
    for item in measured["channels"]:
        reasons = []
        groups, count = item["receipt_groups"], item["frames"]
        fraction = item["same_receipt_frames"] / count if count else None
        if groups < profile["minimum_receipt_groups"] or item["span_rate_hz"] is None:
            reasons.append("insufficient_receipt_groups")
        elif not profile["minimum_observed_hz"] <= item["span_rate_hz"] <= profile["maximum_observed_hz"]:
            reasons.append("observed_rate_mismatch")
        if item["group_gap_max_us"] > profile["maximum_group_gap_us"]:
            reasons.append("receipt_gap_exceeded")
        if fraction is not None and fraction > profile["maximum_batched_fraction"]:
            reasons.append("batch_fraction_exceeded")
        if item["invalid_frames"] or measured["bad_frames"]:
            reasons.append("invalid_frames")
        channels.append({**item, "batched_fraction": fraction, "reasons": reasons, "receipt_compatible": not reasons})
    return {"profile_id": profile["profile_id"], "requested_hz": profile["requested_hz"],
            "request_evidence": "profile_declaration_not_readback", "stage": "decoded_wire_receipts",
            "receipt_compatible": all(c["receipt_compatible"] for c in channels), "channels": channels,
            "end_stream_healthy": measured["valid_baseline"], "scope": "wire_receipt_characterization_only",
            "packet_loss_measurable": False, "every_sample_delivered_to_server": False,
            "acquisition_timing_qualified": False, "uncertainty_qualified": False, "qualified_for_control": False}


def analyze(profile_path, capture_path, trial_path=None):
    data, profile = read_profile(profile_path)
    header, end, chunks, capture_hash = raw_capture(capture_path)
    window = "whole_capture"
    measured = statistics(chunks, 0, end["elapsed_us"])
    if trial_path:
        _, _, records = read_jsonl(trial_path, 128 * 1024)
        if records[0].get("format") == "hexapod_yahboom_configuration_trial":
            trial = analyze_configuration(trial_path, capture_path)
            require(trial["operation"] == "report_rate_hz", "mode/query evidence is not rate readback")
            requested = trial["requested_value"]
        else:
            trial = analyze_rate_trial(trial_path, capture_path)
            requested = trial["requested_hz"]
        require(trial["capture_file_sha256"] == capture_hash and requested == profile["requested_hz"], "trial/profile rate or capture mismatch")
        measured = trial["phases"]["after"]
        window = "declared_after_rate_trial"
    result = assess(profile, measured)
    result["window"] = window
    if trial_path:
        result["request_evidence"] = "host_transmit_record_not_readback"
    result.update(schema_version=1, format="yahboom_receipt_profile_audit", profile_sha256=hashlib.sha256(data).hexdigest(),
                  capture_sha256=capture_hash, simulated=header["recorded"], source_stream=header["source_stream"],
                  clock_domain=header["clock_domain"], opens_serial_or_network=False)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", type=Path)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--report", type=Path)
    parser.add_argument("--trial", type=Path, help="validated rate trial: use its declared after window, not a hand-picked slice")
    args = parser.parse_args()
    try:
        result = analyze(args.profile, args.capture, args.trial)
        text = json.dumps(result, indent=2, allow_nan=False) + "\n"
        if args.report:
            fd = os.open(args.report, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
            with os.fdopen(fd, "w") as target:
                target.write(text)
        print(text, end="")
    except (ValueError, OSError, TypeError, KeyError) as error:
        parser.exit(1, str(error) + "\n")


if __name__ == "__main__":
    main()
