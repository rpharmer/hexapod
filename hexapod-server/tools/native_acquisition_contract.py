#!/usr/bin/env python3
"""Offline finite-acquisition declarations; never estimator/control admission.

Timing Evidence.integration_us alone does not identify a sensor response.
This test-local sidecar adds that missing meaning without extending the wire.
An unknown response (including possible IIR tails) stays in the model and
makes exact finite-source evaluation unavailable. No alternative is dropped.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path


def need(condition, message):
    if not condition:
        raise ValueError(message)


def unique(pairs):
    result = {}
    for key, value in pairs:
        need(key not in result, "duplicate JSON key")
        result[key] = value
    return result


def load(data):
    def finite_float(text):
        result = float(text)
        need(math.isfinite(result), "nonfinite JSON number")
        return result
    return json.loads(data, object_pairs_hook=unique,
                      parse_float=finite_float,
                      parse_constant=lambda value: (_ for _ in ()).throw(ValueError("nonfinite JSON")))


def keys(value, names):
    need(isinstance(value, dict) and set(value) == set(names), "missing/unknown contract field")


def integer(value):
    need(type(value) is int and 0 <= value <= 2**64-1, "invalid unsigned integer")
    return value


def hex_id(value, length):
    need(isinstance(value, str) and len(value) == length
         and all(c in "0123456789abcdef" for c in value) and any(c != "0" for c in value),
         "invalid context identifier")


def validate(value):
    keys(value, ("schema_version", "kind", "provenance", "source_sha256", "clock_domain",
                 "stream", "quantity", "frame", "output", "responses", "acquisitions",
                 "control_admission", "native_profile_admitted", "physical_operations"))
    need(type(value["schema_version"]) is int and value["schema_version"] == 1,
         "unsupported acquisition schema")
    need(value["kind"] == "finite_acquisition_declaration_not_admission", "wrong declaration kind")
    need(value["provenance"] in ("declared_synthetic", "native_unqualified"), "unsupported provenance")
    for name in ("control_admission", "native_profile_admitted", "physical_operations"):
        need(value[name] is False, "declaration cannot grant authority")
    hex_id(value["source_sha256"], 64)
    for name in ("clock_domain", "stream"):
        hex_id(value[name], 32)
    need(value["quantity"] == "specific_force_and_gyro" and value["frame"] == "sensor_axes",
         "unsupported quantity/frame")
    need(value["output"] in ("sample_or_mean", "integral"), "unsupported output units")
    responses = value["responses"]
    need(isinstance(responses, list) and 1 <= len(responses) <= 16, "empty/oversized response family")
    seen = set()
    for response in responses:
        keys(response, ("id", "kernel", "duration_us", "boundary"))
        name = response["id"]
        need(isinstance(name, str) and 0 < len(name) <= 64 and name not in seen,
             "duplicate/invalid response identity")
        seen.add(name)
        kernel = response["kernel"]
        need(kernel in ("point_regular", "uniform", "unknown_response"), "unsupported kernel")
        if kernel == "unknown_response":
            need(response["duration_us"] is None and response["boundary"] == "unknown",
                 "unknown response cannot assert finite support")
        elif kernel == "point_regular":
            need(integer(response["duration_us"]) == 0 and response["boundary"] in ("left", "right")
                 and value["output"] == "sample_or_mean", "invalid point/integral semantics")
        else:
            need(0 < integer(response["duration_us"]) <= 40000 and response["boundary"] == "[start,end)",
                 "invalid uniform support")
    rows = value["acquisitions"]
    need(isinstance(rows, list) and 0 < len(rows) <= 100000, "empty/oversized acquisition list")
    last_sequence = last_end = 0
    for row in rows:
        keys(row, ("sequence", "earliest_end_us", "latest_end_us", "arrival_us"))
        seq, early, late, arrival = (integer(row[k]) for k in
                                    ("sequence", "earliest_end_us", "latest_end_us", "arrival_us"))
        need(seq > last_sequence and early > 0 and late >= early and late >= last_end
             and arrival >= late, "invalid/reordered acquisition timing")
        for response in responses:
            if response["duration_us"] is not None:
                need(early > response["duration_us"], "support before clock origin")
        last_sequence, last_end = seq, late
    reasons = []
    if any(r["kernel"] == "unknown_response" for r in responses):
        reasons.append("unknown_response_retained_no_finite_support_or_tail_bound")
    if any(r["earliest_end_us"] != r["latest_end_us"] for r in rows):
        reasons.append("bounded_end_time_retained_exact_source_evaluation_unavailable")
    if value["provenance"] != "declared_synthetic":
        reasons.append("native_response_not_qualified")
    return {"structurally_valid": True, "exact_declared_source_evaluation_available": not reasons,
            "unavailable_reasons": reasons, "response_alternatives_retained": len(responses),
            "units": ["m/s", "rad"] if value["output"] == "integral" else ["m/s^2", "rad/s"],
            "independent_measurement_count_claimed": False,
            "native_profile_admitted": False, "control_admission": False, "physical_operations": False}


def declaration(source_sha, rows, kernel="point_regular", output="sample_or_mean"):
    """Test arrangement for the W2 declared synthetic stream, not hardware metadata."""
    return {"schema_version": 1, "kind": "finite_acquisition_declaration_not_admission",
            "provenance": "declared_synthetic", "source_sha256": source_sha,
            "clock_domain": "01"+"00"*15, "stream": "03"+"00"*15,
            "quantity": "specific_force_and_gyro", "frame": "sensor_axes", "output": output,
            "responses": [{"id": "declared-response", "kernel": kernel,
                           "duration_us": None if kernel == "unknown_response" else 5000 if kernel == "uniform" else 0,
                           "boundary": "unknown" if kernel == "unknown_response" else "[start,end)" if kernel == "uniform" else "left"}],
            "acquisitions": rows, "control_admission": False,
            "native_profile_admitted": False, "physical_operations": False}


def evaluate(value, source, epoch_us):
    """Evaluate EVERY declared alternative; no pointification or union pruning.

    Overlapping windows may share source impulses. They remain correlated;
    this function never counts them as independent probabilistic information.
    """
    status = validate(value)
    if not status["exact_declared_source_evaluation_available"]:
        return dict(status, evaluations=None)
    result = []
    for row in value["acquisitions"]:
        end = row["earliest_end_us"]-epoch_us
        need(0 <= end <= source.end_us, "acquisition outside complete source")
        alternatives = []
        for response in value["responses"]:
            duration = response["duration_us"]
            need(end >= duration, "incomplete acquisition history; extrapolation forbidden")
            if response["kernel"] == "point_regular":
                need(not (end == 0 and response["boundary"] == "left") and
                     not (end == source.end_us and response["boundary"] == "right"),
                     "one-sided point history outside declared source")
                state = source.point(end, left=response["boundary"] == "left")
                force, gyro = source.force(state), source.gyro(state)
            else:
                exposure = source.exposure(end-duration, end)
                force = exposure["mean_specific_force_sensor_mps2"]
                gyro = exposure["mean_gyro_sensor_radps"]
                if value["output"] == "integral":
                    force = [x*duration*1e-6 for x in force]
                    gyro = [x*duration*1e-6 for x in gyro]
            need(all(math.isfinite(x) for x in force+gyro), "nonfinite source evaluation")
            alternatives.append({"response_id": response["id"], "values": force+gyro})
        result.append({"sequence": row["sequence"], "alternatives": alternatives})
    return dict(status, evaluations=result)


def self_test():
    rows = [{"sequence": 1, "earliest_end_us": 1005000, "latest_end_us": 1005000, "arrival_us": 1007000}]
    good = declaration("a"*64, rows)
    need(validate(good)["exact_declared_source_evaluation_available"], "declared point refused")
    unknown = declaration("a"*64, rows, "unknown_response")
    need(not validate(unknown)["exact_declared_source_evaluation_available"], "unknown tail guessed finite")
    mixed = copy.deepcopy(good);mixed["responses"] += unknown["responses"]
    mixed["responses"][1]["id"] = "unknown-retained"
    need(validate(mixed)["response_alternatives_retained"] == 2 and
         not validate(mixed)["exact_declared_source_evaluation_available"], "unknown explanation discarded")
    uncertain = copy.deepcopy(good);uncertain["acquisitions"][0]["latest_end_us"] += 1
    need(not validate(uncertain)["exact_declared_source_evaluation_available"], "uncertain time made exact")
    native = copy.deepcopy(good);native["provenance"] = "native_unqualified"
    need(not validate(native)["exact_declared_source_evaluation_available"], "native model promoted")
    rejected = 0
    for change in range(12):
        bad = copy.deepcopy(good)
        if change == 0: bad["control_admission"] = True
        elif change == 1: bad["schema_version"] = True
        elif change == 2: bad["responses"] *= 2
        elif change == 3: bad["acquisitions"][0]["arrival_us"] = 1
        elif change == 4: bad["output"] = "integral"
        elif change == 5: bad["responses"][0]["duration_us"] = 5000
        elif change == 6: bad["source_sha256"] = "0"*64
        elif change == 7: bad["clock_domain"] = "not-a-clock"
        elif change == 8: bad["acquisitions"][0]["sequence"] = True
        elif change == 9: bad["responses"][0]["kernel"] = "assumed_IIR_truncated"
        elif change == 10: bad["acquisitions"] *= 2
        else: bad["unexpected"] = "truth"
        try: validate(bad)
        except ValueError: rejected += 1
        else: raise ValueError("invalid declaration accepted")
    for text in ('{"x":1,"x":2}', '{"x":NaN}', '{"x":1e999}'):
        try: load(text)
        except ValueError: rejected += 1
        else: raise ValueError("ambiguous JSON accepted")
    return {"kind": "finite_acquisition_contract_self_test_not_admission", "malformed_rejected": rejected,
            "unknown_and_bounded_timing_retained": True, "control_admission": False, "physical_operations": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--contract", type=Path)
    parser.add_argument("--contract-sha256")
    args = parser.parse_args()
    if args.self_test: return self_test()
    need(args.contract is not None and args.contract_sha256 is not None, "explicit path and checksum required")
    raw = args.contract.read_bytes()
    need(hashlib.sha256(raw).hexdigest() == args.contract_sha256, "contract checksum mismatch")
    result = validate(load(raw))
    need(args.contract.read_bytes() == raw, "contract changed during validation")
    return result


if __name__ == "__main__":
    print(json.dumps(main(), allow_nan=False))
