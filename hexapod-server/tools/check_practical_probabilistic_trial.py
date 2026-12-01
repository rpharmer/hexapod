"""Validate complete development schedules and artifact separation before scoring."""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

from audit_practical_probabilistic_contract import CONTRACT, read_json, validate
from score_practical_probabilistic_replay import REFERENCE_FIELDS, score


SCHEMA = "practical-probabilistic-development-trial-v1"


def canonical_hash(value):
    data = (json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)+"\n").encode()
    return hashlib.sha256(data).hexdigest()


def fields(value, names):
    if type(value) is not dict or set(value) != set(names.split()):
        raise ValueError("missing/unknown schema fields")


def integer(x):
    if type(x) is not int or not 0 <= x <= 2**63-1:
        raise ValueError("nonnegative integer required")
    return x


def finite_vector(x, n):
    if type(x) is not list or len(x) != n or any(type(v) not in (int, float) or not math.isfinite(v) for v in x):
        raise ValueError("invalid finite vector")


def check_bundle(inputs, references, auxiliary, manifest, contract):
    validate(contract)
    extra = " motion_variant" if "motion_variant" in manifest else ""
    fields(manifest, "schema scope trial scenario regime seed noiseless_control delivery start_us duration_us query_period_us query_count coverage_query_us event_counts flow_quadrature contract_sha256 generator_sha256 artifact_sha256 private_flow_diagnostics software_qualified hardware_qualified control_authority"+extra)
    if extra and (manifest["motion_variant"] not in ("height_low", "height_high", "tilt_turn", "rapid_changes") or manifest["motion_variant"] == "rapid_changes" and manifest["scenario"] != "changing_velocity"):
        raise ValueError("unsupported private motion variant")
    if manifest["schema"] != SCHEMA or manifest["scope"] != "development_only_not_qualification":
        raise ValueError("wrong development manifest")
    if any(manifest[k] is not False for k in ("software_qualified", "hardware_qualified", "control_authority")):
        raise ValueError("development manifest grants authority")
    if manifest["contract_sha256"] != canonical_hash(contract):
        raise ValueError("wrong contract hash")
    source = Path(__file__).with_name("generate_practical_probabilistic_trial.py")
    if manifest["generator_sha256"] != hashlib.sha256(source.read_bytes()).hexdigest():
        raise ValueError("generator source differs from capture")
    integer(manifest["seed"])
    if type(manifest["noiseless_control"]) is not bool or manifest["delivery"] not in ("jittered", "ordered"):
        raise ValueError("invalid development variant")
    expected_hashes = {"inputs.json": canonical_hash(inputs), "references.json": canonical_hash(references),
                       "auxiliary-references.json": canonical_hash(auxiliary)}
    if manifest["artifact_sha256"] != expected_hashes:
        raise ValueError("artifact checksum mismatch")
    fields(inputs, "schema trial epoch frame profile_id trial_start_us duration_us query_period_us mounts gravity_mps2 context_noise_model events queries_us")
    if inputs["schema"] != SCHEMA or inputs["trial"] != manifest["trial"] or type(inputs["epoch"]) is not int or inputs["epoch"] != 1:
        raise ValueError("wrong input identity/schema")
    if type(inputs["trial"]) is not str or not inputs["trial"]:
        raise ValueError("nonempty trial identity required")
    if inputs["frame"] != contract["frames"]["navigation"] or inputs["profile_id"] != contract["profiles"]["software"]["id"]:
        raise ValueError("unknown input frame/profile")
    if inputs["duration_us"] != contract["startup"]["trial_duration_us"] or inputs["query_period_us"] != contract["timing"]["query_period_us"]:
        raise ValueError("changed trial duration/cadence")
    for name in ("duration_us", "query_period_us"):
        integer(inputs[name])
    fields(inputs["mounts"], "imu_origin_m camera_origin_m sonar_origin_m camera_x_body camera_y_body beam_body")
    for value in inputs["mounts"].values():
        finite_vector(value, 3)
    noise = inputs["context_noise_model"]
    fields(noise, "order white_loading white_covariance persistent_sd range_white_sd_m range_persistent_sd_m flow_integral_white_sd_rad")
    if noise["order"] != ["roll", "pitch", "yaw", "gyro_x", "gyro_y", "gyro_z", "specific_force_x", "specific_force_y", "specific_force_z"]:
        raise ValueError("unknown joint context order")
    if type(noise["white_loading"]) is not list or len(noise["white_loading"]) != 9 or type(noise["white_covariance"]) is not list or len(noise["white_covariance"]) != 9:
        raise ValueError("context covariance dimension")
    for row in noise["white_loading"]:
        finite_vector(row, 10)
    for row in noise["white_covariance"]:
        finite_vector(row, 9)
    for i in range(9):
        for j in range(9):
            expected = sum(noise["white_loading"][i][k]*noise["white_loading"][j][k] for k in range(10))
            if expected != noise["white_covariance"][i][j]:
                raise ValueError("context loading/covariance mismatch")
    finite_vector(noise["persistent_sd"], 9)
    if any(x <= 0 for x in noise["persistent_sd"]):
        raise ValueError("invalid persistent covariance prior")
    for name in ("range_white_sd_m", "range_persistent_sd_m", "flow_integral_white_sd_rad"):
        finite_vector([noise[name]], 1)
        if noise[name] <= 0:
            raise ValueError("invalid nominal sensor noise")
    finite_vector([inputs["gravity_mps2"]], 1)
    if not 9. < inputs["gravity_mps2"] < 10.:
        raise ValueError("invalid gravity")
    start = integer(inputs["trial_start_us"])
    if start == 0:
        raise ValueError("zero start")
    end = start+inputs["duration_us"]
    queries = list(range(start, end+1, inputs["query_period_us"]))
    if inputs["queries_us"] != queries or manifest["query_count"] != len(queries):
        raise ValueError("incomplete query schedule")
    if (manifest["start_us"], manifest["duration_us"], manifest["query_period_us"]) != (start, inputs["duration_us"], inputs["query_period_us"]):
        raise ValueError("manifest schedule mismatch")
    if type(references) is not list or len(references) != len(queries) or type(auxiliary) is not list or len(auxiliary) != len(queries):
        raise ValueError("reference schedule incomplete")
    selected = []
    last_path = -1.
    for q, ref, aux in zip(queries, references, auxiliary):
        if type(ref) is not dict or set(ref) != REFERENCE_FIELDS:
            raise ValueError("reference fields mismatch")
        if (ref["trial"], ref["epoch"], ref["query_us"]) != (inputs["trial"], 1, q):
            raise ValueError("reference identity/order mismatch")
        if (ref["scenario"], ref["regime"], ref["trial_start_us"]) != (manifest["scenario"], manifest["regime"], start):
            raise ValueError("reference scenario/start mismatch")
        if ref["scenario"] not in contract["scenarios"] or ref["regime"] not in contract["regimes"]:
            raise ValueError("unknown scenario/regime")
        if ref["frame"] != inputs["frame"] or ref["profile_id"] != inputs["profile_id"]:
            raise ValueError("reference profile/frame mismatch")
        finite_vector([ref["height_m"]], 1)
        finite_vector(ref["velocity_xy_mps"], 2)
        env = contract["envelope"]
        if not env["min_chassis_height_m"] <= ref["height_m"] <= env["max_chassis_height_m"] or math.hypot(*ref["velocity_xy_mps"]) > env["max_planar_speed_mps"]:
            raise ValueError("reference outside envelope")
        if type(ref["coverage_query"]) is not bool:
            raise ValueError("coverage selector type")
        if ref["coverage_query"]:
            selected.append(q)
        fields(aux, "trial epoch query_us tilt_rp_rad position_xy_m path_length_m")
        if (aux["trial"], aux["epoch"], aux["query_us"]) != (inputs["trial"], 1, q):
            raise ValueError("auxiliary reference identity mismatch")
        finite_vector(aux["tilt_rp_rad"], 2)
        finite_vector(aux["position_xy_m"], 2)
        finite_vector([aux["path_length_m"]], 1)
        if aux["path_length_m"] < last_path:
            raise ValueError("path length reversed")
        last_path = aux["path_length_m"]
    if selected != [manifest["coverage_query_us"]] or not start+contract["startup"]["allowance_us"] <= selected[0] <= end:
        raise ValueError("coverage query missing/changed/outside post-startup")
    events = inputs["events"]
    if type(events) is not list:
        raise ValueError("event list required")
    counts = Counter()
    acquired = {kind: set() for kind in ("imu", "range", "flow")}
    delivered_order = []
    periods = {"imu": contract["timing"]["imu_period_us"], "range": contract["timing"]["range_period_us"],
               "flow": contract["timing"]["flow_exposure_us"]}
    sequences = set()
    for event in events:
        fields(event, "kind sequence epoch acquired_start_us acquired_end_us delivered_us values")
        kind = event["kind"]
        if kind not in periods or type(event["epoch"]) is not int or event["epoch"] != 1:
            raise ValueError("unknown event kind/epoch")
        for name in ("sequence", "acquired_start_us", "acquired_end_us", "delivered_us"):
            integer(event[name])
        a, b, d = event["acquired_start_us"], event["acquired_end_us"], event["delivered_us"]
        first = start+periods[kind] if kind == "flow" else start
        if not first <= b <= end or (b-start) % periods[kind] or not 0 <= d-b <= contract["timing"]["max_nominal_delivery_delay_us"]:
            raise ValueError("event acquisition/delivery outside contract")
        if a != (b-periods[kind] if kind == "flow" else b):
            raise ValueError("wrong integration/point operator")
        seq = (b-start)//periods[kind]+(0 if kind == "flow" else 1)
        if event["sequence"] != seq or (kind, seq) in sequences or b in acquired[kind]:
            raise ValueError("duplicate/wrong event identity")
        finite_vector(event["values"], {"imu": 9, "range": 1, "flow": 2}[kind])
        acquired[kind].add(b)
        sequences.add((kind, seq))
        counts[kind] += 1
        delivered_order.append((d, b, kind, seq))
    if delivered_order != sorted(delivered_order):
        raise ValueError("events not ordered by delivery")
    for kind, period in periods.items():
        if acquired[kind] != set(range(start+(period if kind == "flow" else 0), end+1, period)):
            raise ValueError("missing scheduled sensor event")
    if dict(counts) != manifest["event_counts"]:
        raise ValueError("event count mismatch")
    # These scorer-only diagnostics now feed the frozen-exposure comparison.
    # They must have a complete, unique schedule too; malformed truth cannot
    # silently remove difficult exposure rows from the diagnostic denominator.
    exposure_truth = manifest["private_flow_diagnostics"]
    if type(exposure_truth) is not list or len(exposure_truth) != counts["flow"]:
        raise ValueError("private exposure reference schedule incomplete")
    for expected_end, item in zip(range(start+periods["flow"], end+1, periods["flow"]), exposure_truth):
        fields(item, "end_us quadrature_difference_rad exposure_mean_velocity_xy_mps")
        if integer(item["end_us"]) != expected_end:
            raise ValueError("private exposure reference identity/order")
        finite_vector([item["quadrature_difference_rad"]], 1)
        finite_vector(item["exposure_mean_velocity_xy_mps"], 2)
        if not 0 <= item["quadrature_difference_rad"] <= 1e-9 or math.hypot(*item["exposure_mean_velocity_xy_mps"]) > contract["envelope"]["max_planar_speed_mps"]:
            raise ValueError("private exposure reference outside declared screen/envelope")
    return {"scope": "development_bundle_validation_not_qualification", "queries": len(queries),
            "events": len(events), "events_after_final_query": sum(e["delivered_us"] > end for e in events),
            "independent_trajectories": 1, "control_authority": False}


def causal_messages(inputs):
    """Only already-delivered records reach a future stdin-only candidate."""
    header = {k: v for k, v in inputs.items() if k not in ("events", "queries_us")}
    yield {"type": "configure", "profile": header}
    index = 0
    for q in inputs["queries_us"]:
        while index < len(inputs["events"]) and inputs["events"][index]["delivered_us"] <= q:
            yield {"type": "event", "event": inputs["events"][index]}
            index += 1
        yield {"type": "query", "query_us": q}
    # Future/unarrived samples are intentionally not emitted after final query.
    yield {"type": "stop"}


def load_bundle(directory, contract):
    values = [read_json(Path(directory)/p) for p in ("inputs.json", "references.json", "auxiliary-references.json", "manifest.json")]
    check_bundle(*values, contract)
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle-dir", type=Path, required=True)
    parser.add_argument("--contract", type=Path, default=Path(__file__).resolve().parents[2]/CONTRACT)
    parser.add_argument("--estimates", type=Path)
    args = parser.parse_args()
    try:
        contract = read_json(args.contract)
        inputs, refs, aux, manifest = load_bundle(args.bundle_dir, contract)
        result = check_bundle(inputs, refs, aux, manifest, contract)
        if args.estimates:
            result["height_velocity_score"] = score(refs, read_json(args.estimates), contract)
        print(json.dumps(result, indent=2, allow_nan=False))
    except (ValueError, OSError, KeyError, TypeError) as error:
        parser.exit(2, f"trial rejected: {error}\n")


if __name__ == "__main__":
    main()
