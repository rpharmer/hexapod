#!/usr/bin/env python3
"""Strict offline scorer for independent-generator DEVELOPMENT, never admission."""
import argparse
import hashlib
import json
import math
import os
import re

from audit_native_vertical_readiness import regular_bytes, unique_pairs

HEADER = {"type", "schema_version", "scope", "seed", "regime", "cycles", "simultaneous", "qualification_trials", "control_authority"}
QUERY = {"type", "sequence", "time_us", "height", "height_truth", "height_time_us", "vertical", "vertical_truth", "vertical_status", "flow_query", "flow", "flow_truth", "flow_sequence", "flow_actual_end_us", "flow_exposure_us", "flow_status", "oldest_fast_us", "oldest_range_us", "vertical_time_us", "vertical_raw_us", "vertical_attitude_us", "vertical_range_us", "proof_counts", "replay_boundaries", "processing_ns"}
COMPLETE = {"type", "queries", "events", "qualification_trials", "control_authority"}


def integer(x, lo=0, hi=2**64-1):
    if type(x) is not int or not lo <= x <= hi:
        raise ValueError("invalid bounded integer")
    return x


def vector(x, size):
    if not isinstance(x, list) or len(x) != size or any(type(v) not in (int, float) or not math.isfinite(v) for v in x):
        raise ValueError("invalid finite vector")
    return x


def interval(x):
    vector(x, 2)
    if x[0] > x[1]:
        raise ValueError("reversed interval")
    return x


def error(x, truth):
    interval(x)
    return max(abs(x[0]-truth), abs(x[1]-truth))


def distribution(values):
    if not values:
        return {"rms": None, "p95": None, "maximum": None}
    result = {"rms": math.hypot(*values)/math.sqrt(len(values)), "p95": sorted(values)[math.ceil(.95*len(values))-1], "maximum": max(values)}
    if any(not math.isfinite(x) for x in result.values()):
        raise ValueError("scoring arithmetic overflow")
    return result


def _score_queries(records, query_offset_us=None):
    if len(records) < 3 or any(not isinstance(r, dict) for r in records):
        raise ValueError("complete records required")
    header, complete = records[0], records[-1]
    if set(header) != HEADER or set(complete) != COMPLETE or header["type"] != "header" or complete["type"] != "complete":
        raise ValueError("exact versioned header/completion required")
    if header["schema_version"] != 1 or type(header["schema_version"]) is not int or header["scope"] != "independent_generator_development" or type(header["simultaneous"]) is not bool:
        raise ValueError("invalid development scope")
    for r in (header, complete):
        if type(r["qualification_trials"]) is not int or r["qualification_trials"] != 0 or r["control_authority"] is not False:
            raise ValueError("development cannot grant qualification/authority")
    integer(header["seed"], 1); integer(header["regime"], 0, 3)
    cycles = integer(header["cycles"], 1, 600)
    if len(records) != cycles+2 or integer(complete["queries"]) != cycles or integer(complete["events"]) != 3*cycles+cycles//2+cycles//10+1:
        raise ValueError("incomplete query/event denominators")
    ready = {"height": 0, "vertical": 0, "flow": 0}
    outside = dict.fromkeys(ready, 0)
    errors = {"height_observation": [], "current_height": [], "planar_velocity": []}
    statuses = {}; costs = []; widths = [0., 0., 0., 0., 0.]
    for seq, r in enumerate(records[1:-1], 1):
        if set(r) != QUERY or r["type"] != "query" or integer(r["sequence"], 1) != seq:
            raise ValueError("exact chronological query sequence required")
        now = integer(r["time_us"], 1)
        offset = (0 if header["simultaneous"] else 5000) if query_offset_us is None else query_offset_us
        if now != 990000+seq*10000+offset or integer(r["vertical_time_us"]) != now or r["flow_query"] is not (seq % 2 == 0):
            raise ValueError("wrong analysis/query times")
        status = integer(r["vertical_status"], 0, 14); integer(r["flow_status"], 0, 7)
        statuses[str(status)] = statuses.get(str(status), 0)+1
        costs.append(integer(r["processing_ns"]))
        for t in ("oldest_fast_us", "oldest_range_us", "vertical_raw_us", "vertical_attitude_us", "vertical_range_us"):
            integer(r[t], 0, now)
        if not isinstance(r["proof_counts"], list) or len(r["proof_counts"]) != 2:
            raise ValueError("invalid proof counts")
        for count in r["proof_counts"]:
            integer(count, 0, 32)
        integer(r["replay_boundaries"], 0, 64)
        if r["height"] is None:
            if r["height_truth"] is not None or r["height_time_us"] is not None:
                raise ValueError("unavailable height has stray truth/timing")
        else:
            bounds = interval(r["height"]); truth = interval(r["height_truth"])
            times = r["height_time_us"]
            if not isinstance(times, list) or len(times) != 2 or integer(times[0], 1, now) > integer(times[1], 1, now) or now-times[0] > 150000:
                raise ValueError("stale or malformed height time")
            ready["height"] += 1
            outside["height"] += not (bounds[0] <= truth[0] <= truth[1] <= bounds[1])
            errors["height_observation"].append(max(abs(a-b) for a in bounds for b in truth))
            widths[0] = max(widths[0], bounds[1]-bounds[0])
        truth = vector(r["vertical_truth"], 2)
        if r["vertical"] is not None:
            if not isinstance(r["vertical"], list) or len(r["vertical"]) != 2 or status != 0:
                raise ValueError("invalid available vertical state")
            for k, bounds in enumerate(r["vertical"]):
                interval(bounds); widths[k+1] = max(widths[k+1], bounds[1]-bounds[0])
            if any(not r[t] or now-r[t] > age for t, age in (("vertical_raw_us", 50000), ("vertical_attitude_us", 50000), ("vertical_range_us", 150000))):
                raise ValueError("falsely fresh vertical state")
            ready["vertical"] += 1
            outside["vertical"] += not all(bounds[0] <= t <= bounds[1] for bounds, t in zip(r["vertical"], truth))
            errors["current_height"].append(error(r["vertical"][0], truth[0]))
        elif status == 0:
            raise ValueError("missing vertical state labelled ready")
        flow_aux = ("flow_truth", "flow_sequence", "flow_actual_end_us", "flow_exposure_us")
        if r["flow"] is None:
            if any(r[k] is not None for k in flow_aux):
                raise ValueError("unavailable flow has stray evidence")
            if r["flow_query"] and r["flow_status"] == 0:
                raise ValueError("missing flow labelled ready")
        else:
            if seq % 2 or integer(r["flow_sequence"], 1) != seq or r["flow_status"] != 0:
                raise ValueError("wrong flow query/identity/status")
            if not isinstance(r["flow"], list) or len(r["flow"]) != 2:
                raise ValueError("wrong flow dimension")
            mean = vector(r["flow_truth"], 2); span = r["flow_exposure_us"]
            if not isinstance(span, list) or len(span) != 2:
                raise ValueError("invalid exposure")
            start, end = integer(span[0], 1, now), integer(span[1], 1, now)
            acquired = integer(r["flow_actual_end_us"], 20000, now)
            if not start <= acquired-20000 <= acquired <= end or now-start > 50000 or any(not r[t] or now-r[t] > age for t, age in (("oldest_fast_us", 50000), ("oldest_range_us", 150000))):
                raise ValueError("false exposure/current evidence")
            ready["flow"] += 1
            outside["flow"] += not all(interval(bounds)[0] <= t <= bounds[1] for bounds, t in zip(r["flow"], mean))
            errors["planar_velocity"].append(math.hypot(*(error(bounds, t) for bounds, t in zip(r["flow"], mean))))
            for k, bounds in enumerate(r["flow"]):
                widths[k+3] = max(widths[k+3], bounds[1]-bounds[0])
    if any(not math.isfinite(x) for x in widths):
        raise ValueError("scoring width arithmetic overflow")
    metrics = {k: distribution(v) for k, v in errors.items()}
    enough = lambda key, rms, p95: metrics[key]["rms"] is not None and metrics[key]["rms"] <= rms and metrics[key]["p95"] <= p95
    gates = {"containment": not any(outside.values()), "availability": ready["height"]/cycles >= .95 and ready["vertical"]/cycles >= .95 and ready["flow"]/max(1, cycles//2) >= .95,
             "height_usefulness": enough("current_height", .01, .02), "planar_usefulness": enough("planar_velocity", .03, .06), "processing_p99": sorted(costs)[math.ceil(.99*cycles)-1] <= 50000000}
    sufficient = {key: {"n": len(values), "sum_squared": math.fsum(x*x for x in values), "above_p95_gate": sum(x > (.06 if key == "planar_velocity" else .02) for x in values)} for key, values in errors.items()}
    if any(not math.isfinite(s["sum_squared"]) for s in sufficient.values()):
        raise ValueError("scoring sufficient-statistic overflow")
    return {"schema_version": 1, "scope": "independent_generator_development_score", "seed": header["seed"], "regime": header["regime"], "cycles": cycles,"sufficient_statistics": sufficient,
            "simultaneous": header["simultaneous"], "ready": ready, "truth_outside": outside, "errors_upper_bound": metrics, "maximum_full_width": widths,
            "vertical_status_counts": statuses, "processing_p99_ns": sorted(costs)[math.ceil(.99*cycles)-1], "gates": gates,
            "development_pass": all(gates.values()), "qualification_trials": 0, "conditional_software_set_qualified": False,
            "native_qualified": False, "uncertainty_qualified": False, "control_authority": False}


TRACE_HEADER = HEADER | {"expanded", "query_offset_us", "output_frame", "profile_revision", "source_epoch", "clock_domain", "streams", "models"}
INPUT = {"type", "arrival_us", "original_host_us", "role", "sequence", "clock_domain", "stream", "earliest_us", "latest_us", "actual_end_us", "integration_us", "quality", "values"}


def identifier(value, size):
    if not isinstance(value, str) or not re.fullmatch("[0-9a-f]{%d}" % size, value) or not any(c != "0" for c in value):
        raise ValueError("invalid nonzero source/model identity")


def score(records):
    if not records or not isinstance(records[0], dict) or records[0].get("schema_version") != 2:
        return _score_queries(records)
    h = records[0]
    if set(h) != TRACE_HEADER or type(h["schema_version"]) is not int or type(h["expanded"]) is not bool or type(h["simultaneous"]) is not bool or h["output_frame"] != "reviewed_local_gravity_aligned":
        raise ValueError("exact trace-v2 frame/profile header required")
    if h["profile_revision"] != (8 if h["expanded"] else 7) or type(h["profile_revision"]) is not int or h["source_epoch"] != 3 or type(h["source_epoch"]) is not int:
        raise ValueError("unexpected versioned source epoch/profile")
    identifier(h["clock_domain"], 32)
    if not isinstance(h["streams"], list) or len(h["streams"]) != 4 or len(set(h["streams"])) != 4 or not isinstance(h["models"], list) or len(h["models"]) != 4:
        raise ValueError("complete source/model identities required")
    for identity in h["streams"]:
        identifier(identity, 32)
    for identity in h["models"]:
        identifier(identity, 64)
    expected_offset = 0 if h["simultaneous"] else (9000 if h["expanded"] else 5000)
    if integer(h["query_offset_us"], 0, 9000) != expected_offset:
        raise ValueError("incorrect trace query schedule")
    cycles = integer(h["cycles"], 1, 600)
    by_key = {}; queries = []; previous_time = 0
    for r in records[1:-1]:
        if not isinstance(r, dict):
            raise ValueError("trace record must be object")
        if r.get("type") == "input":
            if set(r) != INPUT:
                raise ValueError("exact input trace fields required")
            role, sequence = integer(r["role"], 0, 3), integer(r["sequence"], 1, cycles)
            now = integer(r["arrival_us"], 1)
            end = 990000+sequence*10000
            limit = 0 if h["simultaneous"] else (8000 if h["expanded"] else 2000)
            if now != integer(r["original_host_us"]) or not end <= now <= end+limit or now < previous_time or (role, sequence) in by_key:
                raise ValueError("arrival, duplicate ID or host-time mismatch")
            if r["clock_domain"] != h["clock_domain"] or r["stream"] != h["streams"][role]:
                raise ValueError("input source/clock mismatch")
            if integer(r["earliest_us"]) != end-2000 or integer(r["latest_us"]) != end or not end-2000 <= integer(r["actual_end_us"]) <= end:
                raise ValueError("changed acquisition bounds")
            if integer(r["integration_us"]) != (20000 if role == 3 else 0) or integer(r["quality"], 0, 255) != (100 if role == 3 else 0):
                raise ValueError("wrong original duration/quality")
            vector(r["values"], (1, 6, 4, 2)[role])
            if (role == 0 and sequence != 1 and sequence % 10) or (role == 3 and sequence % 2):
                raise ValueError("unexpected acquisition cadence")
            by_key[(role, sequence)] = r
            previous_time = now
        elif r.get("type") == "query":
            if set(r) != QUERY | {"source_keys"} or not isinstance(r["source_keys"], dict) or set(r["source_keys"]) != {"height", "vertical", "flow"}:
                raise ValueError("complete per-output source references required")
            now = integer(r["time_us"], 1)
            if now < previous_time:
                raise ValueError("query precedes input arrival")
            previous_time = now
            refs = {}
            for name, roles in (("height", (0, 2)), ("vertical", (1, 2, 0)), ("flow", (0, 1, 2, 3))):
                keys = r["source_keys"][name]
                if r[name] is None:
                    if keys is not None:
                        raise ValueError("unavailable output has evidence references")
                    continue
                if not isinstance(keys, list) or len(keys) != len(roles):
                    raise ValueError("wrong source reference dimensions")
                try:
                    refs[name] = [by_key[(role, integer(seq, 1, cycles))] for role, seq in zip(roles, keys)]
                except KeyError as failure:
                    raise ValueError("output refers to missing/not-yet-arrived input") from failure
            if "height" in refs:
                source, attitude = refs["height"]
                if r["height_time_us"] != [source["earliest_us"], source["latest_us"]] or max(abs(attitude["earliest_us"]-source["latest_us"]), abs(attitude["latest_us"]-source["earliest_us"])) > 50000:
                    raise ValueError("height input timing was relabelled")
            if "vertical" in refs and [x["earliest_us"] for x in refs["vertical"]] != [r["vertical_raw_us"], r["vertical_attitude_us"], r["vertical_range_us"]]:
                raise ValueError("vertical evidence timing was relabelled")
            if "flow" in refs:
                range_source, raw, attitude, flow = refs["flow"]
                exposure = [flow["earliest_us"]-flow["integration_us"], flow["latest_us"]]
                if r["flow_sequence"] != flow["sequence"] or r["flow_actual_end_us"] != flow["actual_end_us"] or r["flow_exposure_us"] != exposure or r["oldest_range_us"] != range_source["earliest_us"] or r["oldest_fast_us"] != min(raw["earliest_us"], attitude["earliest_us"], exposure[0]):
                    raise ValueError("flow identity/exposure/source age was relabelled")
            queries.append({key: r[key] for key in QUERY})
        else:
            raise ValueError("unexpected trace record")
    if len(by_key) != 2*cycles+cycles//2+cycles//10+1:
        raise ValueError("missing original sensor records")
    legacy_header = {k: h[k] for k in HEADER}; legacy_header["schema_version"] = 1
    result = _score_queries([legacy_header, *queries, records[-1]], expected_offset)
    result.update({"schema_version": 2, "expanded": h["expanded"], "input_trace_verified": True, "input_count": len(by_key), "output_frame": h["output_frame"]})
    return result


def score_evaluation(records, expected_seed, expected_regime):
    """One trial's metrics, NOT admission; only a sealed campaign can admit."""
    if not records or not isinstance(records[0], dict) or not isinstance(records[-1], dict):
        raise ValueError("complete frozen trial required")
    head, tail = records[0], records[-1]
    if head.get("schema_version") != 2 or head.get("scope") != "independent_generator_evaluation" or head.get("expanded") is not True or head.get("simultaneous") is not False or head.get("seed") != expected_seed or head.get("regime") != expected_regime or head.get("cycles") != 600:
        raise ValueError("frozen evaluation identity/scope mismatch")
    if any(type(r.get("qualification_trials")) is not int or r["qualification_trials"] != 1 for r in (head, tail)):
        raise ValueError("explicit one-trajectory evaluation required")
    normalized = [dict(head), *records[1:-1], dict(tail)]
    normalized[0]["scope"] = "independent_generator_development"
    normalized[0]["qualification_trials"] = normalized[-1]["qualification_trials"] = 0
    result = score(normalized)
    result.update({"scope": "independent_generator_evaluation_score", "qualification_trials": 1})
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input")
    parser.add_argument("--report")
    args = parser.parse_args()
    data = regular_bytes(args.input, 8_388_608)
    result = score([json.loads(line, object_pairs_hook=unique_pairs) for line in data.decode("utf8").splitlines()])
    result["input_sha256"] = hashlib.sha256(data).hexdigest()
    output = json.dumps(result, allow_nan=False, indent=2)+"\n"
    if args.report:
        fd = os.open(args.report, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_CLOEXEC, 0o600)
        with os.fdopen(fd, "w") as stream:
            stream.write(output)
    print(output, end="")


if __name__ == "__main__":
    main()
