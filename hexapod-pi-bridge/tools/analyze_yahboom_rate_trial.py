#!/usr/bin/env python3
"""Read-only validation of a completed native rate trial and its raw capture.

Recomputes receipt statistics; never opens serial/network or confirms a setting.
SHA256 detects accidental corruption, not authenticity of a capture.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import stat
import struct

from yahboom_imu import encode_report_rate, encode_algorithm, VERSION_QUERY

KINDS = (4, 0x16, 0x26, 0x32)
LENGTHS = (23, 21, 17, 21)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def integer(value):
    return type(value) is int and value >= 0


def read_regular_bytes(path, limit):
    # Linux O_PATH references the inode without activating a TTY/device driver.
    # Keep that reference until reading via procfs: a pathname replacement
    # cannot turn an already-validated regular file into a device open.
    if not hasattr(os, "O_PATH"):
        raise OSError("offline native audit requires Linux O_PATH/procfs")
    fd = os.open(path, os.O_PATH | os.O_NOFOLLOW | os.O_CLOEXEC)
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode):
            raise OSError("offline input is not a regular file")
        require(0 < info.st_size <= limit, "not a bounded regular file")
        with open(f"/proc/self/fd/{fd}", "rb") as source:
            data = source.read(limit + 1)
    finally:
        os.close(fd)
    require(len(data) <= limit, "file exceeds bounded read")
    return data


def read_jsonl(path, limit):
    data = read_regular_bytes(path, limit)
    require(data.endswith(b"\n"), "incomplete JSONL")

    def pairs(items):
        result = {}
        for key, value in items:
            require(key not in result, "duplicate JSON key")
            result[key] = value
        return result

    def number(text):
        value = float(text)
        require(math.isfinite(value), "non-finite JSON")
        return value

    def constant(_):
        raise ValueError("non-finite JSON")

    lines = data.splitlines(keepends=True)
    require(len(lines) <= 100002 and all(len(line) <= 16384 for line in lines), "record bound exceeded")
    records = [json.loads(line, object_pairs_hook=pairs, parse_float=number, parse_constant=constant) for line in lines]
    require(all(type(record) is dict for record in records), "JSON records must be objects")
    return data, lines, records


def raw_capture(path):
    data, lines, records = read_jsonl(path, 32 * 1024 * 1024)
    require(len(records) >= 2, "capture incomplete")
    header, end = records[0], records[-1]
    require(set(header) == {"schema_version", "format", "sensor", "protocol", "source_stream", "clock_domain",
                            "start_monotonic_us", "recorded", "time_basis", "qualified_for_control"}, "capture header keys")
    require(type(header["schema_version"]) is int and header["schema_version"] == 1 and header["format"] == "hexapod_sensor_capture" and
            header["sensor"] == header["protocol"] == "yahboom" and type(header["recorded"]) is bool and
            header["time_basis"] == "host_chunk_receipt_not_acquisition" and header["qualified_for_control"] is False,
            "capture identity/schema mismatch")
    for key in ("source_stream", "clock_domain"):
        require(type(header[key]) is str and re.fullmatch(r"[0-9a-f]{32}", header[key]) and int(header[key], 16), "capture identity invalid")
    require(integer(header["start_monotonic_us"]) and header["start_monotonic_us"] > 0, "invalid capture origin")
    require(set(end) == {"record", "sequence", "elapsed_us", "status", "sha256", "byte_count", "chunk_count", "qualified_for_control"}, "capture footer keys")
    digest = hashlib.sha256(b"".join(lines[:-1])).hexdigest()
    require(end["record"] == "end" and end["status"] == "complete" and end["sha256"] == digest and
            end["qualified_for_control"] is False, "capture checksum/status mismatch")
    chunks = []
    previous = total = 0
    for sequence, chunk in enumerate(records[1:-1], 1):
        require(set(chunk) == {"record", "sequence", "elapsed_us", "hex"}, "capture chunk keys")
        require(chunk["record"] == "chunk" and type(chunk["sequence"]) is int and chunk["sequence"] == sequence and
                integer(chunk["elapsed_us"]) and previous <= chunk["elapsed_us"] <= 3600000000 and
                type(chunk["hex"]) is str and re.fullmatch(r"(?:[0-9a-f]{2}){1,4096}", chunk["hex"]), "capture chunk invalid")
        body = bytes.fromhex(chunk["hex"])
        chunks.append((chunk["elapsed_us"], body))
        total += len(body)
        previous = chunk["elapsed_us"]
    require(all(integer(end[k]) for k in ("elapsed_us", "byte_count", "chunk_count", "sequence")) and
            previous <= end["elapsed_us"] <= 3600000000 and end["byte_count"] == total and
            end["sequence"] == len(chunks) + 1 and end["chunk_count"] == len(chunks), "capture footer counts/time")
    return header, end, chunks, hashlib.sha256(data).hexdigest()


def statistics(chunks, start, end, required=4):
    """Independent frame scanner, including multiple frames sharing one receipt."""
    require(integer(start) and integer(end) and start < end, "invalid statistics window")
    buffer = bytearray()
    times, invalid = [[] for _ in KINDS], [0] * 4
    bad = unknown = 0
    for receipt, data in chunks:
        if not start <= receipt <= end:
            continue
        buffer.extend(data)
        while buffer:
            if buffer[0] != 0x7e or len(buffer) > 1 and buffer[1] != 0x23:
                del buffer[0]
                continue
            if len(buffer) < 4:
                break
            length, kind = buffer[2:4]
            channel = KINDS.index(kind) if kind in KINDS else None
            if length < 5 or length > 23 or channel is not None and length != LENGTHS[channel]:
                bad += 1
                del buffer[0]
                continue
            if len(buffer) < length:
                break
            wire = buffer[:length]
            if sum(wire[:-1]) & 255 != wire[-1]:
                bad += 1
                del buffer[0]
                continue
            if channel is None:
                unknown += 1
            else:
                times[channel].append(receipt)
                if channel:
                    values = struct.unpack("<" + "f" * ((length - 5) // 4), wire[4:-1])
                    valid = all(math.isfinite(v) for v in values)
                    if channel == 1:
                        valid = valid and .25 <= sum(v * v for v in values) <= 2.25
                    invalid[channel] += not valid
            del buffer[:length]

    def percentile(values, p):
        return sorted(values)[math.ceil(p * len(values)) - 1] if values else 0

    channels = []
    ready = bad == 0
    for channel, stamps in enumerate(times):
        groups = list(dict.fromkeys(stamps))
        gaps = [b - a for a, b in zip(groups, groups[1:])]
        intervals = [b - a for a, b in zip(stamps, stamps[1:])]
        if channel < required:
            ready = ready and len(stamps) >= 3 and not invalid[channel] and stamps[0] != stamps[-1] and end - stamps[-1] <= 200000
        channels.append({"kind": KINDS[channel], "frames": len(stamps), "invalid_frames": invalid[channel],
                         "receipt_groups": len(groups), "same_receipt_frames": len(stamps) - len(groups),
                         "window_rate_hz": len(stamps) * 1e6 / (end - start),
                         "span_rate_hz": (len(stamps) - 1) * 1e6 / (stamps[-1] - stamps[0]) if len(groups) > 1 else None,
                         "first_receipt_us": stamps[0] if stamps else None,
                         "last_receipt_us": stamps[-1] if stamps else None,
                         "max_silence_us": max([stamps[0] - start, end - stamps[-1]] + gaps) if stamps else end - start,
                         "interval_p50_us": percentile(intervals, .5), "interval_p95_us": percentile(intervals, .95),
                         "interval_p99_us": percentile(intervals, .99), "group_gap_max_us": max(gaps, default=0)})
    return {"start_us": start, "end_us": end, "bad_frames": bad, "unknown_frames": unknown,
            "partial_bytes": len(buffer), "channels": channels, "valid_baseline": bool(ready)}


def equivalent(expected, actual):
    if type(expected) is dict:
        return type(actual) is dict and expected.keys() == actual.keys() and all(equivalent(v, actual[k]) for k, v in expected.items())
    if type(expected) is list:
        return type(actual) is list and len(expected) == len(actual) and all(equivalent(a, b) for a, b in zip(expected, actual))
    if type(expected) is float:
        return type(actual) in (int, float) and math.isclose(expected, actual, rel_tol=1e-10, abs_tol=1e-9)
    return type(expected) is type(actual) and expected == actual


def firmware_replies(chunks, sent_at):
    """Host-received replies only, not proof of causal/nonce-authenticated reply."""
    buffer, receipts = bytearray(), []
    count, conflict, version = 0, False, None
    for receipt, data in chunks:
        for byte in data:
            buffer.append(byte)
            receipts.append(receipt)
            while buffer:
                if buffer[0] != 0x7e or len(buffer) > 1 and buffer[1] != 0x23:
                    del buffer[0], receipts[0]
                    continue
                if len(buffer) < 4:
                    break
                length = buffer[2]
                if length < 5 or length > 23:
                    del buffer[0], receipts[0]
                    continue
                if len(buffer) < length:
                    break
                if sum(buffer[:length - 1]) & 255 != buffer[length - 1]:
                    del buffer[0], receipts[0]
                    continue
                if length == 8 and buffer[3] == 1 and receipts[0] > sent_at:
                    candidate = list(buffer[4:7])
                    conflict = conflict or (version is not None and version != candidate)
                    version = candidate if version is None else version
                    count += 1
                del buffer[:length], receipts[:length]
    return {"record": "firmware_reply", "count": count, "conflicting": conflict,
            "version": None if conflict else version, "evidence": "post_transmit_host_receipt_only"}


def _analyze(report_path, capture_path, configuration=False):
    report_data, _, events = read_jsonl(report_path, 128 * 1024)
    require(len(events) in (6, 7, 8), "only complete trials can be analyzed")
    request, end = events[0], events[-1]
    common_keys = {"schema_version", "format", "command_hex", "baseline_ms", "settle_ms", "after_ms",
                   "simulated", "time_basis", "acknowledgement_available", "readback_available", "qualified_for_control", "record", "status"}
    setting_keys = {"operation", "requested_value", "module_requirement", "module_requirement_confirmed", "heading_impact_reviewed", "reply_kind", "required_channels"} if configuration else {"requested_hz"}
    require(set(request) == common_keys | setting_keys, "trial header keys")
    expected_format = "hexapod_yahboom_configuration_trial" if configuration else "hexapod_yahboom_rate_trial"
    require(type(request["schema_version"]) is int and request["schema_version"] == 1 and request["format"] == expected_format and
            request["record"] == "request" and request["status"] == "not_transmitted" and
            request["time_basis"] == "host_chunk_receipt_not_acquisition" and type(request["simulated"]) is bool and
            all(request[k] is False for k in ("acknowledgement_available", "readback_available", "qualified_for_control")), "trial header invalid")
    operation = request["operation"] if configuration else "report_rate_hz"
    requested = request["requested_value"] if configuration else request["requested_hz"]
    require(operation in ("report_rate_hz", "algorithm", "firmware_query"), "unknown configuration operation")
    query = operation == "firmware_query"
    require(not query or type(requested) is int and requested == 0, "query has no configurable argument")
    encoded = VERSION_QUERY if query else encode_algorithm(requested) if operation == "algorithm" else encode_report_rate(requested)
    require(request["command_hex"] == encoded.hex(), "command is not the selected allowlisted request")
    if configuration:
        algorithm = operation == "algorithm"
        require(request["module_requirement"] == ("9_or_10_axis_module" if algorithm else "reviewed_yahboom_CH340") and
                request["module_requirement_confirmed"] is algorithm and request["heading_impact_reviewed"] is algorithm,
                "module/heading assertions invalid")
        require((type(request["reply_kind"]) is int and request["reply_kind"] == 1) if query else request["reply_kind"] is None,
                "unexpected reply kind")
        require(equivalent([4, 22, 38], request["required_channels"]), "required IMU channels changed")
    for key in ("baseline_ms", "after_ms", "settle_ms"):
        require(integer(request[key]) and (0 if key == "settle_ms" else 100) <= request[key] <= (10000 if key == "settle_ms" else 60000), "window settings invalid")
    require(request["simulated"] or min(request["baseline_ms"], request["after_ms"]) >= 2000, "hardware windows too short")
    expected_order = ["request", "baseline", "command_intent", "command_transmitted"]
    if request["settle_ms"]:
        expected_order.append("transition")
    expected_order += ["after"] + (["firmware_reply"] if query else []) + ["end"]
    require([e.get("record") for e in events] == expected_order, "trial phase order invalid")
    header, raw_end, chunks, raw_sha = raw_capture(capture_path)
    end_keys = {"record", "status", "capture_sha256", "source_stream", "clock_domain", "start_monotonic_us", "bytes_written",
                "after_stream_healthy", "persistence_verified", "timing_qualified", "qualified_for_control"}
    if configuration:
        end_keys |= {"operation_effect_confirmed", "active_algorithm_known"}
        require(end.get("operation_effect_confirmed") is False and end.get("active_algorithm_known") is False, "invented setting/mode confirmation")
    require(set(end) == end_keys, "trial footer keys")
    require((end["status"] in ("firmware_reply_observed", "firmware_reply_missing", "firmware_reply_conflict") if query else end["status"] == "requested_unconfirmed") and
            type(end["bytes_written"]) is int and end["bytes_written"] == 7 and
            all(end[k] is False for k in ("persistence_verified", "timing_qualified", "qualified_for_control")) and
            type(end["after_stream_healthy"]) is bool, "trial footer status invalid")
    require(end["capture_sha256"] == raw_end["sha256"] and request["simulated"] == header["recorded"] and
            all(end[k] == header[k] for k in ("source_stream", "clock_domain", "start_monotonic_us")), "trial/capture binding mismatch")
    previous = 0
    phases = {}
    transmitted_at = None
    for event in events[1:-2] if query else events[1:-1]:
        kind = event["record"]
        if kind in ("command_intent", "command_transmitted"):
            keys = {"record", "elapsed_us"} | ({"bytes_written", "status"} if kind == "command_transmitted" else set())
            require(set(event) == keys and integer(event["elapsed_us"]) and previous <= event["elapsed_us"], "transmission chronology invalid")
            if kind == "command_transmitted":
                require(type(event["bytes_written"]) is int and event["bytes_written"] == 7 and
                        event["status"] == ("query_sent" if query else "requested_unconfirmed"), "transmit result invalid")
                transmitted_at = event["elapsed_us"]
            previous = event["elapsed_us"]
        else:
            require(set(event) == {"record", "statistics"}, "statistics record keys")
            recorded = event["statistics"]
            require(type(recorded) is dict and integer(recorded.get("start_us")) and integer(recorded.get("end_us")) and
                    previous <= recorded["start_us"] < recorded["end_us"], "statistics chronology invalid")
            duration = request[{"baseline": "baseline_ms", "transition": "settle_ms", "after": "after_ms"}[kind]] * 1000
            require(recorded["end_us"] - recorded["start_us"] == duration, "statistics duration mismatch")
            calculated = statistics(chunks, recorded["start_us"], recorded["end_us"], required=3 if configuration else 4)
            require(equivalent(calculated, recorded), "raw capture/statistics mismatch")
            phases[kind] = calculated
            previous = recorded["end_us"]
    require(phases["baseline"]["valid_baseline"] and previous <= raw_end["elapsed_us"] and
            end["after_stream_healthy"] == phases["after"]["valid_baseline"], "baseline/final stream mismatch")
    replies = None
    if query:
        replies = firmware_replies(chunks, transmitted_at)
        require(equivalent(replies, events[-2]), "firmware reply/raw evidence mismatch")
        expected_status = "firmware_reply_missing" if not replies["count"] else "firmware_reply_conflict" if replies["conflicting"] else "firmware_reply_observed"
        require(end["status"] == expected_status, "firmware query decision mismatch")
    result = {"schema_version": 1, "status": "validated_receipt_evidence_only",
            "simulated": request["simulated"], "trial_file_sha256": hashlib.sha256(report_data).hexdigest(),
            "capture_file_sha256": raw_sha, "phases": phases,
            "setting_confirmed": False, "persistence_verified": False, "packet_loss_measurable": False,
            "acquisition_timing_qualified": False, "qualified_for_control": False, "opens_serial_or_network": False}
    if configuration:
        result.update(operation=operation, requested_value=requested, active_algorithm_known=False)
        if query:
            result["firmware_reply"] = replies
    else:
        result["requested_hz"] = requested
    return result


def analyze(report_path, capture_path):
    return _analyze(report_path, capture_path)


def analyze_configuration(report_path, capture_path):
    return _analyze(report_path, capture_path, configuration=True)


def analyze_capture_only(capture_path):
    header, end, chunks, digest = raw_capture(capture_path)
    require(end["elapsed_us"] > 0, "empty timing span")
    return {"schema_version": 1, "status": "capture_receipt_evidence_only", "simulated": header["recorded"],
            "capture_file_sha256": digest, "statistics": statistics(chunks, 0, end["elapsed_us"]),
            "setting_confirmed": False, "persistence_verified": False, "packet_loss_measurable": False,
            "acquisition_timing_qualified": False, "qualified_for_control": False, "opens_serial_or_network": False}


def main(configuration=False):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path, nargs="?")
    parser.add_argument("capture", type=Path, nargs="?")
    parser.add_argument("--capture-only", type=Path, help="receipt cadence from an ordinary native receive-only capture")
    parser.add_argument("--report", type=Path, help="new exclusive analysis file")
    args = parser.parse_args()
    try:
        require((args.capture_only is not None and args.trial is None and args.capture is None) or
                (args.capture_only is None and args.trial is not None and args.capture is not None),
                "choose TRIAL CAPTURE or --capture-only CAPTURE")
        analysis = analyze_configuration if configuration else analyze
        result = analyze_capture_only(args.capture_only) if args.capture_only else analysis(args.trial, args.capture)
        text = json.dumps(result, indent=2, allow_nan=False) + "\n"
        if args.report:
            fd = os.open(args.report, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
            with os.fdopen(fd, "w") as out:
                out.write(text)
        print(text, end="")
    except (ValueError, OSError, KeyError, TypeError, struct.error) as error:
        parser.exit(1, str(error) + "\n")


if __name__ == "__main__":
    main()
