#!/usr/bin/env python3
"""Summarise receive-only MTF-02P JSONL; never qualify or feed robot control."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import statistics


FORMAT = "hexapod_mtf02p_acquisition"
RECORDS = {"startup", "connection", "open_failure", "raw_chunk", "sample",
           "invalid_sample", "status"}


def _unique_pairs(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key: {key}")
        result[key] = value
    return result


def _reject_nonfinite(value):
    raise ValueError(f"non-finite JSON value: {value}")


def _quantiles(values):
    if not values:
        return None
    return {"min": min(values), "median": statistics.median(values),
            "max": max(values)}


def analyze(path):
    counts = Counter()
    states = Counter()
    invalid = Counter()
    sample_epochs = {}
    msp_epochs = {}
    latest_decoder_counts = {}
    stream_id = None
    protocol = None
    last_record_sequence = 0
    last_epoch = last_receipt_ns = -1
    distance = []
    quality = []
    candidate_count = 0
    raw_bytes = 0
    lines = 0
    with Path(path).open("r", encoding="utf-8") as source:
        for lines, line in enumerate(source, 1):
            try:
                item = json.loads(line, object_pairs_hook=_unique_pairs,
                                  parse_constant=_reject_nonfinite)
            except (ValueError, json.JSONDecodeError) as error:
                raise ValueError(f"line {lines}: invalid JSON: {error}") from error
            if not isinstance(item, dict) or item.get("schema_version") != 1 or \
                    item.get("format") != FORMAT or item.get("record") not in RECORDS:
                raise ValueError(f"line {lines}: unsupported acquisition record")
            if item.get("qualified_for_control") is not False or \
                    item.get("frame") != "sensor_unmapped":
                raise ValueError(f"line {lines}: falsely qualified or mapped record")
            item_protocol = item.get("protocol")
            if item_protocol not in ("micolink", "msp-v2"):
                raise ValueError(f"line {lines}: unsupported output protocol")
            if protocol is None:
                protocol = item_protocol
            elif protocol != item_protocol:
                raise ValueError(f"line {lines}: mixed output protocols")
            current_stream = item.get("stream_id")
            if not isinstance(current_stream, str) or not current_stream:
                raise ValueError(f"line {lines}: missing stream ID")
            if stream_id is None:
                stream_id = current_stream
            if current_stream != stream_id:
                raise ValueError(f"line {lines}: mixed acquisition streams")
            sequence, epoch, receipt_ns = (item.get("record_sequence"), item.get("epoch"),
                                           item.get("receipt_monotonic_ns"))
            if any(type(value) is not int for value in (sequence, epoch, receipt_ns)) or \
                    sequence <= last_record_sequence or epoch < last_epoch or \
                    epoch < 0 or receipt_ns < last_receipt_ns or receipt_ns < 0:
                raise ValueError(f"line {lines}: sequence, epoch or host clock regressed")
            last_record_sequence, last_epoch, last_receipt_ns = sequence, epoch, receipt_ns
            kind = item["record"]
            counts[kind] += 1
            if kind == "status":
                state = item.get("state")
                if not isinstance(state, str):
                    raise ValueError(f"line {lines}: invalid status")
                states[state] += 1
                decoder_counts = item.get("counts")
                if isinstance(decoder_counts, dict):
                    latest_decoder_counts = decoder_counts
            elif kind == "raw_chunk":
                wire_hex = item.get("wire_hex")
                if not isinstance(wire_hex, str):
                    raise ValueError(f"line {lines}: missing raw bytes")
                try:
                    raw_bytes += len(bytes.fromhex(wire_hex))
                except ValueError as error:
                    raise ValueError(f"line {lines}: malformed raw hex") from error
            elif kind in ("sample", "invalid_sample"):
                sensor_time = item.get("sensor_unwrapped_ms")
                sample_seq = item.get("sample_sequence")
                if type(sample_seq) is not int or sample_seq <= 0:
                    raise ValueError(f"line {lines}: invalid sample sequence")
                if protocol == "msp-v2":
                    if kind != "sample" or sensor_time is not None or \
                            item.get("velocity_candidate_sensor_mps") is not None:
                        raise ValueError(f"line {lines}: MSP sample has fabricated time or velocity")
                    previous = msp_epochs.get(epoch)
                    if previous and sample_seq <= previous[-1][0]:
                        raise ValueError(f"line {lines}: MSP sample sequence regressed")
                    sensor_kind = item.get("kind")
                    if sensor_kind == "range":
                        value, raw_quality = item.get("distance_mm"), item.get("range_quality")
                        if type(value) is not int or not -0x80000000 <= value <= 0x7FFFFFFF or \
                                type(raw_quality) is not int or not 0 <= raw_quality <= 255:
                            raise ValueError(f"line {lines}: invalid MSP range")
                        distance.append(value)
                    elif sensor_kind == "flow":
                        raw_quality = item.get("flow_quality")
                        if type(raw_quality) is not int or not 0 <= raw_quality <= 255 or \
                                any(type(item.get(field)) is not int or not -0x80000000 <= item[field] <= 0x7FFFFFFF
                                    for field in ("motion_x_raw", "motion_y_raw")):
                            raise ValueError(f"line {lines}: invalid MSP flow")
                        quality.append(raw_quality)
                    else:
                        raise ValueError(f"line {lines}: unknown MSP sensor kind")
                    msp_epochs.setdefault(epoch, []).append((sample_seq, receipt_ns, sensor_kind))
                    continue
                if kind == "invalid_sample":
                    reason = item.get("invalid_reason")
                    if not isinstance(reason, str) or not reason:
                        raise ValueError(f"line {lines}: missing invalid reason")
                    invalid[reason] += 1
                    continue
                if type(sensor_time) is not int or sensor_time < 0 or \
                        item.get("invalid_reason") is not None:
                    raise ValueError(f"line {lines}: invalid accepted sensor time")
                distance_mm, flow_quality = item.get("distance_mm"), item.get("flow_quality")
                if type(distance_mm) is not int or not 0 <= distance_mm <= 0xFFFFFFFF or \
                        type(flow_quality) is not int or not 0 <= flow_quality <= 255:
                    raise ValueError(f"line {lines}: invalid range or quality")
                previous = sample_epochs.get(epoch)
                if previous and (sample_seq <= previous[-1][0] or sensor_time <= previous[-1][1]):
                    raise ValueError(f"line {lines}: sample sequence or sensor time regressed")
                sample_epochs.setdefault(epoch, []).append((sample_seq, sensor_time, receipt_ns))
                distance.append(distance_mm)
                quality.append(flow_quality)
                candidate = item.get("velocity_candidate_sensor_mps")
                if candidate is not None:
                    if not isinstance(candidate, list) or len(candidate) != 2 or \
                            any(type(value) not in (int, float) or not math.isfinite(value)
                                for value in candidate):
                        raise ValueError(f"line {lines}: invalid candidate velocity")
                    candidate_count += 1
    if lines == 0:
        raise ValueError("empty capture")
    epochs = []
    for epoch, samples in sorted(sample_epochs.items()):
        sensor_gaps = [b[1] - a[1] for a, b in zip(samples, samples[1:])]
        receipt_gaps_ms = [(b[2] - a[2]) / 1e6 for a, b in zip(samples, samples[1:])]
        span_ms = samples[-1][1] - samples[0][1]
        epochs.append({"epoch": epoch, "samples": len(samples),
                       "sensor_rate_hz": (len(sensor_gaps) * 1000.0 / span_ms
                                          if span_ms > 0 else None),
                       "sensor_gap_ms": _quantiles(sensor_gaps),
                       "host_receipt_gap_ms": _quantiles(receipt_gaps_ms),
                       "missing_sample_sequence_count": sum(
                           b[0] - a[0] - 1 for a, b in zip(samples, samples[1:]))})
    for epoch, samples in sorted(msp_epochs.items()):
        per_kind = {}
        for sensor_kind in ("range", "flow"):
            stamps = [sample[1] for sample in samples if sample[2] == sensor_kind]
            gaps_ms = [(b - a) / 1e6 for a, b in zip(stamps, stamps[1:])]
            span_s = (stamps[-1] - stamps[0]) / 1e9 if len(stamps) > 1 else 0
            per_kind[sensor_kind] = {"samples": len(stamps),
                                     "host_receipt_rate_hz": (len(gaps_ms) / span_s if span_s > 0 else None),
                                     "host_receipt_gap_ms": _quantiles(gaps_ms)}
        epochs.append({"epoch": epoch, "samples": len(samples),
                       "sensor_rate_hz": None, "msp_by_kind": per_kind,
                       "missing_sample_sequence_count": sum(
                           b[0] - a[0] - 1 for a, b in zip(samples, samples[1:]))})
    return {"schema_version": 1, "analysis": "mtf02p_offline_capture",
            "stream_id": stream_id, "protocol": protocol, "record_counts": dict(counts),
            "status_counts": dict(states), "invalid_sample_counts": dict(invalid),
            "latest_decoder_counts": latest_decoder_counts,
            "raw_chunk_bytes": raw_bytes, "range_mm": _quantiles(distance),
            "flow_quality": _quantiles(quality), "sensor_frame_velocity_candidates": candidate_count,
            "epochs": epochs, "qualified_for_control": False,
            "decision": "diagnostic_only_no_threshold_or_physical_qualification"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", help="existing MTF-02P acquisition JSONL")
    args = parser.parse_args()
    try:
        result = analyze(args.capture)
    except (OSError, ValueError) as error:
        parser.exit(2, f"capture rejected: {error}\n")
    print(json.dumps(result, allow_nan=False, separators=(",", ":")))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
