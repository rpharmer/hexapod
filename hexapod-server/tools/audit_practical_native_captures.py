#!/usr/bin/env python3
"""Offline, checksum-bound inventory. No sensor access or calibration fitting."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import statistics

PREMISES = ("capture_integrity", "mounting", "acquisition_timing", "exposure_registration",
            "attitude_error_model", "gyro_accel_error_model", "temporal_error_model", "relative_heading_registration",
            "range_datum_bias", "flow_units_scale", "motion_reference", "continuous_session_model")
MAX_CAPTURE = 32 * 1024 * 1024
FORMATS = {"imu": "hexapod_imu_acquisition", "flow_msp_v2": "hexapod_mtf02p_acquisition", "sonar": "hexapod_hcsr04_acquisition"}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def unique(pairs):
    out = {}
    for key, value in pairs:
        require(key not in out, "duplicate JSON field")
        out[key] = value
    return out


def finite_float(text):
    value = float(text)
    require(math.isfinite(value), "non-finite number")
    return value


def decode(data):
    def invalid(_):
        raise ValueError("non-finite JSON constant")
    return json.loads(data, object_pairs_hook=unique, parse_float=finite_float, parse_constant=invalid)


def read_bounded(path, limit):
    with path.open("rb") as source:
        data = source.read(limit + 1)
    require(len(data) <= limit, "file exceeds size bound")
    return data


def uint(value):
    require(type(value) is int and 0 <= value < 2**64, "invalid uint64")
    return value


def summary(values):
    return {"count": len(values), "mean": statistics.fmean(values), "population_stddev": statistics.pstdev(values),
            "min": min(values), "max": max(values)} if values else None


def wire_valid(row, role):
    raw = row.get("wire_hex")
    require(type(raw) is str and len(raw) <= 4096 and re.fullmatch("(?:[0-9a-f]{2})+", raw), "missing/invalid raw wire")
    wire = bytes.fromhex(raw)
    if role == "imu":
        require(len(wire) >= 5 and wire[:2] == b"\x7e\x23" and wire[2] == len(wire)
                and sum(wire[:-1]) % 256 == wire[-1], "IMU wire checksum/length")
        require(row.get("kind") == f"0x{wire[3]:02x}" and row.get("invalid_reason") is None, "IMU channel mismatch")
    else:
        require(row.get("protocol") == "msp-v2" and len(wire) >= 9 and wire[:3] == b"$X<"
                and int.from_bytes(wire[6:8], "little") + 9 == len(wire), "MSP wire header/length")
        crc = 0
        for value in wire[3:-1]:
            crc ^= value
            for _ in range(8):
                crc = ((crc << 1) ^ (0xd5 if crc & 128 else 0)) & 255
        require(crc == wire[-1], "MSP checksum")
        command = int.from_bytes(wire[4:6], "little")
        require((row.get("kind"), command) in (("flow", 0x1f02), ("range", 0x1f01)), "MSP kind mismatch")
        if row["kind"] == "flow":
            require(len(wire) == 18 and row.get("flow_quality") == wire[8]
                    and type(row.get("motion_x_raw")) is int and type(row.get("motion_y_raw")) is int
                    and row["motion_x_raw"] == int.from_bytes(wire[9:13], "little", signed=True)
                    and row["motion_y_raw"] == int.from_bytes(wire[13:17], "little", signed=True), "MSP decoded flow mismatch")
        else:
            require(len(wire) == 14 and row.get("range_quality") == wire[8]
                    and type(row.get("distance_mm")) is int and row["distance_mm"] == int.from_bytes(wire[9:13], "little"), "MSP decoded range mismatch")


def scan(data, record):
    role = record["role"]
    samples = {}; values = {}; sequences = {}; epochs = set(); streams = set(); frames = set(); receipts = [];channel_receipts = {}
    flow_motion = 0; flow_quality = []; wire_count = 0; kernel_pulses = 0
    for line in data.splitlines():
        require(len(line) <= 65536, "record exceeds line bound")
        row = decode(line)
        require(type(row) is dict and type(row.get("schema_version")) is int and row.get("schema_version") == 1
                and row.get("format") == FORMATS[role], "capture schema/format")
        require(row.get("qualified_for_control", False) is False, "capture claims control authority")
        if row.get("record") != "sample":
            continue
        receipt = uint(row.get("receipt_monotonic_ns")); epoch = uint(row.get("epoch"))
        require(receipt > 0 and epoch > 0 and (not receipts or receipt >= receipts[-1]), "sample clock/epoch reversal")
        receipts.append(receipt); epochs.add(epoch); frames.add(row.get("frame"))
        stream = row.get("stream_id")
        require(type(stream) is str and re.fullmatch("[0-9a-f]{32}", stream) and int(stream, 16), "invalid stream ID")
        streams.add(stream)
        kind = row.get("kind", "range"); key = (stream, epoch, kind)
        sequence = uint(row.get("frame_sequence" if role == "imu" else "sample_sequence"))
        require(sequence > sequences.get(key, 0), "duplicate/regressed channel sequence")
        sequences[key] = sequence;samples[kind] = samples.get(kind, 0) + 1
        channel_receipts.setdefault(kind, []).append(receipt)
        if role != "sonar":
            wire_valid(row, role);wire_count += 1
        if role == "imu":
            require(type(row.get("values")) is dict, "missing decoded IMU values")
            for name, value in row["values"].items():
                require(type(value) in (int, float) and math.isfinite(value), "non-finite IMU value")
                if name.startswith(("gyro_", "accel_")):
                    values.setdefault(name, []).append(value)
        elif role == "flow_msp_v2":
            require(row.get("velocity_candidate_sensor_mps") is None, "MSP raw flow promoted to calibrated velocity")
            if kind == "flow":
                quality = uint(row.get("flow_quality"));require(quality <= 255, "invalid flow quality")
                flow_quality.append(quality);flow_motion += row.get("motion_x_raw", 0) != 0 or row.get("motion_y_raw", 0) != 0
            else:
                values.setdefault("uncalibrated_distance_mm", []).append(uint(row.get("distance_mm")))
        else:
            rise, fall, pulse = (uint(row.get(k)) for k in ("rise_monotonic_ns", "fall_monotonic_ns", "pulse_ns"))
            speed, distance = row.get("sound_speed_mps"), row.get("beam_distance_m")
            require(row.get("edge_clock") == "kernel_clock_monotonic" and row.get("timing_qualified") is False
                    and 0 < rise < fall <= receipt and pulse == fall-rise, "sonar edge/pulse mismatch")
            require(type(speed) in (int, float) and type(distance) in (int, float) and speed > 0
                    and math.isfinite(speed) and math.isfinite(distance) and abs(distance - pulse*speed/2e9) < 1e-12, "sonar conversion mismatch")
            values.setdefault("uncalibrated_beam_distance_m", []).append(distance);kernel_pulses += 1
    require(receipts and len(streams) == 1, "empty or mixed source capture")
    return {"role": role, "path": record["path"], "sha256": record["sha256"], "bytes": len(data),
            "sample_count": len(receipts), "samples_by_channel": samples, "stream_ids": sorted(streams), "epochs": sorted(epochs),
            "receipt_span_s": (receipts[-1]-receipts[0])/1e9, "frames": sorted(frames), "wire_checks": wire_count,
            "kernel_pulses_checked": kernel_pulses, "flow_nonzero_samples": flow_motion, "flow_quality": summary(flow_quality),
            "receipt_cadence_by_channel_not_acquisition_timing": {kind: {
                "observed_hz": (len(times)-1)*1e9/(times[-1]-times[0]) if len(times)>1 and times[-1]>times[0] else None,
                "max_gap_ms": max((b-a)/1e6 for a, b in zip(times, times[1:])) if len(times)>1 else None}
                for kind, times in channel_receipts.items()},
            "descriptive_statistics_not_error_covariance": {name: summary(v) for name, v in values.items()},
            "acquisition_timing": "kernel_edges_unqualified" if role == "sonar" else "host_chunk_receipt_only",
            "dynamic_truth_available": False, "native_qualified": False}


def audit(data, root):
    require(type(data) is bytes and len(data) <= 1024*1024, "inventory bytes/size")
    inventory_hash = hashlib.sha256(data).hexdigest()
    document = decode(data)
    require(type(document) is dict and set(document) == {"schema_version", "format", "records"}, "inventory keys")
    require(type(document["schema_version"]) is int and document["schema_version"] == 1
            and document["format"] == "practical_native_capture_inventory", "inventory format/version")
    require(type(document["records"]) is list and 0 < len(document["records"]) <= 16, "inventory count")
    root = root.resolve();seen = set();reports = []
    for record in document["records"]:
        require(type(record) is dict and set(record) == {"role", "path", "sha256"} and record["role"] in FORMATS, "record keys/role")
        text = record["path"];require(type(text) is str and "\\" not in text and not Path(text).is_absolute() and ".." not in Path(text).parts, "unsafe capture path")
        path = (root / text).resolve();require(path.is_relative_to(root) and path not in seen, "duplicate/outside capture")
        seen.add(path);require(type(record["sha256"]) is str and re.fullmatch("[0-9a-f]{64}", record["sha256"]), "invalid checksum")
        data = read_bounded(path, MAX_CAPTURE);require(hashlib.sha256(data).hexdigest() == record["sha256"], "capture checksum mismatch")
        reports.append(scan(data, record))
    premises = {p: {"state": "unknown", "artifact_sha256": "0"*64} for p in PREMISES}
    premises["capture_integrity"] = {"state": "supported", "artifact_sha256": inventory_hash}
    return {"schema_version": 1, "format": "practical_native_capture_audit", "inventory_file_sha256": inventory_hash,
            "captures": reports, "premises": premises,
            "blocked_premises": [p for p in PREMISES if p != "capture_integrity"],
            "finding": "file/wire integrity supported; no common acquisition clock, mounted error law or independent dynamic truth established",
            "cross_capture_chronological_join_performed": False, "stationary_scatter_used_as_dynamic_covariance": False,
            "calibration_fitted_or_applied": False, "native_estimator_admitted": False,
            "native_qualified": False, "uncertainty_qualified": False, "control_authority": False, "physical_access": False}


def main():
    p = argparse.ArgumentParser(description=__doc__);p.add_argument("inventory", type=Path)
    p.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[2]);p.add_argument("--output", type=Path)
    args = p.parse_args()
    try:
        result = audit(read_bounded(args.inventory, 1024*1024), args.root)
        text = json.dumps(result, indent=2, allow_nan=False) + "\n"
        if args.output:
            with args.output.open("x") as out:
                out.write(text)
        print(text, end="");return 0
    except (ValueError, TypeError, KeyError, OSError, RecursionError) as error:
        print(json.dumps({"audit_valid": False, "error": str(error), "native_qualified": False, "control_authority": False}));return 1


if __name__ == "__main__":
    raise SystemExit(main())
