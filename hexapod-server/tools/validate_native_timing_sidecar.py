#!/usr/bin/env python3
"""Read-only timing metadata validation; never qualifies sensor timing."""
import argparse
import hashlib
import json
from pathlib import Path
import re

MAX_BYTES = 1024 * 1024
MAX_RECORDS = 4096
MAX_U64 = 2**64 - 1
BASES = {"unknown", "host_chunk_receipt", "acquisition_bounds_unqualified", "synthetic_exact"}
ROLES = {"flow", "sonar", "imu_raw", "imu_quaternion", "vertical_prior"}


def require(value, reason):
    if not value:
        raise ValueError(reason)


def exact_keys(obj, keys):
    require(type(obj) is dict and set(obj) == set(keys), "missing or unknown fields")


def uint(value):
    require(type(value) is int and 0 <= value <= MAX_U64, "invalid unsigned integer")
    return value


def identifier(value):
    require(type(value) is str and re.fullmatch("[0-9a-f]{32}", value) and int(value, 16), "invalid clock/source identifier")


def pairs(items):
    obj = {}
    for key, value in items:
        require(key not in obj, "duplicate JSON field")
        obj[key] = value
    return obj


def invalid_constant(_):
    raise ValueError("non-finite JSON constant")


def validate(document):
    exact_keys(document, ("schema_version", "format", "capture_sha256", "captured_provenance", "profile", "records", "qualified_for_control", "timing_qualified"))
    require(type(document["schema_version"]) is int and document["schema_version"] == 1, "unsupported schema")
    require(document["format"] == "hexapod_native_timing_sidecar", "invalid format")
    require(type(document["capture_sha256"]) is str and re.fullmatch("[0-9a-f]{64}", document["capture_sha256"]), "invalid capture hash")
    require(document["qualified_for_control"] is False and document["timing_qualified"] is False, "metadata cannot grant qualification")
    require(document["captured_provenance"] in ("physical_unqualified", "synthetic_fixture"), "invalid provenance")
    profile = document["profile"]
    require(profile in ("receipt_only", "synthetic_exact", "bounded_acquisition_unqualified"), "invalid profile")
    require(profile != "synthetic_exact" or document["captured_provenance"] == "synthetic_fixture", "physical capture cannot become synthetic timing")
    records = document["records"]
    require(type(records) is list and 0 < len(records) <= MAX_RECORDS, "invalid record count")
    identities = set()
    for record in records:
        exact_keys(record, ("version", "clock_domain", "source_stream", "source_sequence", "channel_role", "basis", "earliest_end_us", "latest_end_us", "integration_us"))
        require(type(record["version"]) is int and record["version"] == 1, "unsupported evidence version")
        identifier(record["clock_domain"])
        identifier(record["source_stream"])
        require(uint(record["source_sequence"]) > 0, "zero source sequence")
        require(record["channel_role"] in ROLES and record["basis"] in BASES, "invalid role or time basis")
        key = (record["source_stream"], record["channel_role"], record["source_sequence"])
        require(key not in identities, "duplicate source/channel identity")
        identities.add(key)
        early, late, exposure = (uint(record[k]) for k in ("earliest_end_us", "latest_end_us", "integration_us"))
        require(exposure <= 40000, "exposure exceeds model bound")
        basis = record["basis"]
        if basis == "unknown":
            require(early == late == exposure == 0, "unknown timing must remain unknown")
        else:
            require(0 < early <= late and early > exposure, "invalid time interval")
        if basis in ("synthetic_exact", "host_chunk_receipt"):
            require(early == late, "exact/receipt time cannot be an interval")
        if basis == "host_chunk_receipt":
            require(exposure == 0, "receipt time does not provide integration duration")
        if profile == "receipt_only":
            require(basis in ("unknown", "host_chunk_receipt"), "receipt profile claims acquisition timing")
        elif profile == "bounded_acquisition_unqualified":
            require(basis != "synthetic_exact", "bounded profile cannot claim exact timing")
        else:
            require(basis in ("unknown", "synthetic_exact"), "synthetic profile has incompatible timing")
    return {"metadata_valid": True, "records": len(records), "timing_qualified": False, "qualified_for_control": False}


def read(path):
    path = Path(path)
    require(path.is_file() and path.stat().st_size <= MAX_BYTES, "metadata file missing or too large")
    # Bounded read even if the file grows after stat().
    with path.open("rb") as source:
        data = source.read(MAX_BYTES + 1)
    require(len(data) <= MAX_BYTES, "metadata file grew beyond bound")
    return json.loads(data.decode("utf-8"), object_pairs_hook=pairs, parse_constant=invalid_constant)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("metadata", type=Path)
    parser.add_argument("--capture", type=Path, help="Optionally match SHA256 of complete original capture bytes")
    args = parser.parse_args()
    try:
        document = read(args.metadata)
        result = validate(document)
        result["capture_hash_checked"] = False
        if args.capture:
            require(args.capture.is_file() and args.capture.stat().st_size <= 32 * 1024 * 1024, "capture file missing or too large")
            with args.capture.open("rb") as source:
                data = source.read(32 * 1024 * 1024 + 1)
            require(len(data) <= 32 * 1024 * 1024, "capture grew beyond bound")
            require(hashlib.sha256(data).hexdigest() == document["capture_sha256"], "capture hash mismatch")
            result["capture_hash_checked"] = True
        print(json.dumps(result, sort_keys=True))
        return 0
    except (OSError, ValueError, TypeError, RecursionError) as error:
        print(json.dumps({"metadata_valid": False, "error": str(error), "timing_qualified": False, "qualified_for_control": False}, sort_keys=True))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
