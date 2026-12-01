"""Explicit experimental beam-range correction, never a control observation.

No serial, network, actuator, flow-scaling or estimator interface exists here.
The context is an operator-supplied association, NOT a verified sensor identity.
"""
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import stat
import statistics

from analyze_mtf02p_capture import analyze, _unique_pairs, _reject_nonfinite


PROFILE_FIELDS = {
    "schema_version", "format", "profile_id", "state", "qualified_for_control",
    "sensor_label", "mount_id", "firmware_version", "device", "model",
    "offset_mm", "raw_domain_mm", "engineering_allowance_mm", "evidence",
    "limitations",
}


def _finite_tree(value):
    if isinstance(value, float) and not math.isfinite(value):
        raise ValueError("non-finite number")
    if isinstance(value, dict):
        for child in value.values():
            _finite_tree(child)
    elif isinstance(value, list):
        for child in value:
            _finite_tree(child)


def strict_json(text):
    value = json.loads(text, object_pairs_hook=_unique_pairs,
                       parse_constant=_reject_nonfinite)
    _finite_tree(value)  # Also reject finite-looking literals such as 1e999.
    return value


def _read_regular(path, limit):
    path = Path(path)
    if not stat.S_ISREG(path.stat().st_mode):
        raise ValueError("only existing regular files are accepted; no devices or pipes")
    with path.open("rb") as source:
        if not stat.S_ISREG(os.fstat(source.fileno()).st_mode):
            raise ValueError("input is no longer a regular file")
        raw = source.read(limit + 1)
    if len(raw) > limit:
        raise ValueError("input exceeds offline analysis size limit")
    return raw


def validate_profile(profile):
    if not isinstance(profile, dict) or set(profile) != PROFILE_FIELDS:
        raise ValueError("missing or unknown profile fields")
    _finite_tree(profile)
    if type(profile["schema_version"]) is not int or profile["schema_version"] != 1 or \
            profile["format"] != "hexapod_mtf02p_range_calibration" or \
            profile["state"] != "experimental_shadow_only" or \
            profile["qualified_for_control"] is not False or \
            profile["model"] != "offset_only_unit_gain":
        raise ValueError("unsupported or falsely qualified profile")
    for field in ("profile_id", "sensor_label", "mount_id", "firmware_version", "device"):
        if not isinstance(profile[field], str) or not profile[field].strip():
            raise ValueError(f"invalid {field}")
    for field, low, high in (("offset_mm", -100, 100),
                             ("engineering_allowance_mm", 1, 100)):
        value = profile[field]
        if type(value) not in (int, float) or not low <= value <= high:
            raise ValueError(f"invalid {field}")
    domain = profile["raw_domain_mm"]
    if not isinstance(domain, list) or len(domain) != 2 or \
            any(type(value) is not int for value in domain) or \
            not 20 <= domain[0] < domain[1] <= 6000 or \
            domain[0] + profile["offset_mm"] < 20 or \
            domain[1] + profile["offset_mm"] > 6000:
        raise ValueError("invalid raw/corrected range domain")
    evidence = profile["evidence"]
    if not isinstance(evidence, list) or not evidence:
        raise ValueError("missing provenance")
    seen = set()
    for item in evidence:
        if not isinstance(item, dict) or set(item) != {"path", "sha256"} or \
                not isinstance(item["path"], str) or not item["path"] or \
                item["path"] in seen:
            raise ValueError("invalid or duplicate evidence")
        digest = item["sha256"]
        if not isinstance(digest, str) or len(digest) != 64 or \
                any(char not in "0123456789abcdef" for char in digest):
            raise ValueError("invalid evidence checksum")
        seen.add(item["path"])
    if not isinstance(profile["limitations"], list) or not profile["limitations"] or \
            any(not isinstance(item, str) or not item for item in profile["limitations"]):
        raise ValueError("missing calibration limitations")
    return profile


def load_profile(path):
    raw = _read_regular(path, 65536)
    return validate_profile(strict_json(raw.decode("utf-8"))), hashlib.sha256(raw).hexdigest()


def verify_evidence(profile, root):
    root = Path(root).resolve()
    for item in profile["evidence"]:
        relative = Path(item["path"])
        if relative.is_absolute() or ".." in relative.parts:
            raise ValueError("evidence path must stay inside the repository")
        path = (root / relative).resolve()
        if root not in path.parents:
            raise ValueError("evidence path escapes the repository")
        raw = _read_regular(path, 16 * 1024 * 1024)
        if hashlib.sha256(raw).hexdigest() != item["sha256"]:
            raise ValueError("evidence checksum mismatch")


def check_context(profile, sensor_label, mount_id, firmware_version):
    for field, supplied in (("sensor_label", sensor_label), ("mount_id", mount_id),
                            ("firmware_version", firmware_version)):
        if profile[field] != supplied:
            raise ValueError(f"profile context mismatch: {field}")


def shadow(record, profile):
    """Return an additional diagnostic field; never mutate the raw record."""
    validate_profile(profile)
    if not isinstance(record, dict):
        raise ValueError("input is not an acquisition object")
    _finite_tree(record)
    if type(record.get("schema_version")) is not int or record["schema_version"] != 1 or \
            record.get("format") != "hexapod_mtf02p_acquisition" or \
            record.get("qualified_for_control") is not False or \
            record.get("frame") != "sensor_unmapped" or \
            record.get("protocol") not in ("micolink", "msp-v2"):
        raise ValueError("unsupported or falsely qualified input")
    if record.get("device") != profile["device"]:
        raise ValueError("profile device mismatch")
    result = {"profile_id": profile["profile_id"], "qualified_for_control": False,
              "identity_verified": False, "status_semantics_qualified": False,
              "raw_distance_mm": record.get("distance_mm"),
              "corrected_beam_distance_mm": None, "reason": "not_a_range_sample"}
    is_range = record.get("protocol") == "micolink" or record.get("kind") == "range"
    if record.get("record") != "sample" or not is_range:
        return result
    if record.get("invalid_reason") is not None or \
            (record["protocol"] == "micolink" and
             (type(record.get("sensor_unwrapped_ms")) is not int or
              record["sensor_unwrapped_ms"] < 0)):
        result["reason"] = "invalid_sample_time"
        return result
    value = record.get("distance_mm")
    if type(value) is not int or not 20 <= value <= 6000 or \
            record.get("range_plausible") is not True:
        result["reason"] = "raw_range_unavailable_or_implausible"
    elif not profile["raw_domain_mm"][0] <= value <= profile["raw_domain_mm"][1]:
        result["reason"] = "outside_observed_domain_no_extrapolation"
    else:
        corrected = value + profile["offset_mm"]
        allowance = profile["engineering_allowance_mm"]
        result.update(corrected_beam_distance_mm=corrected,
                      engineering_band_mm=[corrected - allowance, corrected + allowance],
                      reason="experimental_offset_applied_diagnostic_only")
    return result


def _stats(values):
    return ({"min": min(values), "median": statistics.median(values), "max": max(values)}
            if values else None)


def analyze_shadow(capture, profile_path, sensor_label, mount_id, firmware_version,
                   evidence_root=None):
    """Validate the entire acquisition before producing an offline correction report."""
    profile, digest = load_profile(profile_path)
    check_context(profile, sensor_label, mount_id, firmware_version)
    verify_evidence(profile, evidence_root or Path(__file__).resolve().parents[2])
    raw = _read_regular(capture, 256 * 1024 * 1024)
    # Existing analyser checks chronology, protocol, epochs and sensor time.
    # Recheck the bytes after it runs so a replaced file cannot bypass that check.
    acquisition = analyze(capture)
    if _read_regular(capture, 256 * 1024 * 1024) != raw:
        raise ValueError("capture changed during validation")
    reasons = Counter()
    corrected = []
    raw_selected = []
    epochs = {}
    for line in raw.decode("utf-8").splitlines():
        item = strict_json(line)
        result = shadow(item, profile)
        reasons[result["reason"]] += 1
        if result["corrected_beam_distance_mm"] is not None:
            corrected.append(result["corrected_beam_distance_mm"])
            raw_selected.append(item["distance_mm"])
            epochs.setdefault(item["epoch"], []).append(result["corrected_beam_distance_mm"])
    return {"schema_version": 1, "format": "hexapod_mtf02p_range_shadow_report",
            "qualified_for_control": False, "raw_capture_modified": False,
            "profile_sha256": digest, "capture_sha256": hashlib.sha256(raw).hexdigest(),
            "context_source": "operator_supplied_not_sensor_verified",
            "profile": profile, "acquisition": acquisition,
            "reason_counts": dict(reasons), "corrected_samples": len(corrected),
            "raw_selected_range_mm": _stats(raw_selected),
            "corrected_beam_range_mm": _stats(corrected),
            "epochs": [{"epoch": epoch, "corrected_beam_range_mm": _stats(values)}
                       for epoch, values in sorted(epochs.items())],
            "engineering_allowance_is_statistical_uncertainty": False,
            "flow_velocity_recomputed": False,
            "decision": "shadow_only_requires_independent_physical_validation"}
