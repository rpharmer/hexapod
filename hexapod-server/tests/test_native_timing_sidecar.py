"""Offline metadata controls: disposable files only, no capture or device access."""
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile

tool = Path(__file__).resolve().parents[1] / "tools/validate_native_timing_sidecar.py"
spec = importlib.util.spec_from_file_location("native_timing", tool)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
checks = 0


def check(value):
    global checks
    checks += 1
    assert value


def rejected(function):
    try:
        function()
    except (ValueError, TypeError):
        check(True)
        return
    raise AssertionError("invalid timing metadata accepted")


record = {"version": 1, "clock_domain": "01" * 16, "source_stream": "02" * 16, "source_sequence": 1,
          "channel_role": "imu_raw", "basis": "host_chunk_receipt", "earliest_end_us": 1000000,
          "latest_end_us": 1000000, "integration_us": 0}
document = {"schema_version": 1, "format": "hexapod_native_timing_sidecar", "capture_sha256": "0" * 64,
            "captured_provenance": "physical_unqualified", "profile": "receipt_only", "records": [record],
            "qualified_for_control": False, "timing_qualified": False}
check(module.validate(document)["metadata_valid"])
for field, value in (("schema_version", True), ("qualified_for_control", True), ("timing_qualified", True),
                     ("profile", "synthetic_exact"), ("records", []), ("capture_sha256", "bad")):
    changed = copy.deepcopy(document)
    changed[field] = value
    rejected(lambda: module.validate(changed))
for field, value in (("version", True), ("clock_domain", "0" * 32), ("source_sequence", -1),
                     ("source_sequence", 2**64), ("latest_end_us", 999999), ("earliest_end_us", 1.5),
                     ("integration_us", 1000), ("channel_role", "imu"), ("basis", "synthetic_exact")):
    changed = copy.deepcopy(document)
    changed["records"][0][field] = value
    rejected(lambda: module.validate(changed))
changed = copy.deepcopy(document)
changed["records"].append(copy.deepcopy(record))
rejected(lambda: module.validate(changed))
changed["records"][1]["channel_role"] = "imu_quaternion"
check(module.validate(changed)["records"] == 2)  # channel identity is not collapsed
changed = copy.deepcopy(document)
changed["records"][0]["unexpected"] = 1
rejected(lambda: module.validate(changed))
changed = copy.deepcopy(document)
changed["profile"] = "bounded_acquisition_unqualified"
changed["records"][0]["basis"] = "acquisition_bounds_unqualified"
changed["records"][0]["latest_end_us"] += 10000
check(not module.validate(changed)["timing_qualified"])
changed["records"][0]["basis"] = "unknown"
changed["records"][0]["earliest_end_us"] = changed["records"][0]["latest_end_us"] = 0
check(module.validate(changed)["metadata_valid"])

with tempfile.TemporaryDirectory() as directory:
    root = Path(directory)
    capture = root / "original.bin"
    capture.write_bytes(b"untouched synthetic native bytes\n")
    metadata = root / "timing.json"
    original = capture.read_bytes()
    valid = copy.deepcopy(document)
    valid["capture_sha256"] = hashlib.sha256(original).hexdigest()
    metadata.write_text(json.dumps(valid))
    result = subprocess.run([sys.executable, str(tool), str(metadata), "--capture", str(capture)], capture_output=True, text=True, timeout=5)
    check(result.returncode == 0 and json.loads(result.stdout)["capture_hash_checked"])
    check(capture.read_bytes() == original)
    valid["capture_sha256"] = "0" * 64
    metadata.write_text(json.dumps(valid))
    check(subprocess.run([sys.executable, str(tool), str(metadata), "--capture", str(capture)], capture_output=True, timeout=5).returncode == 1)
    metadata.write_text('{"schema_version":1,"schema_version":1}')
    rejected(lambda: module.read(metadata))
    metadata.write_text('{"x":NaN}')
    rejected(lambda: module.read(metadata))
    metadata.write_bytes(b" " * (module.MAX_BYTES + 1))
    rejected(lambda: module.read(metadata))

print(json.dumps({"role": "native_timing_sidecar_controls", "checks": checks, "timing_qualified": False, "physical_work": False}))
