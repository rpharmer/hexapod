import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
TOOL = ROOT / "hexapod-server/tools/audit_practical_native_captures.py"
SPEC = importlib.util.spec_from_file_location("native_audit", TOOL)
audit = importlib.util.module_from_spec(SPEC);SPEC.loader.exec_module(audit)
CONTRACT_EXE = sys.argv.pop(1) if len(sys.argv) > 1 and not sys.argv[1].startswith("-") else None


def row():
    return {"schema_version": 1, "format": "hexapod_hcsr04_acquisition", "record": "sample", "stream_id": "01"*16,
            "epoch": 1, "sample_sequence": 1, "receipt_monotonic_ns": 1100000, "frame": "sensor_unmapped",
            "qualified_for_control": False, "edge_clock": "kernel_clock_monotonic", "timing_qualified": False,
            "rise_monotonic_ns": 1000000, "fall_monotonic_ns": 1100000, "pulse_ns": 100000,
            "beam_distance_m": .01715, "sound_speed_mps": 343}


class Audit(unittest.TestCase):
    def test_strict_json_and_capture_integrity(self):
        for text in ('{"x":1,"x":2}', '{"x":NaN}', '{"x":1e309}'):
            with self.assertRaises(ValueError):audit.decode(text)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory);path = root/"sonar.jsonl";path.write_text(json.dumps(row())+"\n")
            document = {"schema_version": 1, "format": "practical_native_capture_inventory", "records": [
                {"role": "sonar", "path": path.name, "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}]}
            original = path.read_bytes();out = audit.audit(json.dumps(document).encode(), root)
            self.assertEqual(out["captures"][0]["kernel_pulses_checked"], 1)
            self.assertFalse(out["native_qualified"])
            self.assertEqual(out["premises"]["mounting"]["state"], "unknown")
            self.assertEqual(path.read_bytes(), original)
            for field, value in (("path", "../sonar.jsonl"), ("path", "/tmp/sonar.jsonl"), ("sha256", "0"*64)):
                bad = copy.deepcopy(document);bad["records"][0][field] = value
                with self.assertRaises(ValueError):audit.audit(json.dumps(bad).encode(), root)
            bad = copy.deepcopy(document);bad["records"].append(bad["records"][0])
            with self.assertRaises(ValueError):audit.audit(json.dumps(bad).encode(), root)
            for field, value in (("pulse_ns", 1), ("qualified_for_control", True), ("epoch", True), ("beam_distance_m", .02), ("schema_version", True)):
                bad = row();bad[field] = value
                with self.assertRaises(ValueError):audit.scan(json.dumps(bad).encode(), document["records"][0])
            second = row()
            with self.assertRaises(ValueError):audit.scan((json.dumps(second)+"\n"+json.dumps(second)).encode(), document["records"][0])

    def test_selected_existing_captures_and_no_authority(self):
        manifest = ROOT/"docs/testing-baselines/hardware/practical-native-capture-inventory-2026-10-22.json"
        document = audit.decode(manifest.read_bytes());out = audit.audit(manifest.read_bytes(), ROOT)
        self.assertEqual(out["premises"]["capture_integrity"]["artifact_sha256"], hashlib.sha256(manifest.read_bytes()).hexdigest())
        self.assertEqual([c["sample_count"] for c in out["captures"]], [2992, 2890, 299])
        self.assertEqual(out["captures"][2]["kernel_pulses_checked"], 299)
        self.assertEqual(out["captures"][1]["flow_nonzero_samples"], 0)
        raw_rate = out["captures"][0]["receipt_cadence_by_channel_not_acquisition_timing"]["0x04"]["observed_hz"]
        self.assertTrue(24 < raw_rate < 26)  # four channels do not mean 100 Hz raw IMU
        self.assertEqual(len(out["blocked_premises"]), 11)
        for key in ("native_qualified", "uncertainty_qualified", "control_authority", "physical_access",
                    "calibration_fitted_or_applied", "cross_capture_chronological_join_performed"):
            self.assertIs(out[key], False)
        for rec in document["records"]:
            self.assertEqual(hashlib.sha256((ROOT/rec["path"]).read_bytes()).hexdigest(), rec["sha256"])

    def test_cpp_contract_does_not_drift(self):
        self.assertIsNotNone(CONTRACT_EXE)
        out = subprocess.run([CONTRACT_EXE, "--contract"], text=True, capture_output=True, check=True, timeout=5)
        contract = json.loads(out.stdout)
        self.assertEqual(contract["premises"], list(audit.PREMISES))
        self.assertIs(contract["native_qualified"], False)
        self.assertIs(contract["control_authority"], False)

    def test_wire_and_decoded_fields_cannot_disagree(self):
        manifest = audit.decode((ROOT/"docs/testing-baselines/hardware/practical-native-capture-inventory-2026-10-22.json").read_bytes())
        for record in manifest["records"][:2]:
            item = next(audit.decode(line) for line in (ROOT/record["path"]).read_bytes().splitlines() if audit.decode(line).get("record") == "sample")
            wire = bytearray.fromhex(item["wire_hex"]);wire[-1] ^= 1;item["wire_hex"] = wire.hex()
            with self.assertRaises(ValueError):audit.scan(json.dumps(item).encode(), record)
        record = manifest["records"][1]
        item = next(audit.decode(line) for line in (ROOT/record["path"]).read_bytes().splitlines() if audit.decode(line).get("kind") == "flow" and audit.decode(line).get("record") == "sample")
        item["motion_x_raw"] = 1
        with self.assertRaises(ValueError):audit.scan(json.dumps(item).encode(), record)


if __name__ == "__main__":unittest.main()
