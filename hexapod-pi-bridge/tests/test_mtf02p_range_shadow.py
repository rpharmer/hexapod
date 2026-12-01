"""Software-only range correction; no physical sensor or actuator access."""
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from mtf02p_range_calibration import (analyze_shadow, check_context, load_profile,
                                     shadow, strict_json, validate_profile, verify_evidence)
from test_mtf02p_capture_analysis import frame
from test_mtf02p_msp import frame as msp_frame
from mtf02p import Acquisition
from mtf02p_msp import Acquisition as MspAcquisition
import struct

REPO = Path(__file__).resolve().parents[2]
PROFILE = REPO / "docs/testing-baselines/hardware/mtf-range-shadow-profile-2026-10-11.json"


class RangeShadowTests(unittest.TestCase):
    def setUp(self):
        self.profile, self.digest = load_profile(PROFILE)
        self.context = [self.profile[key] for key in
                        ("sensor_label", "mount_id", "firmware_version")]
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.capture = Path(self.temporary.name) / "capture.jsonl"

    def record(self, distance=100):
        acquisition = Acquisition("/dev/ttyAMA0")
        acquisition.connect(1, 1)
        return acquisition.ingest(frame(100, distance), 20_000_000, 2)[0]

    def save(self, records):
        self.capture.write_text("\n".join(json.dumps(row) for row in records) + "\n")

    def test_raw_and_flow_unchanged(self):
        record = self.record(100)
        original = copy.deepcopy(record)
        result = shadow(record, self.profile)
        self.assertEqual(result["corrected_beam_distance_mm"], 135)
        self.assertEqual(result["engineering_band_mm"], [115, 155])
        self.assertFalse(result["qualified_for_control"])
        self.assertFalse(result["identity_verified"])
        self.assertEqual(record, original)
        self.assertIsNotNone(record["velocity_candidate_sensor_mps"])

    def test_below_flow_floor_does_not_create_velocity(self):
        record = self.record(67)
        self.assertIsNone(record["velocity_candidate_sensor_mps"])
        self.assertEqual(shadow(record, self.profile)["corrected_beam_distance_mm"], 102)
        self.assertIsNone(record["velocity_candidate_sensor_mps"])

    def test_domain_edges_and_no_extrapolation(self):
        for value in (63, 151):
            self.assertEqual(shadow(self.record(value), self.profile)
                             ["corrected_beam_distance_mm"], value + 35)
        for value in (0, 19, 62, 152, 6001, 16383):
            with self.subTest(distance=value):
                self.assertIsNone(shadow(self.record(value), self.profile)
                                  ["corrected_beam_distance_mm"])
        negative = dict(self.record(100), distance_mm=-1)
        self.assertIsNone(shadow(negative, self.profile)["corrected_beam_distance_mm"])

    def test_invalid_time_nonrange_and_unknown_status_never_qualified(self):
        record = self.record()
        for changed in (dict(record, record="invalid_sample", invalid_reason="duplicate_time"),
                        dict(record, record="status", state="stale"),
                        dict(record, invalid_reason="duplicate_time"),
                        dict(record, sensor_unwrapped_ms=None),
                        dict(record, range_plausible=False)):
            self.assertIsNone(shadow(changed, self.profile)["corrected_beam_distance_mm"])
        result = shadow(dict(record, distance_status=250), self.profile)
        self.assertFalse(result["status_semantics_qualified"])
        self.assertFalse(result["qualified_for_control"])

    def test_msp_range_not_flow_or_fabricated_velocity(self):
        acquisition = MspAcquisition("/dev/ttyAMA0")
        acquisition.connect(1, 1)
        records = acquisition.ingest(
            msp_frame(0x1F01, struct.pack("<Bi", 255, 100)) +
            msp_frame(0x1F02, struct.pack("<Bii", 90, 25, -25)), 20_000_000, 2)
        self.assertEqual(shadow(records[0], self.profile)["corrected_beam_distance_mm"], 135)
        self.assertIsNone(shadow(records[1], self.profile)["corrected_beam_distance_mm"])
        self.assertIsNone(records[0]["velocity_candidate_sensor_mps"])

    def test_strict_profile_validation(self):
        mutations = [dict(self.profile, qualified_for_control=True),
                     dict(self.profile, schema_version=True),
                     dict(self.profile, offset_mm=101), dict(self.profile, offset_mm=True),
                     dict(self.profile, offset_mm=float("nan")),
                     dict(self.profile, raw_domain_mm=[151, 63]),
                     dict(self.profile, raw_domain_mm=[True, 151]),
                     dict(self.profile, engineering_allowance_mm=0),
                     dict(self.profile, scale=1.07), dict(self.profile, evidence=[]),
                     dict(self.profile, state="production")]
        missing = dict(self.profile)
        del missing["device"]
        mutations.append(missing)
        for profile in mutations:
            with self.subTest(profile=profile), self.assertRaises(ValueError):
                validate_profile(profile)

    def test_json_duplicates_and_overflow_rejected(self):
        for text in ('{"offset_mm":35,"offset_mm":36}', '{"offset_mm":NaN}',
                     '{"offset_mm":1e999}'):
            with self.subTest(text=text), self.assertRaises(ValueError):
                strict_json(text)

    def test_binding_mismatch_and_falsely_qualified_input(self):
        for index in range(3):
            context = self.context.copy()
            context[index] = "changed"
            with self.assertRaises(ValueError):
                check_context(self.profile, *context)
        for mutation in (dict(self.record(), device="/dev/serial0"),
                         dict(self.record(), qualified_for_control=True),
                         dict(self.record(), frame="body"),
                         dict(self.record(), schema_version=True)):
            with self.assertRaises(ValueError):
                shadow(mutation, self.profile)

    def test_evidence_hash_verified_and_path_escape_rejected(self):
        verify_evidence(self.profile, REPO)
        for evidence in ({"path": self.profile["evidence"][0]["path"], "sha256": "0" * 64},
                         {"path": "../outside.json", "sha256": "0" * 64}):
            with self.assertRaises(ValueError):
                verify_evidence(dict(self.profile, evidence=[evidence]), REPO)

    def test_offline_report_raw_bytes_and_timestamps_preserved(self):
        acquisition = Acquisition("/dev/ttyAMA0")
        ns = 1791746229356097852
        records = [acquisition.record("startup", 0, ns), acquisition.connect(1, ns + 1)]
        records.extend(acquisition.ingest(frame(100, 67), 20_000_000, ns + 2))
        records.extend(acquisition.ingest(frame(120, 151), 40_000_000, ns + 3))
        records.extend(acquisition.ingest(frame(140, 152), 60_000_000, ns + 4))
        self.save(records)
        original = self.capture.read_bytes()
        result = analyze_shadow(self.capture, PROFILE, *self.context)
        self.assertEqual(result["corrected_samples"], 2)
        self.assertEqual(result["corrected_beam_range_mm"], {"min": 102, "median": 144, "max": 186})
        self.assertEqual(result["capture_sha256"], hashlib.sha256(original).hexdigest())
        self.assertEqual(result["profile_sha256"], self.digest)
        self.assertFalse(result["flow_velocity_recomputed"])
        self.assertEqual(self.capture.read_bytes(), original)
        self.assertIn(str(ns).encode(), original)

    def test_capture_order_error_and_nonfinite_are_not_corrected(self):
        acquisition = Acquisition("/dev/ttyAMA0")
        first = acquisition.record("startup", 0, 0)
        self.save([first, first])
        with self.assertRaises(ValueError):
            analyze_shadow(self.capture, PROFILE, *self.context)
        record = self.record()
        record["extra"] = float("inf")
        self.save([record])
        with self.assertRaises(ValueError):
            analyze_shadow(self.capture, PROFILE, *self.context)

    def test_cli_requires_profile_and_context(self):
        script = Path(__file__).parents[1] / "tools/analyze_mtf02p_range_shadow.py"
        result = subprocess.run([sys.executable, str(script), str(self.capture)],
                                text=True, capture_output=True, timeout=5)
        self.assertEqual(result.returncode, 2)
        self.assertEqual(result.stdout, "")

    @unittest.skipUnless(sys.platform.startswith("linux"), "Linux special-file guard")
    def test_device_paths_rejected_without_reading(self):
        with self.assertRaises(ValueError):
            analyze_shadow("/dev/null", PROFILE, *self.context)


if __name__ == "__main__":
    unittest.main()
