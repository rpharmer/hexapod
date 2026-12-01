import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest


sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from mtf02p import Acquisition
from analyze_mtf02p_capture import analyze


def frame(sensor_ms, distance_mm=140, quality=80):
    payload = struct.pack("<IIBBBBhhBBH", sensor_ms, distance_mm, 5, 1, 0, 0,
                          100, -50, quality, 0, 0)
    prefix = bytes((0xEF, 1, 2, 0x51, sensor_ms % 256, len(payload))) + payload
    return prefix + bytes((sum(prefix) & 0xFF,))


class AnalysisTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.capture = Path(self.temporary.name) / "capture.jsonl"

    def save(self, records):
        self.capture.write_text("\n".join(json.dumps(record) for record in records) + "\n")
        return analyze(self.capture)

    def records(self):
        acquisition = Acquisition("synthetic")
        records = [acquisition.record("startup", 0, 1000)]
        records.append(acquisition.connect(10, 1010))
        records.extend(acquisition.ingest(frame(100), 20_000_000, 1020))
        records.extend(acquisition.ingest(frame(120, quality=0), 40_000_000, 1040))
        records.extend(acquisition.ingest(frame(180, distance_mm=0), 100_000_000, 1100))
        records.append(acquisition.status(300_000_000, 1300))
        return records

    def test_cadence_gaps_quality_and_range_without_pass_claim(self):
        result = self.save(self.records())
        self.assertFalse(result["qualified_for_control"])
        self.assertEqual(result["range_mm"], {"min": 0, "median": 140, "max": 140})
        self.assertEqual(result["flow_quality"], {"min": 0, "median": 80, "max": 80})
        self.assertEqual(result["sensor_frame_velocity_candidates"], 1)
        self.assertEqual(result["epochs"][0]["sensor_rate_hz"], 25)
        self.assertEqual(result["epochs"][0]["sensor_gap_ms"]["max"], 60)
        self.assertEqual(result["status_counts"], {"stale": 1})

    def test_no_decoded_micolink_is_reported_not_made_healthy(self):
        acquisition = Acquisition("synthetic")
        records = [acquisition.record("startup", 0, 0), acquisition.connect(1, 1)]
        records.append(acquisition.record("raw_chunk", 2, 2, wire_hex=b"other protocol".hex()))
        records.append(acquisition.status(300_000_000, 3))
        result = self.save(records)
        self.assertEqual(result["epochs"], [])
        self.assertIsNone(result["range_mm"])
        self.assertEqual(result["raw_chunk_bytes"], len(b"other protocol"))
        self.assertEqual(result["status_counts"], {"waiting": 1})

    def test_rejects_falsely_qualified_duplicate_keys_and_regressions(self):
        records = self.records()
        mutations = [
            [dict(records[0], qualified_for_control=True), *records[1:]],
            [*records, dict(records[-1], record_sequence=1)],
            [*records, dict(records[-1], stream_id="another", record_sequence=99)],
            [*records, dict(records[-1], receipt_monotonic_ns=1, record_sequence=99)],
            [*records[:2], dict(records[2], sensor_unwrapped_ms=-1), *records[3:]],
        ]
        for items in mutations:
            with self.subTest(items=items), self.assertRaises(ValueError):
                self.save(items)
        self.capture.write_text('{"schema_version":1,"schema_version":1}\n')
        with self.assertRaises(ValueError):
            analyze(self.capture)
        self.capture.write_text('{"range":NaN}\n')
        with self.assertRaises(ValueError):
            analyze(self.capture)


if __name__ == "__main__":
    unittest.main()
