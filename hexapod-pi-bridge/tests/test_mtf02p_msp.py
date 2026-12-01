#!/usr/bin/env python3
"""MSP v2 frame checks, including the shapes seen on the live MTF-02P."""
import struct
import json
import sys
from pathlib import Path
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from mtf02p_msp import Acquisition, MspV2Decoder, crc8_dvb_s2
from analyze_mtf02p_capture import analyze


def frame(message_id, payload, flags=0):
    body = struct.pack("<BHH", flags, message_id, len(payload)) + payload
    return b"$X<" + body + bytes((crc8_dvb_s2(body),))


class MspV2Tests(unittest.TestCase):
    def test_live_frame_shapes_and_split_header(self):
        range_frame = frame(0x1F01, struct.pack("<Bi", 0, 16383))
        flow_frame = frame(0x1F02, struct.pack("<Bii", 67, 0, 0))
        decoder = MspV2Decoder()
        self.assertEqual(decoder.feed(b"noise" + range_frame[:2]), [])
        samples = decoder.feed(range_frame[2:] + flow_frame)
        self.assertEqual([sample["kind"] for sample in samples], ["range", "flow"])
        self.assertEqual(samples[0]["distance_mm"], 16383)
        self.assertEqual(samples[1]["flow_quality"], 67)
        self.assertEqual(decoder.counts["noise_bytes"], 5)

    def test_crc_recovery_and_negative_distance(self):
        bad = bytearray(frame(0x1F01, struct.pack("<Bi", 2, 100)))
        bad[-1] ^= 0x80
        good = frame(0x1F01, struct.pack("<Bi", 2, -1))
        decoder = MspV2Decoder()
        self.assertEqual(decoder.feed(bad + good)[0]["distance_mm"], -1)
        self.assertEqual(decoder.counts["bad_crc"], 1)

    def test_reject_oversized_and_unknown(self):
        decoder = MspV2Decoder()
        oversized = b"$X<" + struct.pack("<BHH", 0, 0x1F01, 65)
        self.assertEqual(decoder.feed(oversized + frame(0x1F03, b"")), [])
        self.assertEqual(decoder.counts["bad_length"], 1)
        self.assertEqual(decoder.counts["unknown_or_wrong_length"], 1)

    def test_acquisition_is_unqualified_and_host_timed(self):
        acquisition = Acquisition("/dev/ttyAMA0")
        acquisition.connect(100, 200)
        records = acquisition.ingest(frame(0x1F01, struct.pack("<Bi", 10, 200)), 110, 210)
        self.assertEqual(len(records), 1)
        self.assertTrue(records[0]["range_plausible"])
        self.assertIsNone(records[0]["velocity_candidate_sensor_mps"])
        self.assertFalse(records[0]["qualified_for_control"])
        self.assertEqual(acquisition.status(220_000_000, 230)["state"], "stale")

    def test_offline_analysis_reports_host_rate_not_sensor_clock(self):
        acquisition = Acquisition("/dev/ttyAMA0")
        records = [acquisition.record("startup", 0, 0), acquisition.connect(1, 1)]
        pair = frame(0x1F01, struct.pack("<Bi", 255, 64)) + \
            frame(0x1F02, struct.pack("<Bii", 66, 0, 0))
        records += acquisition.ingest(pair, 20_000_000, 2)
        records += acquisition.ingest(pair, 40_000_000, 3)
        records.append(acquisition.status(40_000_001, 4))
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "capture.jsonl"
            path.write_text("\n".join(json.dumps(row) for row in records) + "\n")
            report = analyze(path)
        self.assertEqual(report["protocol"], "msp-v2")
        self.assertEqual(report["range_mm"]["median"], 64)
        self.assertEqual(report["epochs"][0]["msp_by_kind"]["flow"]["host_receipt_rate_hz"], 50)
        self.assertIsNone(report["epochs"][0]["sensor_rate_hz"])


if __name__ == "__main__":
    unittest.main()
