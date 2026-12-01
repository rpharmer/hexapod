"""Deterministic diagnostic envelopes, not statistical/physical qualification."""
import copy
import hashlib
import json
from pathlib import Path
import sys
import os
import subprocess
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from analyze_yahboom_receipt_profile import validate, assess, read_profile, analyze
from analyze_yahboom_rate_trial import statistics
from test_yahboom_rate_trial import FRAMES

PROFILE_PATH = Path(__file__).parents[2] / "docs/testing-baselines/hardware/imu-receipt-profile-software-100hz-v1.json"
PROFILE = json.loads(PROFILE_PATH.read_text())


def measured(period, batch=1, gap=False):
    chunks = [(10000 + n * period, b"".join(FRAMES) * batch) for n in range(200) if not gap or not 60 <= n < 90]
    return statistics(chunks, 1, chunks[-1][0] + 1)


class Profiles(unittest.TestCase):
    def test_nominal_and_compatible_batches(self):
        for period, batch in ((10000, 1), (40000, 4)):
            result = assess(PROFILE, measured(period, batch))
            self.assertTrue(result["receipt_compatible"])
            self.assertFalse(result["every_sample_delivered_to_server"])
            self.assertFalse(result["acquisition_timing_qualified"])

    def test_lower_rate_gap_and_excessive_batching_are_not_hidden(self):
        for data, reason in ((measured(40000), "observed_rate_mismatch"), (measured(10000, gap=True), "receipt_gap_exceeded"),
                             (measured(60000, 6), "batch_fraction_exceeded")):
            result = assess(PROFILE, data)
            self.assertFalse(result["receipt_compatible"])
            self.assertTrue(all(reason in row["reasons"] for row in result["channels"]))

    def test_channel_independence(self):
        data = measured(10000)
        data["channels"][1]["span_rate_hz"] = 25
        result = assess(PROFILE, data)
        self.assertTrue(result["channels"][0]["receipt_compatible"])
        self.assertFalse(result["channels"][1]["receipt_compatible"])
        self.assertFalse(result["receipt_compatible"])

    def test_end_silence_does_not_become_healthy_or_internal_timing(self):
        chunks = [(n * 10000, b"".join(FRAMES)) for n in range(1, 101)]
        result = assess(PROFILE, statistics(chunks, 1, 2000000))
        self.assertTrue(result["receipt_compatible"])
        self.assertFalse(result["end_stream_healthy"])
        self.assertEqual(result["channels"][0]["max_silence_us"], 1000000)

    def test_invalid_profiles(self):
        for key, value in (("qualified_for_control", True), ("acquisition_timing_qualified", True),
                           ("requested_hz", True), ("required_channels", [4]), ("maximum_observed_hz", float("inf")),
                           ("gap_basis", "acquisition"), ("maximum_batched_fraction", 1)):
            bad = copy.deepcopy(PROFILE)
            bad[key] = value
            with self.assertRaises(ValueError):
                validate(bad)

    def test_profile_parser_rejects_duplicates_nonfinite_and_special_files(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "profile.json"
            for data in ('{"schema_version":1,"schema_version":1}', json.dumps({**PROFILE, "maximum_observed_hz": float("nan")})):
                path.write_text(data)
                with self.assertRaises(ValueError):
                    _, document = read_profile(path)
                    validate(document)
            path.write_text(json.dumps(PROFILE))
            linked = Path(directory) / "link"
            linked.symlink_to(path)
            with self.assertRaises(OSError):
                read_profile(linked)
            with self.assertRaises(OSError):
                read_profile("/dev/null")

    def test_native_capture_cli_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            raw = root / "raw.jsonl"
            header = {"schema_version": 1, "format": "hexapod_sensor_capture", "sensor": "yahboom", "protocol": "yahboom",
                      "source_stream": "01" * 16, "clock_domain": "02" * 16, "start_monotonic_us": 1000000,
                      "recorded": True, "time_basis": "host_chunk_receipt_not_acquisition", "qualified_for_control": False}
            records = [header]
            body = b"".join(FRAMES)
            records += [{"record": "chunk", "sequence": n, "elapsed_us": n * 10000, "hex": body.hex()} for n in range(1, 201)]
            prefix = ("\n".join(json.dumps(row) for row in records) + "\n").encode()
            end = {"record": "end", "sequence": 201, "elapsed_us": 2000001, "status": "complete",
                   "sha256": hashlib.sha256(prefix).hexdigest(), "byte_count": 200 * len(body), "chunk_count": 200, "qualified_for_control": False}
            raw.write_bytes(prefix + (json.dumps(end) + "\n").encode())
            before = raw.read_bytes()
            self.assertTrue(analyze(PROFILE_PATH, raw)["receipt_compatible"])
            script = str(Path(__file__).parents[1] / "tools/analyze_yahboom_receipt_profile.py")
            report = root / "analysis.json"
            command = [sys.executable, script, str(PROFILE_PATH), str(raw), "--report", str(report)]
            first = subprocess.run(command, capture_output=True, text=True, timeout=2)
            self.assertEqual(first.returncode, 0, first.stderr)
            saved = report.read_bytes()
            self.assertEqual(os.stat(report).st_mode & 0o777, 0o600)
            second = subprocess.run(command, capture_output=True, text=True, timeout=2)
            self.assertNotEqual(second.returncode, 0)
            self.assertEqual(saved, report.read_bytes())
            self.assertEqual(before, raw.read_bytes())


if __name__ == "__main__":
    unittest.main()
