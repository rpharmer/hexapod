import importlib.util
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

spec = importlib.util.spec_from_file_location("imu", Path(__file__).parents[1] / "tools/yahboom_imu.py")
imu = importlib.util.module_from_spec(spec)
spec.loader.exec_module(imu)


def frame(kind, payload):
    wire = bytes((0x7e, 0x23, len(payload) + 5, kind)) + payload
    return wire + bytes((sum(wire) & 255,))


class ConfigurationTests(unittest.TestCase):
    def capture(self, directory, records):
        path = Path(directory) / "configuration.jsonl"
        path.write_text("\n".join(json.dumps(r) for r in records) + "\n", encoding="utf-8")
        return imu.analyze(path)

    def records(self, rate=True):
        command = imu.encode_report_rate(50) if rate else imu.encode_algorithm(6)
        header = {"record": "header", "schema_version": 1,
                  "mode": "report-rate-configuration" if rate else "algorithm-configuration",
                  "command_hex": command.hex()}
        header["requested_report_rate_hz" if rate else "requested_algorithm"] = 50 if rate else 6
        return [header, {"record": "tx", "hex": command.hex(), "elapsed_ns": 10},
                {"record": "end", "elapsed_ns": 1_000_000_000}]

    def test_encoders_match_independent_frames_and_golden_bytes(self):
        for rate in range(10, 101):
            self.assertEqual(imu.encode_report_rate(rate), frame(0x60, bytes((rate, 0x5f))))
        for mode in (6, 9):
            self.assertEqual(imu.encode_algorithm(mode), frame(0x61, bytes((mode, 0x5f))))
        for rate, golden in ((10, "7e2307600a5f71"), (25, "7e230760195f80"),
                             (50, "7e230760325f99"), (100, "7e230760645fcb")):
            self.assertEqual(imu.encode_report_rate(rate).hex(), golden)
        self.assertEqual(imu.encode_algorithm(6).hex(), "7e230761065f6e")
        self.assertEqual(imu.encode_algorithm(9).hex(), "7e230761095f71")

    def test_invalid_values_are_rejected_not_clamped_or_coerced(self):
        for value in (None, True, False, 9, 101, -1, 256, 10.0, 50.5, "50", float("nan")):
            with self.subTest(rate=value), self.assertRaises(ValueError):
                imu.encode_report_rate(value)
        for value in (None, True, False, 0, 7, 10, 6.0, "6", float("inf")):
            with self.subTest(algorithm=value), self.assertRaises(ValueError):
                imu.encode_algorithm(value)

    def test_preview_has_no_port_transmission_or_confirmation(self):
        for arguments in ({"report_rate_hz": 50}, {"algorithm": 9}):
            preview = imu.configuration_preview(**arguments)
            self.assertFalse(preview["opens_port"])
            self.assertFalse(preview["transmits"])
            self.assertFalse(preview["serial_readback_available"])
            self.assertEqual(preview["status"], "preview_only")
            self.assertEqual(preview["command_bytes"], 7)
            self.assertEqual(preview["module_acknowledgement"], "not_documented")
        for arguments in ({}, {"report_rate_hz": 50, "algorithm": 6}, {"report_rate_hz": 101}):
            with self.assertRaises(ValueError):
                imu.configuration_preview(**arguments)

    def test_no_ack_setter_never_confirms_from_status_version_or_matching_rate(self):
        for rate in (True, False):
            records = self.records(rate)
            function = 0x60 if rate else 0x61
            replies = frame(0x81, bytes((function, 1))) + frame(1, b"\x01\x00\x00")
            raw = frame(4, struct.pack("<9h", *([0] * 9)))
            chunks = [{"record": "chunk", "hex": (replies + raw).hex(), "elapsed_ns": 20},
                      {"record": "chunk", "hex": raw.hex(), "elapsed_ns": 20_000_020}]
            with tempfile.TemporaryDirectory() as directory:
                result = self.capture(directory, [*records[:2], *chunks, records[-1]])
            evidence = result["configuration"]
            self.assertEqual(evidence["status"], "requested_unconfirmed")
            self.assertFalse(evidence["serial_readback_available"])
            self.assertTrue(evidence["transmission_recorded"])
            self.assertEqual(len(result["device_commands"]), 1)
            self.assertNotIn("magnetometer_calibration", result)
            if rate:
                cadence = evidence["observed_post_command_receipt_cadence"]["0x04"]
                self.assertAlmostEqual(cadence["interval_rate_estimate_hz"], 50)
                self.assertAlmostEqual(cadence["difference_from_requested_hz"], 0)
            else:
                self.assertEqual(evidence["hardware_requirement"], "9_or_10_axis_module")
                self.assertNotIn("observed_post_command_receipt_cadence", evidence)

    def test_configuration_replay_rejects_wrong_missing_duplicate_and_unsafe_writes(self):
        for rate in (True, False):
            records = self.records(rate)
            invalid = [
                [records[0], records[-1]],
                [records[0], records[1], records[1], records[-1]],
                [dict(records[0], command_hex=""), *records[1:]],
                [dict(records[0], mode="read-only"), *records[1:]],
                [records[0], dict(records[1], elapsed_ns=-1), records[-1]],
                [records[0], dict(records[1], elapsed_ns=2_000_000_000), records[-1]],
                [records[0], dict(records[1], elapsed_ns=True), records[-1]],
                [records[0], dict(records[1], elapsed_ns=10.5), records[-1]],
                [dict(records[0], requested_algorithm=6, requested_report_rate_hz=50), *records[1:]]]
            field = "requested_report_rate_hz" if rate else "requested_algorithm"
            for value in (None, True, "50" if rate else "6", 101 if rate else 7):
                invalid.append([dict(records[0], **{field: value}), *records[1:]])
            for command in (imu.VERSION_QUERY, imu.MAGNETOMETER_CALIBRATION_START,
                            frame(0x71, b"\x00\x5f"), frame(0xa0, b"\x01\x5f"),
                            frame(0x72, b"\x01\x5f"),
                            imu.encode_report_rate(25) if rate else imu.encode_algorithm(9)):
                invalid.append([records[0], dict(records[1], hex=command.hex()), records[-1]])
            with tempfile.TemporaryDirectory() as directory:
                for items in invalid:
                    with self.subTest(rate=rate, items=items), self.assertRaises(ValueError):
                        self.capture(directory, items)

    def test_cadence_reports_gaps_batches_and_missing_channels_without_thresholds(self):
        records = self.records()
        raw = frame(4, struct.pack("<9h", *([0] * 9)))
        chunks = [{"record": "chunk", "hex": raw.hex(), "elapsed_ns": t}
                  for t in (0, 1_000_000_000, 1_000_000_000, 1_000_000_000,
                            3_000_000_000, 5_000_000_000)]
        end = dict(records[-1], elapsed_ns=6_000_000_000)
        with tempfile.TemporaryDirectory() as directory:
            evidence = self.capture(directory, [*records[:2], *chunks, end])["configuration"]
            cadence = evidence["observed_post_command_receipt_cadence"]["0x04"]
            self.assertEqual(cadence["packets"], 5)  # Pre-command receipt excluded.
            self.assertEqual(cadence["receipt_groups"], 3)
            self.assertEqual(cadence["repeated_receipts"], 2)
            self.assertEqual(cadence["span_s"], 4)
            self.assertEqual(cadence["interval_rate_estimate_hz"], 1)
            self.assertEqual(cadence["max_receipt_gap_s"], 2)
            self.assertEqual(evidence["status"], "requested_unconfirmed")
            self.assertNotIn("0x32", evidence["observed_post_command_receipt_cadence"])
            self.assertEqual(self.capture(directory, records)["configuration"]
                             ["observed_post_command_receipt_cadence"], {})
            repeated = [dict(c, elapsed_ns=100) for c in chunks]
            result = self.capture(directory, [*records[:2], *repeated, records[-1]])
            one_group = result["configuration"]["observed_post_command_receipt_cadence"]["0x04"]
            self.assertIsNone(one_group["interval_rate_estimate_hz"])
            self.assertIsNone(one_group["difference_from_requested_hz"])
            with self.assertRaises(ValueError):
                self.capture(directory, [*records[:2], chunks[-1], chunks[1], end])

    def test_cli_previews_are_offline_and_do_not_overwrite_reports(self):
        script = Path(__file__).parents[1] / "tools/yahboom_imu.py"
        for flag, value, expected in (("--preview-report-rate-hz", "50", "7E230760325F99"),
                                      ("--preview-algorithm", "6", "7E230761065F6E")):
            run = subprocess.run([sys.executable, str(script), flag, value],
                                 capture_output=True, text=True, timeout=10)
            self.assertEqual(run.returncode, 0, run.stderr)
            report = json.loads(run.stdout)
            self.assertEqual(report["command_hex"], expected)
            self.assertFalse(report["opens_port"])
            self.assertFalse(report["transmits"])
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "preview.json"
            run = subprocess.run([sys.executable, str(script), "--preview-algorithm", "9",
                                  "--report", str(output)], capture_output=True, text=True, timeout=10)
            self.assertEqual(run.returncode, 0, run.stderr)
            original = output.read_text(encoding="utf-8")
            self.assertEqual(json.loads(original)["command_hex"], "7E230761095F71")
            run = subprocess.run([sys.executable, str(script), "--preview-algorithm", "9",
                                  "--report", str(output)], capture_output=True, text=True, timeout=10)
            self.assertNotEqual(run.returncode, 0)
            self.assertEqual(output.read_text(encoding="utf-8"), original)

    def test_cli_rejects_invalid_or_combined_requests_before_creating_report(self):
        script = Path(__file__).parents[1] / "tools/yahboom_imu.py"
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "must-not-exist.json"
            for arguments in ([], ["--preview-report-rate-hz", "101"],
                              ["--preview-report-rate-hz", "10.5"], ["--preview-algorithm", "7"],
                              ["--preview-algorithm", "6", "--preview-report-rate-hz", "50"],
                              ["missing-capture.jsonl", "--preview-algorithm", "6"],
                              ["--command-hex", "7e2307a0015fa8"]):
                run = subprocess.run([sys.executable, str(script), *arguments, "--report", str(output)],
                                     capture_output=True, text=True, timeout=10)
                self.assertEqual(run.returncode, 2, run.stderr)
                self.assertFalse(output.exists())


class DecoderTests(unittest.TestCase):
    def test_firmware_query_and_status_frames(self):
        self.assertEqual(imu.VERSION_QUERY, frame(0x80, b"\x01\x00"))
        self.assertEqual(sum(imu.VERSION_QUERY[:-1]) & 255, imu.VERSION_QUERY[-1])
        decoder = imu.Decoder()
        out = decoder.feed(frame(1, bytes((1, 2, 3))) + frame(0x81, bytes((0x71, 1))), 100)
        self.assertEqual(out[0]["values"], {"version_major": 1, "version_minor": 2, "version_patch": 3})
        self.assertEqual(out[1]["values"], {"status_function": 0x71, "status": 1})
        malformed = frame(1, b"\x01\x02")
        self.assertEqual(decoder.feed(malformed, 200), [])
        self.assertEqual(decoder.counts["length_errors"], 1)

    def test_query_capture_requires_exact_single_transmission_and_logs_reply(self):
        records = [
            {"record": "header", "schema_version": 1, "mode": "firmware-query",
             "query_hex": imu.VERSION_QUERY.hex()},
            {"record": "tx", "hex": imu.VERSION_QUERY.hex(), "elapsed_ns": 10},
            {"record": "chunk", "hex": frame(1, b"\x01\x02\x03").hex(), "elapsed_ns": 100},
            {"record": "end", "elapsed_ns": 1000}]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "query.jsonl"

            def analyze(items):
                path.write_text("\n".join(json.dumps(r) for r in items) + "\n", encoding="utf-8")
                return imu.analyze(path)

            report = analyze(records)
            self.assertEqual(report["firmware_versions_after_query"], ["1.2.3"])
            self.assertEqual(len(report["device_commands"]), 1)
            for items in (
                    [records[0], *records[2:]],
                    [records[0], records[1], *records[1:]],
                    [records[0], dict(records[1], hex=frame(0x61, b"\x06\x5f").hex()), *records[2:]],
                    [dict(records[0], mode="read-only"), *records[1:]],
                    [records[0], dict(records[1], elapsed_ns=2000), *records[2:]]):
                with self.assertRaises(ValueError):
                    analyze(items)
            stale = analyze([records[0], dict(records[1], elapsed_ns=200), *records[2:]])
            self.assertEqual(stale["firmware_versions_after_query"], [])
            missing = analyze([records[0], records[1], records[-1]])
            self.assertEqual(missing["firmware_versions_after_query"], [])

    def test_calibration_capture_requires_correct_function_and_fresh_success(self):
        command = imu.MAGNETOMETER_CALIBRATION_START
        self.assertEqual(command, frame(0x71, b"\x01\x5f"))
        records = [
            {"record": "header", "schema_version": 1, "mode": "magnetometer-calibration",
             "command_hex": command.hex()},
            {"record": "tx", "hex": command.hex(), "elapsed_ns": 10},
            {"record": "chunk", "hex": frame(0x81, b"\x71\x01").hex(), "elapsed_ns": 100},
            {"record": "end", "elapsed_ns": 1000}]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "calibration.jsonl"

            def status(items):
                path.write_text("\n".join(json.dumps(r) for r in items) + "\n", encoding="utf-8")
                return imu.analyze(path)["magnetometer_calibration"]["status"]

            self.assertEqual(status(records), "success")
            for func, code, expected in ((0x71, 0, "failure"), (0x70, 1, "unconfirmed"),
                                         (0x71, 2, "invalid_or_conflicting")):
                self.assertEqual(status([*records[:2], dict(records[2], hex=frame(0x81, bytes((func, code))).hex()),
                                         records[-1]]), expected)
            self.assertEqual(status([records[0], dict(records[1], elapsed_ns=200), *records[2:]]), "unconfirmed")
            self.assertEqual(status([*records[:2], dict(records[2], hex=(frame(0x81, b"\x71\x01") +
                                                                       frame(0x81, b"\x71\x00")).hex()),
                                     records[-1]]), "invalid_or_conflicting")
            for command in (imu.VERSION_QUERY, frame(0x71, b"\x00\x5f"), frame(0xA0, b"\x01\x5f")):
                with self.assertRaises(ValueError):
                    status([records[0], dict(records[1], hex=command.hex()), *records[2:]])

    def test_quaternion_oracle_is_scale_and_sign_invariant_without_mutating_input(self):
        for scale in (1.0, 0.9983123, -2.0):
            values = dict(zip((f"quat_{a}" for a in "wxyz"),
                              (scale / math.sqrt(2), 0, 0, -scale / math.sqrt(2))))
            original = dict(values)
            roll, pitch, yaw = imu.quaternion_euler(values)
            self.assertAlmostEqual(roll, 0)
            self.assertAlmostEqual(pitch, 0)
            self.assertAlmostEqual(yaw, -math.pi / 2)
            self.assertEqual(values, original)
        for bad in (0, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                imu.quaternion_euler({f"quat_{a}": bad for a in "wxyz"})

        # Nonzero roll and pitch also exercise the ordering and signs.
        roll, pitch, yaw = 0.3, -0.4, 2.9
        cr, sr = math.cos(roll/2), math.sin(roll/2)
        cp, sp = math.cos(pitch/2), math.sin(pitch/2)
        cy, sy = math.cos(yaw/2), math.sin(yaw/2)
        values = dict(zip((f"quat_{a}" for a in "wxyz"),
                          (cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy,
                           cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy)))
        for actual, expected in zip(imu.quaternion_euler(values), (roll, pitch, yaw)):
            self.assertAlmostEqual(actual, expected)

    def test_body_rate_to_euler_yaw_rate_with_tilt_and_gimbal_guard(self):
        self.assertAlmostEqual(imu.euler_yaw_rate(4, -1, 0, 0), -1)
        roll, pitch, rate = 0.4, -0.3, -0.7
        # A pure world-Z yaw expressed in body axes is
        # (-sin(pitch), sin(roll)*cos(pitch), cos(roll)*cos(pitch)) * rate.
        self.assertAlmostEqual(imu.euler_yaw_rate(
            rate * math.sin(roll) * math.cos(pitch),
            rate * math.cos(roll) * math.cos(pitch), roll, pitch), rate)
        with self.assertRaises(ValueError):
            imu.euler_yaw_rate(0, 1, 0, math.pi / 2)
        with self.assertRaises(ValueError):
            imu.euler_yaw_rate(0, float("nan"), 0, 0)

    def test_orientation_checks_report_independent_disagreement(self):
        # Gyro says -2 rad in 2 s, but the two fused representations agree
        # on only -1 rad. Agreement must not hide the gyro/fusion mismatch.
        raw = [{"receipt_ns": t * 1000000000,
                "values": {"gyro_rad_s_y": 0, "gyro_rad_s_z": -1}}
               for t in range(3)]
        euler = [{"receipt_ns": t * 1000000000,
                  "values": {"roll_rad": 0, "pitch_rad": 0, "yaw_rad": -t / 2}}
                 for t in range(3)]
        quaternion = [{"receipt_ns": t * 1000000000,
                       "values": dict(zip((f"quat_{a}" for a in "wxyz"),
                                          (math.cos(t/4), 0, 0, -math.sin(t/4))))}
                      for t in range(3)]
        result = imu.orientation_checks(raw, euler, quaternion)
        corrected = result["tilt_corrected_gyro"]
        self.assertAlmostEqual(corrected["yaw_integral_deg"], math.degrees(-2))
        self.assertAlmostEqual(corrected["euler_yaw_same_span_deg"], math.degrees(-1))
        self.assertAlmostEqual(corrected["tilt_correction_deg"], 0)
        self.assertEqual(result["quaternion_euler"]["paired_samples"], 3)
        self.assertLess(result["quaternion_euler"]["max_wrapped_error_deg"]["yaw"], 1e-12)
        self.assertFalse(result["magnetic_endpoints"]["available"])
        self.assertFalse(imu.orientation_checks([], [], [])["tilt_corrected_gyro"]["available"])

    def test_orientation_alignment_interpolates_wrap_and_does_not_extrapolate(self):
        euler = [{"receipt_ns": t * 1000000000,
                  "values": {"roll_rad": 0, "pitch_rad": 0,
                             "yaw_rad": math.radians(yaw)}}
                 for t, yaw in ((0, 179), (2, -179))]
        raw = [{"receipt_ns": t * 1000000000,
                "values": {"gyro_rad_s_y": 0, "gyro_rad_s_z": math.pi / 180}}
               for t in (-1, 0.5, 1.5, 3)]
        result = imu.orientation_checks(raw, euler, [])
        corrected = result["tilt_corrected_gyro"]
        self.assertEqual(corrected["aligned_samples"], 2)
        self.assertAlmostEqual(corrected["receipt_span_s"], 1)
        self.assertAlmostEqual(corrected["yaw_integral_deg"], 1)
        self.assertAlmostEqual(corrected["euler_yaw_same_span_deg"], 1)
        repeated = [euler[0], euler[0], euler[1]]
        self.assertEqual(imu.orientation_checks(raw, repeated, [])
                         ["tilt_corrected_gyro"], corrected)
        with self.assertRaises(ValueError):
            imu.orientation_checks(raw, list(reversed(euler)), [])
        singular = [dict(s, values=dict(s["values"], pitch_rad=math.pi / 2)) for s in euler]
        self.assertFalse(imu.orientation_checks(raw, singular, [])
                         ["tilt_corrected_gyro"]["available"])

    def test_magnetic_endpoint_change_is_reported_in_unqualified_units(self):
        raw = [{"receipt_ns": t * 1000000000,
                "values": {"mag_vendor_scaled_x": 3 if t < 5 else 9,
                           "mag_vendor_scaled_y": 4 if t < 5 else 12,
                           "mag_vendor_scaled_z": 0}}
               for t in range(11)]
        result = imu.orientation_checks(raw, [], [])["magnetic_endpoints"]
        self.assertTrue(result["available"])
        self.assertEqual(result["norm_ratio_after_before"], 3)
        self.assertEqual(result["first_3s"]["mean_norm_vendor_scaled"], 5)

    def test_angle_unwrap_crosses_both_sides_of_pi(self):
        angles = [math.radians(a) for a in (170, 179, -179, -170, -179, 179, 170)]
        expected = (170, 179, 181, 190, 181, 179, 170)
        for actual, value in zip(imu.unwrap_angles(angles), expected):
            self.assertAlmostEqual(math.degrees(actual), value)
        self.assertEqual(imu.unwrap_angles([]), [])

    def test_motion_reports_response_without_false_zero_motion_pass(self):
        raw = [{"receipt_ns": t * 1000000000,
                "values": {"gyro_rad_s_x": 0, "gyro_rad_s_y": 0,
                           "gyro_rad_s_z": rate}}
               for t, rate in enumerate((0, math.pi / 2, 0, -math.pi / 2, 0, 0, 0))]
        euler = [{"receipt_ns": t * 1000000000,
                  "values": {"roll_rad": 0, "pitch_rad": 0, "yaw_rad": yaw}}
                 for t, yaw in enumerate((0, math.pi / 4, math.pi / 2, math.pi / 4, 0, 0, 0))]
        report = imu.motion_summary(raw, euler)
        self.assertAlmostEqual(report["gyro_integral_deg"]["z"], 0)
        self.assertAlmostEqual(report["gyro_absolute_integral_deg"]["z"], 180)
        self.assertAlmostEqual(report["gyro_z_excursion_deg"][1], 90)
        self.assertEqual(report["gyro_nonzero_packets"]["z"], 2)
        self.assertEqual(report["gyro_z_absolute_share"], 1)
        self.assertGreater(report["endpoint_gyro_peak_deg_s"]["first_3s"], 0)
        self.assertAlmostEqual(report["yaw_first_last_change_deg"], 0)
        still = [dict(s, values=dict(s["values"], gyro_rad_s_z=0)) for s in raw]
        self.assertIsNone(imu.motion_summary(still, euler)["gyro_z_absolute_share"])
        self.assertFalse(imu.motion_summary([], euler)["available"])

    def test_fragmentation_and_units(self):
        wire = frame(4, struct.pack("<9h", 0, 0, 2048, -32768, 0, 32767, 1, 2, 3))
        decoder = imu.Decoder()
        out = []
        for byte in wire:
            out += decoder.feed(bytes((byte,)), 100)
        self.assertEqual(len(out), 1)
        values = out[0]["values"]
        self.assertAlmostEqual(values["accel_m_s2_z"], 2048 * 16 / 32767 * 9.80665)
        self.assertAlmostEqual(values["gyro_rad_s_z"], math.radians(2000))
        self.assertLess(values["gyro_rad_s_x"], 0)
        self.assertEqual(out[0]["receipt_ns"], 100)

    def test_noise_bad_checksum_length_and_resync(self):
        good = frame(0x26, struct.pack("<3f", 0.1, 0.2, 0.3))
        bad = good[:-1] + bytes((good[-1] ^ 1,))
        decoder = imu.Decoder()
        out = decoder.feed(b"noise\x7e\x23\xff\x26" + bad + good, 100)
        self.assertEqual(len(out), 1)
        self.assertEqual(decoder.counts["checksum_errors"], 1)
        self.assertGreaterEqual(decoder.counts["length_errors"], 1)

    def test_header_in_payload_is_not_delimiter(self):
        wire = frame(4, b"\x7e\x23" + bytes(16))
        self.assertEqual(len(imu.Decoder().feed(wire + wire, 100)), 2)

    def test_float_quaternion_euler_and_barometer(self):
        decoder = imu.Decoder()
        out = decoder.feed(frame(0x16, struct.pack("<4f", 1, 0, 0, 0)) +
                           frame(0x26, struct.pack("<3f", 0, 0, math.pi / 2)) +
                           frame(0x32, struct.pack("<4f", 0.1, 22, 100000, 100001)), 100)
        self.assertEqual(len(out), 3)
        self.assertEqual(out[0]["values"]["quat_w"], 1)
        self.assertAlmostEqual(out[1]["values"]["yaw_rad"], math.pi / 2, places=6)
        self.assertEqual(out[2]["values"]["pressure_pa"], 100000)

    def test_nonfinite_and_unknown_frames_are_not_samples(self):
        decoder = imu.Decoder()
        out = decoder.feed(frame(0x26, struct.pack("<3f", float("nan"), 0, 0)) +
                           frame(0xf0, b"abc"), 100)
        self.assertEqual(out, [])
        self.assertEqual(decoder.counts["nonfinite_frames"], 1)
        self.assertEqual(decoder.counts["unknown_frames"], 1)

    def test_half_header_retained_and_incomplete_frame_not_published(self):
        decoder = imu.Decoder()
        good = frame(0x16, struct.pack("<4f", 1, 0, 0, 0))
        self.assertEqual(decoder.feed(b"junk\x7e", 100), [])
        self.assertEqual(decoder.feed(good[1:-1], 200), [])
        self.assertEqual(len(decoder.feed(good[-1:], 300)), 1)
        self.assertEqual(len(decoder.buffer), 0)


if __name__ == "__main__":
    unittest.main()
