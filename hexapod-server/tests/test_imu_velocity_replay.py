#!/usr/bin/env python3
"""Truth-free point-velocity replay contract and fail-closed fault tests."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "hexapod-server/tools"), str(ROOT / "hexapod-common/python"),
                str(ROOT / "hexapod-pi-bridge/tools")]
from imu_velocity_replay import MeasuredVelocityReplay, run_replay

FIXTURE = ROOT / "hexapod-server/tests/fixtures/imu_velocity_stand_replay_v1.json"


def payload():
    return json.loads(FIXTURE.read_text())


def at(snapshots, when):
    return next(state for t, state in snapshots if t == when)


class ReplayTests(unittest.TestCase):
    def test_measurements_replay_without_truth_or_analytic_velocity(self):
        fixture = MeasuredVelocityReplay.from_path(FIXTURE)
        self.assertEqual(len(fixture.sha256), 64)
        with patch("imu_timing_campaign.reference", side_effect=AssertionError("truth used")), \
             patch("imu_velocity_shadow.PointVelocityProgram.velocity", side_effect=AssertionError("trajectory used")):
            counts, snapshots = run_replay(fixture, duration_ms=400, capture=True)
        self.assertGreater(counts["tilt_valid"], 0)
        self.assertEqual(counts["heading_valid"], 0)
        self.assertEqual(counts["stale_valid"], 0)
        self.assertFalse(at(snapshots, 120)["tilt_valid"])
        self.assertTrue(at(snapshots, 160)["tilt_valid"])
        self.assertTrue(at(snapshots, 160)["velocity_aiding_valid"])
        self.assertFalse(at(snapshots, 160)["heading_valid"])

    def test_quality_and_innovation_faults_withhold_until_new_good_packet(self):
        for fault in ("quality", "outlier"):
            with self.subTest(fault=fault):
                data = payload()
                packet = next(event for event in data["events"] if event["kind"] == "velocity"
                              and event["acquisition_ms"] == 200)
                if fault == "quality":
                    packet["quality"] = "invalid"
                    packet["quality_detail"] = "synthetic_slip"
                else:
                    packet["velocity_world_mps"] = [2, 0, 0]
                counts, snapshots = run_replay(MeasuredVelocityReplay(data), duration_ms=400, capture=True)
                self.assertTrue(at(snapshots, 235)["tilt_valid"])
                self.assertFalse(at(snapshots, 240)["tilt_valid"])
                self.assertFalse(at(snapshots, 240)["velocity_aiding_valid"])
                self.assertEqual(at(snapshots, 240)["reason"],
                    "velocity_quality_invalid" if fault == "quality" else "velocity_innovation_rejected")
                self.assertFalse(at(snapshots, 275)["tilt_valid"])
                self.assertTrue(at(snapshots, 280)["tilt_valid"])
                self.assertTrue(at(snapshots, 280)["velocity_aiding_valid"])
                self.assertEqual(counts["quality_fault_events"], int(fault == "quality"))

    def test_schema_rejects_wrong_provenance_clock_frame_point_and_ids(self):
        variants = []
        wrong = payload(); del wrong["clock"]; variants.append(wrong)
        wrong = payload(); wrong["provenance"] = "physical_unqualified"; variants.append(wrong)
        wrong = payload(); wrong["clock"] = "server_poll"; variants.append(wrong)
        wrong = payload(); wrong["world_frame_id"] = "body"; variants.append(wrong)
        wrong = payload(); wrong["point_body_m"] = [0, 0]; variants.append(wrong)
        wrong = payload(); wrong["velocity_stream_id"] = "not-a-stream-token"; variants.append(wrong)
        wrong = payload(); wrong["velocity_sensor_id"] = wrong["imu_sensor_id"]
        wrong["velocity_stream_id"] = wrong["imu_stream_id"]; variants.append(wrong)
        wrong = payload(); wrong["events"][2]["delivery_ms"] = -1; variants.append(wrong)
        wrong = payload(); wrong["events"][2]["delivery_ms"] = 0; variants.append(wrong)
        wrong = payload(); wrong["events"].append(copy.deepcopy(wrong["events"][2])); variants.append(wrong)
        wrong = payload(); wrong["events"][2]["quality"] = "invalid"; variants.append(wrong)
        wrong = payload(); wrong["events"][2]["declared_std_mps"] = float("nan"); variants.append(wrong)
        wrong = payload(); wrong["events"][2]["velocity_world_mps"] = [0, 0, float("inf")]; variants.append(wrong)
        for case in variants:
            with self.subTest(case=case):
                with self.assertRaises(ValueError): MeasuredVelocityReplay(case)

    def test_replay_poll_causality_and_expiry(self):
        fixture = MeasuredVelocityReplay(payload())
        imu, velocity = fixture.poll(0)
        self.assertEqual(imu.frame_sequence, 1)
        self.assertEqual(velocity, ())
        with self.assertRaises(ValueError): fixture.poll(0)
        imu, velocity = fixture.poll(40)
        self.assertEqual(imu.frame_sequence, 2)
        self.assertEqual(len(velocity), 1)
        self.assertEqual(velocity[0].acquisition_ms, 0)
        self.assertEqual(velocity[0].delivered_ms, 40)
        self.assertEqual(velocity[0].declared_std_mps, .002)
        counts, snapshots = run_replay(MeasuredVelocityReplay(payload()), duration_ms=560, capture=True)
        self.assertEqual(counts["stale_valid"], 0)
        self.assertFalse(at(snapshots, 560)["tilt_valid"])

    def test_same_clock_label_cannot_certify_hidden_clock_offset(self):
        # A mismatched +10 ms acquisition clock loses the four-IMU bootstrap
        # window. Withholding is safe, but it does not calibrate either clock.
        data = payload()
        for event in data["events"]:
            if event["kind"] == "velocity":
                event["acquisition_ms"] += 10
        counts, _ = run_replay(MeasuredVelocityReplay(data), duration_ms=400)
        self.assertEqual(counts["tilt_valid"], 0)
        self.assertEqual(counts["heading_valid"], 0)
        # A full-sample offset can still look internally consistent on a
        # motionless trace. Source clock survey remains an external prerequisite.
        data = payload()
        for event in data["events"]:
            if event["kind"] == "velocity":
                event["acquisition_ms"] += 40
        counts, _ = run_replay(MeasuredVelocityReplay(data), duration_ms=400)
        self.assertGreater(counts["tilt_valid"], 0)

    def test_json_duplicate_keys_are_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            bad = Path(folder) / "bad.json"
            bad.write_text('{"schema_version":1,"schema_version":1}')
            with self.assertRaises(ValueError): MeasuredVelocityReplay.from_path(bad)

    def test_epoch_restart_requires_new_bootstrap(self):
        data = payload()
        for t in range(400, 761, 40):
            data["events"].append({"kind": "imu", "epoch": 2, "sequence": 1 + (t-400)//40,
                "acquisition_ms": t, "delivery_ms": t, "accel_mps2": [0,0,9.80665],
                "gyro_radps": [0,0,0]})
            if t >= 440:
                data["events"].append({"kind": "velocity", "epoch": 2,
                    "sequence": (t-400)//40, "acquisition_ms": t-40, "delivery_ms": t,
                    "velocity_world_mps": [0,0,0], "declared_std_mps": .002,
                    "quality": "nominal", "quality_detail": ""})
        _, snapshots = run_replay(MeasuredVelocityReplay(data), duration_ms=800, capture=True)
        self.assertTrue(at(snapshots, 360)["tilt_valid"])
        self.assertFalse(at(snapshots, 400)["tilt_valid"])
        self.assertFalse(at(snapshots, 520)["tilt_valid"])
        self.assertTrue(at(snapshots, 560)["tilt_valid"])
        self.assertTrue(at(snapshots, 760)["tilt_valid"])
        self.assertEqual(at(snapshots, 760)["source_epoch"], 2)
        self.assertFalse(at(snapshots, 760)["heading_valid"])

    def test_low_quality_precision_claim_cannot_bootstrap(self):
        data = payload()
        for event in data["events"]:
            if event["kind"] == "velocity":
                event["declared_std_mps"] = .05
        counts, _ = run_replay(MeasuredVelocityReplay(data), duration_ms=400)
        self.assertEqual(counts["tilt_valid"], 0)
        self.assertGreater(counts["velocity_aiding_valid"], 0)

    def test_cli_private_summary_no_overwrite_and_no_truth_claim(self):
        command = [sys.executable, str(ROOT / "hexapod-server/tools/imu_velocity_replay.py"), str(FIXTURE)]
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder) / "summary.json"
            result = subprocess.run(command + ["--output", str(output)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(output.stat().st_mode & 0o777, 0o600)
            summary = json.loads(output.read_text())
            self.assertFalse(summary["truth_available"])
            self.assertFalse(summary["qualified_for_control"])
            self.assertEqual(summary["fixture_sha256"], MeasuredVelocityReplay.from_path(FIXTURE).sha256)
            self.assertEqual(len(summary["source_sha256"]), 3)
            self.assertNotEqual(subprocess.run(command + ["--output", str(output)],
                capture_output=True).returncode, 0)


if __name__ == "__main__":
    unittest.main()
