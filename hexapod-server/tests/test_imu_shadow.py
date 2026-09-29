"""Host-only source/shadow estimates and actual TLS observer opt-in; no hardware."""
import copy
from dataclasses import FrozenInstanceError
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "hexapod-common/python"), str(ROOT / "hexapod-server/tools"),
               str(ROOT / "hexapod-pi-bridge/tools"), str(ROOT / "hexapod-pi-bridge/tests")]
from imu_observation import Observer, SourceCache
from imu_source import ImuSourceKind, source_sample_from_observer
from imu_shadow import ImuShadowEstimator, rotate, normalise
from read_imu_linux import Acquisition
from stream_imu_tls import response_for
from test_imu_observation import frame, request
from test_bridge import certificate


class Source:
    def __init__(self, provenance="recorded"):
        self.provenance = provenance
        self.state = Acquisition("test-only", 200_000_000)
        self.cache = SourceCache()
        self.observer = Observer("imu")
        self.accept(self.state.record("startup", 999_000_000, 0), 999)
        self.accept(self.state.connect(999_000_001, 0, {}), 999.000001)

    def accept(self, record, now_ms):
        self.cache.accept({**record, "provenance": self.provenance}, int(round(now_ms*1e6)))

    def packet(self, now_ms):
        poll = request()
        response = {**poll, "type": "imu_observation_response", "sensor_id": "imu",
                    "snapshot": self.cache.snapshot(int(round(now_ms*1e6)))}
        return self.observer.validate(poll, response, 0)

    def sample(self, now_ms=1000, accel=(0, 0, 9.80665), gyro=(0, 0, 0)):
        accel_scale = 16 / 32767 * 9.80665
        gyro_scale = 2000 / 32767 * math.pi / 180
        raw = [max(-32768, min(32767, round(v/accel_scale))) for v in accel]
        raw += [max(-32768, min(32767, round(v/gyro_scale))) for v in gyro]
        wire = frame(4, struct.pack("<9h", *raw, 0, 0, 0))
        for record in self.state.ingest(wire, int(round(now_ms*1e6)), 0):
            self.accept(record, now_ms)
        return self.packet(now_ms)


class ShadowTests(unittest.TestCase):
    def test_shared_source_names_and_immutable_unqualified_contract(self):
        header = (ROOT / "hexapod-server/include/sensors/imu_source.hpp").read_text()
        for source in ImuSourceKind:
            self.assertIn('"' + source.value + '"', header)
        packet = Source().sample()
        sample = source_sample_from_observer(packet, 1000)
        self.assertEqual(sample.identity.kind, ImuSourceKind.RECORDED)
        self.assertFalse(sample.qualified_for_control)
        self.assertEqual(sample.frame, "sensor_unmapped")
        with self.assertRaises(FrozenInstanceError): sample.qualified_for_control = True
        self.assertTrue(sample.recent(1199))
        self.assertFalse(sample.recent(1200))
        self.assertFalse(sample.recent(999))
        self.assertFalse(sample.recent(float("nan")))
        live = source_sample_from_observer(Source("live_unqualified").sample(), 1000)
        self.assertEqual(live.identity.kind, ImuSourceKind.PHYSICAL_UNQUALIFIED)

    def test_bad_identity_frames_qualification_wire_and_age_rejected(self):
        packet = Source().sample()
        bad_fields = {"qualified_for_control": True, "frame": "server_body", "peer_authenticated": False,
                      "source_stream_id": "old", "source_epoch": 0, "sensor_id": "../imu", "schema_version": True,
                      "provenance": "physics_simulation", "imu_raw_values": [1]*9,
                      "imu_raw_age_upper_ms": 200, "imu_raw_frame_sequence": 999,
                      "imu_raw_wire_hex": "7e", "imu_raw_state": "stale"}
        for key, value in bad_fields.items():
            with self.subTest(key=key), self.assertRaises(ValueError):
                source_sample_from_observer({**packet, key: value}, 1000)

    def test_signed_gyro_integrates_relative_yaw_without_vendor_angles(self):
        source, shadow = Source(), ImuShadowEstimator()
        packet = source.sample(1000, gyro=(0, 0, -0.2))
        first = shadow.observe(packet, 1000)
        actual_rate = packet["imu_raw_values"][5]
        for now in range(1050, 2001, 50):
            packet = source.sample(now, gyro=(0, 0, -0.2))
            packet["imu_euler_values"] = [100, 100, 100]  # Never fused with raw.
            result = shadow.observe(packet, now)
        self.assertTrue(result["estimate_available"])
        self.assertFalse(result["qualified_for_control"])
        self.assertEqual(result["source_kind"], "recorded")
        self.assertAlmostEqual(result["roll_pitch_yaw_rad"][2], actual_rate, places=6)
        self.assertEqual(first["roll_pitch_yaw_rad"][2], 0)
        self.assertAlmostEqual(math.hypot(*result["quaternion_wxyz"]), 1)

    def test_static_tilt_and_explicit_assumed_mounting(self):
        source = Source()
        pitch = 0.35
        packet = source.sample(accel=(-9.80665*math.sin(pitch), 0, 9.80665*math.cos(pitch)))
        result = ImuShadowEstimator().observe(packet, 1000)
        self.assertAlmostEqual(result["roll_pitch_yaw_rad"][1], pitch, delta=0.001)
        mount = (math.sqrt(0.5), 0, 0, math.sqrt(0.5))
        source = Source()
        shadow = ImuShadowEstimator(mount)
        shadow.observe(source.sample(1000), 1000)
        result = shadow.observe(source.sample(1050, gyro=(0.2, 0, 0)), 1050)
        self.assertEqual(result["estimate_frame"], "server_body_assumed")
        self.assertFalse(result["mounting_verified"])
        self.assertGreater(result["roll_pitch_yaw_rad"][1], 0.005)
        self.assertAlmostEqual(result["roll_pitch_yaw_rad"][0], 0, places=6)

    def test_antipodal_and_mounting_validation(self):
        result = ImuShadowEstimator().observe(Source().sample(accel=(0, 0, -9.80665)), 1000)
        self.assertTrue(result["estimate_available"])
        self.assertTrue(all(math.isfinite(v) for v in result["quaternion_wxyz"]))
        for mount in ((0, 0, 0, 0), (2, 0, 0, 0), (1, 0, 0), (float("nan"), 0, 0, 0)):
            with self.assertRaises(ValueError): ImuShadowEstimator(mount)
        for tau in (0, float("nan"), float("inf"), 61):
            with self.assertRaises(ValueError): ImuShadowEstimator(tilt_tau_s=tau)

    def test_repeated_frame_does_not_integrate_or_rejuvenate(self):
        source, shadow = Source(), ImuShadowEstimator()
        shadow.observe(source.sample(1000, gyro=(0, 0, 1)), 1000)
        result = shadow.observe(source.packet(1100), 1100)
        self.assertEqual(result["roll_pitch_yaw_rad"][2], 0)
        # Even a fabricated newer age bound does not replace the first receipt.
        replayed = source.packet(1150)
        replayed["imu_raw_age_upper_ms"] = 0
        shadow.observe(replayed, 1150)
        result = shadow.snapshot(1200)
        self.assertFalse(result["estimate_available"])
        self.assertNotIn("quaternion_wxyz", result)

    def test_same_frame_cannot_change_values_even_with_matching_new_wire(self):
        source, shadow = Source(), ImuShadowEstimator()
        first = source.sample()
        shadow.observe(first, 1000)
        changed = source.sample(1050, gyro=(1, 0, 0))
        changed["imu_raw_frame_sequence"] = first["imu_raw_frame_sequence"]
        result = shadow.observe(changed, 1050)
        self.assertFalse(result["estimate_available"])
        self.assertEqual(result["reason"], "cached_frame_rewritten")

    def test_disconnect_invalid_and_clock_regression_clear_estimate(self):
        for mutation in ({"transport_state": "disconnected", "peer_authenticated": False},
                         {"imu_raw_state": "invalid"}):
            shadow, source = ImuShadowEstimator(), Source()
            packet = source.sample()
            shadow.observe(packet, 1000)
            result = shadow.observe({**packet, **mutation}, 1050)
            self.assertFalse(result["estimate_available"])
            self.assertNotIn("quaternion_wxyz", result)
        shadow, source = ImuShadowEstimator(), Source()
        packet = source.sample()
        shadow.observe(packet, 1000)
        result = shadow.observe(packet, 999)
        self.assertEqual(result["reason"], "clock_regression")
        self.assertFalse(result["estimate_available"])

    def test_epoch_stream_restart_and_retired_source(self):
        source, shadow = Source(), ImuShadowEstimator()
        old = source.sample()
        shadow.observe(old, 1000)
        shadow.observe(source.sample(1050, gyro=(0, 0, 1)), 1050)
        changed = source.sample(1100)
        changed["source_epoch"] += 1
        result = shadow.observe(changed, 1100)
        self.assertEqual(result["roll_pitch_yaw_rad"][2], 0)
        result = shadow.observe({**old, "imu_raw_age_upper_ms": 0}, 1150)
        self.assertFalse(result["estimate_available"])
        replacement = Source()
        shadow.observe(replacement.sample(1200), 1200)
        result = shadow.observe({**changed, "imu_raw_age_upper_ms": 0}, 1250)
        self.assertEqual(result["reason"], "retired_source_rejected")
        self.assertFalse(result["estimate_available"])

    def test_long_gap_does_not_integrate_old_rate(self):
        source, shadow = Source(), ImuShadowEstimator()
        shadow.observe(source.sample(1000, gyro=(0, 0, 1)), 1000)
        result = shadow.observe(source.sample(1500, gyro=(0, 0, 1)), 1500)
        self.assertEqual(result["reason"], "integration_gap")
        self.assertFalse(result["estimate_available"])
        result = shadow.observe(source.sample(1550), 1550)
        self.assertTrue(result["estimate_available"])
        self.assertEqual(result["roll_pitch_yaw_rad"][2], 0)

    def test_acceleration_is_not_blindly_treated_as_gravity(self):
        source, shadow = Source(), ImuShadowEstimator()
        result = shadow.observe(source.sample(1000, accel=(0, 0, 19.6133)), 1000)
        self.assertFalse(result["estimate_available"])
        shadow.observe(source.sample(1050), 1050)
        result = shadow.observe(source.sample(1100, accel=(0, 0, 19.6133), gyro=(0, 0, 1)), 1100)
        self.assertTrue(result["estimate_available"])
        self.assertFalse(result["gravity_correction_applied"])
        self.assertGreater(result["roll_pitch_yaw_rad"][2], 0.04)

    def test_observer_shadow_cli_is_opt_in_and_bounded(self):
        from observe_imu_server import options
        with tempfile.NamedTemporaryFile() as key:
            os.chmod(key.name, 0o600)
            args = ["--sensor-ca", "NONE", "--sensor-cert", "NONE", "--server-cert", "NONE", "--server-key", key.name]
            self.assertFalse(options(args).shadow_jsonl)
            self.assertTrue(options(args + ["--shadow-jsonl"]).shadow_jsonl)
            for flags in (["--shadow-tilt-tau-s", "0.5"], ["--shadow-jsonl", "--shadow-tilt-tau-s", "nan"],
                          ["--shadow-jsonl", "--shadow-mounting-quaternion", "0", "0", "0", "0"]):
                result = subprocess.run([sys.executable, str(ROOT / "hexapod-server/tools/observe_imu_server.py"), *args, *flags],
                                        capture_output=True, text=True, timeout=3)
                self.assertEqual(result.returncode, 2)
                self.assertEqual(result.stdout, "")


class ShadowTransportTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="imu-shadow-test-")
        self.folder = Path(self.temp.name)
        self.cert, self.key = certificate(self.folder, "test-shadow", "openssl")
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.1", 0))
        self.children = []
        self.log = tempfile.TemporaryFile(mode="w+")
        self.output = tempfile.TemporaryFile(mode="w+")

    def tearDown(self):
        for child in self.children:
            if child.poll() is None: child.terminate()
        for child in self.children:
            try: child.wait(timeout=2)
            except subprocess.TimeoutExpired: child.kill(); child.wait(timeout=2)
            for stream in (child.stdin, child.stdout):
                if stream: stream.close()
        self.udp.close(); self.log.close(); self.output.close(); self.temp.cleanup()

    def launch(self, blocked=False):
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0)); port = reservation.getsockname()[1]
        observer = subprocess.Popen([sys.executable, str(ROOT / "hexapod-server/tools/observe_imu_server.py"),
            "--port", str(port), "--visualiser-port", str(self.udp.getsockname()[1]),
            "--server-cert", str(self.cert), "--server-key", str(self.key),
            "--sensor-ca", str(self.cert), "--sensor-cert", str(self.cert), "--shadow-jsonl", "--poll-ms", "10"],
            stdout=subprocess.PIPE if blocked else self.output, stderr=self.log)
        self.children.append(observer)
        self.packet(lambda p: p["transport_state"] == "listening")
        sender = subprocess.Popen([sys.executable, str(ROOT / "hexapod-pi-bridge/tools/stream_imu_tls.py"),
            "--server-host", "127.0.0.1", "--port", str(port), "--server-ca", str(self.cert),
            "--sensor-cert", str(self.cert), "--sensor-key", str(self.key), "--reconnect-ms", "30"],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=self.log)
        self.children.append(sender)
        source = Source()
        # Acquisition timestamps must belong to the ACTUAL same-host clock here.
        acquisition = Acquisition("test-only", 200_000_000)
        now = time.monotonic_ns()
        records = [acquisition.record("startup", now, 0), acquisition.connect(now+1, 0, {})]
        raw = frame(4, struct.pack("<9h", 0, 0, 2048, 0, 0, -100, 0, 0, 0))
        records.extend(acquisition.ingest(raw, time.monotonic_ns(), 0))
        for record in records:
            sender.stdin.write((json.dumps({**record, "provenance": source.provenance}) + "\n").encode())
        sender.stdin.flush()
        self.packet(lambda p: p["fresh_mask"] == 1)
        return observer, sender

    def packet(self, predicate, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if select.select([self.udp], [], [], 0.05)[0]:
                packet = json.loads(self.udp.recv(8192))
                if predicate(packet): return packet
        self.fail("expected observer packet not received")

    def records(self):
        self.output.seek(0)
        data = self.output.read(131072)
        return [json.loads(line) for line in data.splitlines() if line.endswith("}")]

    def test_actual_authenticated_recorded_shadow_then_stale_and_eof(self):
        observer, sender = self.launch()
        deadline = time.monotonic() + 1
        records = []
        while time.monotonic() < deadline:
            records = self.records()
            if any(r["estimate_available"] for r in records): break
            time.sleep(0.01)
        available = next(r for r in records if r["estimate_available"])
        self.assertEqual(available["source_kind"], "recorded")
        self.assertFalse(available["qualified_for_control"])
        self.assertEqual(available["estimate_frame"], "sensor_unmapped")
        self.assertTrue(available["observer_peer_authenticated_report"])
        self.packet(lambda p: p["imu_raw_state"] == "stale")
        sender.stdin.close()
        self.packet(lambda p: p["imu_raw_state"] == "disconnected" and p["peer_authenticated"])
        observer.terminate(); self.assertEqual(observer.wait(timeout=2), 0)
        records = self.records()
        self.assertTrue(all(r["type"] == "imu_shadow" and r["shadow_only"] and not r["qualified_for_control"] for r in records))
        self.assertFalse(records[-1]["estimate_available"])
        self.assertNotIn("quaternion_wxyz", records[-1])

    def test_blocked_output_does_not_block_polling_or_shutdown(self):
        observer, _ = self.launch(blocked=True)
        self.packet(lambda p: p["imu_raw_state"] == "stale")
        # Read no stdout. Its pipe fills while the independent bounded writer
        # drops queued records; TLS and display polling must continue.
        deadline = time.monotonic() + 0.5
        count = 0
        while time.monotonic() < deadline:
            self.packet(lambda p: p["peer_authenticated"]); count += 1
        self.assertGreater(count, 10)
        observer.terminate()
        self.assertEqual(observer.wait(timeout=2), 0)

    def test_broken_shadow_output_stops_observer_cleanly(self):
        observer, _ = self.launch(blocked=True)
        observer.stdout.close()
        self.assertEqual(observer.wait(timeout=2), 1)


if __name__ == "__main__":
    unittest.main()
