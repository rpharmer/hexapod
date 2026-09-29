"""Observe-only protocol and real TLS/UDP processes; no physical hardware."""
import copy
import hashlib
import io
import json
import os
from pathlib import Path
import select
import signal
import socket
import ssl
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import uuid

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "hexapod-pi-bridge/tools"
sys.path[:0] = [str(TOOLS), str(ROOT / "hexapod-common/python")]
from imu_observation import (CHANNELS, MAX_MESSAGE, Observer, SourceCache, decoded_sample,
                             private_key, receive_message, send_message, strict_json)
from read_imu_linux import Acquisition
from stream_imu_tls import input_loop, response_for
from test_bridge import certificate


def frame(kind, payload):
    body = bytes((0x7e, 0x23, len(payload) + 5, kind)) + payload
    return body + bytes((sum(body) & 255,))


RAW = frame(4, struct.pack("<9h", 0, 0, 2048, 0, 0, -100, 1, 2, 3))
QUAT = frame(0x16, struct.pack("<4f", 0.9983124, 0, 0, 0))
EULER = frame(0x26, struct.pack("<3f", 0.1, 0.2, -0.3))
INERTIAL = RAW + QUAT + EULER


def source_records(now=10_000_000):
    state = Acquisition("/dev/serial/by-id/test", 200_000_000)
    records = [state.record("startup", now - 2, 0), state.connect(now - 1, 0, {})]
    records.extend(state.ingest(INERTIAL, now, 0))
    return state, records


def request():
    return {"schema_version": 1, "type": "imu_observation_request",
            "session_id": uuid.uuid4().hex, "request_id": uuid.uuid4().hex}


class ProtocolTests(unittest.TestCase):
    def cache(self):
        cache = SourceCache()
        state, records = source_records()
        for record in records:
            cache.accept(record, 10_000_000)
        return cache, state

    def response(self, cache, now=10_000_000):
        poll = request()
        response = {**poll, "type": "imu_observation_response", "sensor_id": "imu",
                    "snapshot": cache.snapshot(now)}
        return poll, response

    def test_age_bound_uses_round_trip_not_wall_clocks_or_receive_time_alone(self):
        cache, _ = self.cache()
        poll, response = self.response(cache, 110_000_000)
        observer = Observer("imu")
        packet = observer.validate(poll, response, 99)
        self.assertEqual(packet["fresh_mask"], 7)
        self.assertEqual(packet["imu_raw_age_upper_ms"], 199)
        self.assertFalse(packet["qualified_for_control"])
        self.assertAlmostEqual(packet["imu_quaternion_values"][0], 0.9983124, places=7)
        packet = observer.validate(poll, response, 100)
        self.assertEqual(packet["fresh_mask"], 0)
        self.assertEqual(packet["imu_raw_state"], "stale")
        self.assertLess(packet["imu_raw_values"][5], 0)
        # Untrusted JSON field order cannot permute the wire's physical axes.
        sample = response["snapshot"]["channels"]["0x04"]["sample"]
        sample["values"] = dict(reversed(list(sample["values"].items())))
        reordered = observer.validate(poll, response, 100)
        self.assertEqual(reordered["imu_raw_values"], packet["imu_raw_values"])

    def test_epoch_disconnect_eof_and_source_restart_clear_samples(self):
        cache, state = self.cache()
        cache.accept(state.disconnect(20_000_000, 0, "unplug"), 20_000_000)
        self.assertTrue(all(c["sample"] is None for c in cache.snapshot()["channels"].values()))
        cache.accept(state.connect(21_000_000, 0, {}), 21_000_000)
        self.assertEqual(cache.snapshot()["epoch"], 2)
        poll, response = self.response(cache)
        self.assertEqual(Observer("imu").validate(poll, response, 1)["fresh_mask"], 0)
        cache.end()
        self.assertFalse(cache.snapshot()["connected"])
        new_state, records = source_records(30_000_000)
        for record in records:
            cache.accept(record, 30_000_000)
        self.assertEqual(cache.snapshot()["stream_id"], new_state.stream_id)
        with self.assertRaises(ValueError):
            cache.accept(state.connect(31_000_000, 0, {}), 31_000_000)

    def test_lost_invalid_frame_is_not_hidden_by_old_valid_sample(self):
        cache, state = self.cache()
        zero = frame(0x16, struct.pack("<4f", 0, 0, 0, 0))
        state.ingest(zero, 20_000_000, 0)  # Deliberately drop this output record.
        status = state.status(21_000_000, 0, {})
        cache.accept(status, 21_000_000)
        poll, response = self.response(cache, 21_000_000)
        packet = Observer("imu").validate(poll, response, 1)
        self.assertEqual(packet["imu_quaternion_state"], "invalid")
        self.assertNotIn("imu_quaternion_values", packet)
        self.assertEqual(packet["source_record_gaps"], 1)
        self.assertEqual(packet["fresh_mask"], 5)

    def test_nonce_version_identity_mapping_and_order_rejections_are_transactional(self):
        cache, _ = self.cache()
        poll, response = self.response(cache)
        observer = Observer("imu")
        for key, value in (("request_id", uuid.uuid4().hex), ("session_id", uuid.uuid4().hex),
                           ("schema_version", 2), ("schema_version", True), ("sensor_id", "other")):
            bad = {**response, key: value}
            with self.assertRaises(ValueError):
                observer.validate(poll, bad, 1)
            self.assertIsNone(observer.last_source)
        for mutator in (
            lambda s: s.update(qualified_for_control=True),
            lambda s: s.update(frame="body"),
            lambda s: s["channels"].pop("0x32"),
            lambda s: s["channels"]["0x04"]["sample"].update(receipt_age_ms=-1),
            lambda s: s["channels"]["0x04"]["sample"].update(wire_hex=QUAT.hex()),
            lambda s: s["channels"]["0x16"]["sample"]["values"].update(quat_w=1),
            lambda s: s["channels"]["0x26"]["sample"].update(frame_sequence=True),
        ):
            bad = copy.deepcopy(response)
            mutator(bad["snapshot"])
            with self.assertRaises(ValueError):
                observer.validate(poll, bad, 1)
            self.assertIsNone(observer.last_source)
        observer.validate(poll, response, 1)
        bad = copy.deepcopy(response)
        bad["snapshot"]["record_sequence"] -= 1
        with self.assertRaises(ValueError):
            observer.validate(poll, bad, 1)

    def test_future_source_clock_reordered_records_and_invalid_source_fail_closed(self):
        cache, state = self.cache()
        duplicate = state.status(11_000_000, 0, {})
        with self.assertRaises(ValueError):
            cache.accept(duplicate, 10_000_000)
        cache.accept(duplicate, 11_000_000)
        with self.assertRaises(ValueError):
            cache.accept(duplicate, 11_000_000)
        failed = threading.Event()
        input_loop(io.BytesIO(b'{"record":"unsafe"}\n'), cache, failed)
        self.assertTrue(failed.is_set())
        self.assertFalse(cache.snapshot()["connected"])
        self.assertEqual(cache.snapshot()["reason"], "invalid_source_record")
        for data in (b"x" * (MAX_MESSAGE + 1), b'{"unfinished":1}'):
            failed.clear()
            input_loop(io.BytesIO(data), cache, failed)
            self.assertTrue(failed.is_set())

    def test_closed_epoch_and_cross_channel_frame_order_cannot_be_reused(self):
        cache, state = self.cache()
        reordered = state.ingest(RAW, 20_000_000, 0)[0]
        reordered["frame_sequence"] = 2
        with self.assertRaises(ValueError):
            cache.accept(reordered, 20_000_000)
        cache, state = self.cache()
        cache.accept(state.disconnect(20_000_000, 0, "lost"), 20_000_000)
        resurrected = state.record("sample", 21_000_000, 0, kind="0x04", wire_hex=RAW.hex(),
                                   values=decoded_sample("0x04", RAW.hex())["values"], invalid_reason=None, frame_sequence=4)
        with self.assertRaises(ValueError):
            cache.accept(resurrected, 21_000_000)

    def test_strict_framing_duplicates_nonfinite_deadline_and_maximum(self):
        for wire in (b'{"x":1,"x":2}', b'{"x":NaN}', b'{"x":1e999}', b'[]', b"x" * (MAX_MESSAGE + 1)):
            with self.assertRaises(ValueError):
                strict_json(wire)
        for declared in (0, MAX_MESSAGE + 1):
            a, b = socket.socketpair()
            try:
                a.sendall(struct.pack("!I", declared))
                with self.assertRaises(ValueError):
                    receive_message(b, time.monotonic() + 0.1)
            finally:
                a.close()
                b.close()
        a, b = socket.socketpair()
        try:
            send_message(a, {"frame": "sensor_unmapped"}, time.monotonic() + 1)
            self.assertEqual(receive_message(b, time.monotonic() + 1), {"frame": "sensor_unmapped"})
            a.sendall(struct.pack("!I", 100) + b"{")
            with self.assertRaises(TimeoutError):
                receive_message(b, time.monotonic() + 0.02)
        finally:
            a.close()
            b.close()

    def test_recorded_provenance_and_unrelated_diagnostics_never_become_control(self):
        cache = SourceCache()
        state, records = source_records()
        for record in records:
            cache.accept({**record, "provenance": "recorded"}, 10_000_000)
        diagnostic = state.record("diagnostic", 300_000_000, 0, kind="0x81", values={})
        cache.accept({**diagnostic, "provenance": "recorded"}, 300_000_000)
        poll, response = self.response(cache, 300_000_000)
        packet = Observer("imu").validate(poll, response, 0)
        self.assertEqual(packet["provenance"], "recorded")
        self.assertEqual(packet["fresh_mask"], 0)
        self.assertFalse(packet["qualified_for_control"])

    def test_key_permissions_and_cli_reject_unsafe_values_without_network(self):
        with tempfile.NamedTemporaryFile() as key:
            os.chmod(key.name, 0o600)
            private_key(key.name)
            os.chmod(key.name, 0o640)
            with self.assertRaises(ValueError):
                private_key(key.name)
            os.chmod(key.name, 0o700)
            with self.assertRaises(ValueError):
                private_key(key.name)
            os.chmod(key.name, 0o400)
            private_key(key.name)
        with self.assertRaises(ValueError):
            private_key(tempfile.gettempdir())
        with tempfile.NamedTemporaryFile() as key:
            base = ["--server-host", "127.0.0.1", "--server-ca", "NONE", "--sensor-cert", "NONE",
                    "--sensor-key", key.name]
            for invalid in (["--port", "0"], ["--timeout-ms", "0"], ["--reconnect-ms", "0"],
                            ["--sensor-id", "../bad"], ["--server-host", "localhost"], ["--apply-calibration"]):
                result = subprocess.run([sys.executable, str(TOOLS / "stream_imu_tls.py"), *base, *invalid],
                                        capture_output=True, text=True, timeout=2)
                self.assertEqual(result.returncode, 2)
                self.assertEqual(result.stdout, "")

    def test_replay_validation_provenance_schedule_and_input_preservation(self):
        with tempfile.TemporaryDirectory() as folder:
            capture = Path(folder) / "recorded.jsonl"
            records = [{"schema_version": 1, "record": "header", "mode": "read-only"},
                       {"record": "chunk", "elapsed_ns": 1_000_000, "hex": INERTIAL.hex()},
                       {"record": "chunk", "elapsed_ns": 10_000_000, "hex": INERTIAL.hex()},
                       {"record": "end", "elapsed_ns": 20_000_000}]
            capture.write_text("\n".join(map(json.dumps, records)) + "\n")
            checksum = hashlib.sha256(capture.read_bytes()).hexdigest()
            result = subprocess.run([sys.executable, str(TOOLS / "replay_imu_capture.py"), str(capture)],
                                    capture_output=True, text=True, timeout=2)
            self.assertEqual(result.returncode, 0, result.stderr)
            played = [json.loads(line) for line in result.stdout.splitlines()]
            self.assertTrue(all(r["provenance"] == "recorded" and not r["qualified_for_control"] for r in played))
            self.assertEqual(played[0]["capture_sha256"], checksum)
            self.assertEqual(len([r for r in played if r["record"] == "sample"]), 6)
            self.assertEqual(played[-1]["event"], "disconnected")
            self.assertEqual(hashlib.sha256(capture.read_bytes()).hexdigest(), checksum)
            for bad in (records[:-1], [records[0], records[2], records[1], records[3]]):
                invalid = Path(folder) / "invalid.jsonl"
                invalid.write_text("\n".join(map(json.dumps, bad)) + "\n")
                result = subprocess.run([sys.executable, str(TOOLS / "replay_imu_capture.py"), str(invalid)],
                                        capture_output=True, text=True, timeout=2)
                self.assertEqual(result.returncode, 1)
                self.assertEqual(result.stdout, "")


class PreviewTests(unittest.TestCase):
    def test_recorded_launcher_transport_eof_checksum_and_cleanup(self):
        with tempfile.TemporaryDirectory() as folder:
            capture = Path(folder) / "preview.jsonl"
            samples = INERTIAL + frame(0x32, struct.pack("<4f", 0.01, 24, 101000, 101001))
            records = [{"schema_version": 1, "record": "header", "mode": "read-only"}]
            records.extend({"record": "chunk", "elapsed_ns": i * 10_000_000, "hex": samples.hex()}
                           for i in range(1, 61))
            records.append({"record": "end", "elapsed_ns": 650_000_000})
            capture.write_text("\n".join(map(json.dumps, records)) + "\n")
            checksum = hashlib.sha256(capture.read_bytes()).hexdigest()
            command = [sys.executable, str(ROOT / "scripts/preview_imu_recording.py"), str(capture),
                       "--no-window", "--duration-s", "1.5"]
            env = {**os.environ, "TMPDIR": folder}
            shadow_output = Path(folder) / "shadow.jsonl"
            result = subprocess.run(command + ["--shadow-output", str(shadow_output)], env=env,
                                    capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)
            summary = json.loads(result.stdout.splitlines()[-1])
            self.assertEqual(summary["observed_fresh_mask"], 15)
            self.assertTrue(summary["recorded_end_seen"])
            self.assertTrue(summary["capture_unchanged"])
            self.assertFalse(summary["qualified_for_control"])
            self.assertGreater(summary["recorded_packets"], 5)
            self.assertEqual(hashlib.sha256(capture.read_bytes()).hexdigest(), checksum)
            self.assertEqual(list(Path(folder).glob("hexapod-imu-preview-*")), [])
            estimates = [json.loads(line) for line in shadow_output.read_text().splitlines()]
            self.assertTrue(any(r["estimate_available"] for r in estimates))
            self.assertTrue(all(r["shadow_only"] and not r["qualified_for_control"] for r in estimates))
            self.assertFalse(estimates[-1]["estimate_available"])
            self.assertEqual(shadow_output.stat().st_mode & 0o777, 0o600)
            blocked = subprocess.run(command + ["--shadow-output", str(shadow_output)], env=env,
                                     capture_output=True, text=True, timeout=3)
            self.assertEqual(blocked.returncode, 2)
            # Early termination must also stop/wait children and remove disposable keys.
            proc = subprocess.Popen(command[:-1] + ["30"], env=env, stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE, text=True)
            try:
                self.assertTrue(select.select([proc.stdout], [], [], 5)[0])
                self.assertIn("RECORDED IMU PREVIEW", proc.stdout.readline())
                proc.terminate()
                _, errors = proc.communicate(timeout=5)
                self.assertEqual(proc.returncode, 0, errors)
                self.assertEqual(list(Path(folder).glob("hexapod-imu-preview-*")), [])
            finally:
                if proc.poll() is None:
                    proc.kill(); proc.communicate(timeout=5)

    def test_launcher_bad_cli_or_capture_has_no_preview_side_effects(self):
        with tempfile.TemporaryDirectory() as folder:
            capture = Path(folder) / "invalid.jsonl"
            records = [{"schema_version": 1, "record": "header", "mode": "read-only"},
                       {"record": "chunk", "elapsed_ns": 20_000_000, "hex": INERTIAL.hex()},
                       {"record": "chunk", "elapsed_ns": 10_000_000, "hex": INERTIAL.hex()},
                       {"record": "end", "elapsed_ns": 30_000_000}]
            capture.write_text("\n".join(map(json.dumps, records)) + "\n")
            command = [sys.executable, str(ROOT / "scripts/preview_imu_recording.py"), str(capture), "--no-window"]
            for flags in ([], ["--duration-s", "nan"], ["--duration-s", "0"], ["--unknown"]):
                result = subprocess.run(command + flags, env={**os.environ, "TMPDIR": folder},
                                        capture_output=True, text=True, timeout=3)
                self.assertNotEqual(result.returncode, 0)
                self.assertEqual(result.stdout, "")
                self.assertEqual(list(Path(folder).glob("hexapod-imu-preview-*")), [])


class TlsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="imu-observer-test-")
        cls.folder = Path(cls.temp.name)
        cls.cert, cls.key = certificate(cls.folder, "trusted", "openssl")
        cls.other_cert, cls.other_key = certificate(cls.folder, "other", "openssl")
        cls.wrong_cert, cls.wrong_key = certificate(cls.folder, "untrusted", "openssl")
        cls.ca = cls.folder / "sensor-ca.pem"
        # Test-only: two trusted roots, only one exact leaf is permitted.
        cls.ca.write_text(cls.cert.read_text() + cls.other_cert.read_text())

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def setUp(self):
        self.processes, self.files = [], []
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.1", 0))
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            self.port = sock.getsockname()[1]
        self.log = tempfile.TemporaryFile(mode="w+")
        self.files.append(self.log)
        self.server = subprocess.Popen([sys.executable, str(ROOT / "hexapod-server/tools/observe_imu_server.py"),
            "--port", str(self.port), "--sensor-ca", str(self.ca), "--sensor-cert", str(self.cert),
            "--server-cert", str(self.cert), "--server-key", str(self.key),
            "--visualiser-port", str(self.udp.getsockname()[1]), "--poll-ms", "20"],
            stdout=self.log, stderr=self.log)
        self.processes.append(self.server)
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            self.log.seek(0)
            if "listening=" in self.log.read():
                break
            self.assertIsNone(self.server.poll())
            time.sleep(0.01)
        else:
            self.fail("observer did not start")

    def tearDown(self):
        for process in reversed(self.processes):
            if process.poll() is None:
                process.send_signal(signal.SIGTERM)
            try:
                process.wait(2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(2)
            if process.stdin:
                process.stdin.close()
        for stream in self.files:
            stream.close()
        self.udp.close()

    def packet(self, predicate, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if select.select([self.udp], [], [], 0.05)[0]:
                packet = json.loads(self.udp.recv(8192))
                if predicate(packet):
                    return packet
        self.fail("expected observation packet did not arrive")

    def sender(self, host="127.0.0.1", cert=None, key=None):
        log = tempfile.TemporaryFile(mode="w+")
        self.files.append(log)
        process = subprocess.Popen([sys.executable, str(TOOLS / "stream_imu_tls.py"), "--server-host", host,
            "--port", str(self.port), "--server-ca", str(self.cert), "--sensor-cert", str(cert or self.cert),
            "--sensor-key", str(key or self.key), "--reconnect-ms", "30"],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=log)
        self.processes.append(process)
        return process

    def write_records(self, process, records):
        for record in records:
            process.stdin.write((json.dumps(record, allow_nan=False) + "\n").encode())
        process.stdin.flush()

    def tls_peer(self, cert=None, key=None, no_cert=False):
        context = ssl.create_default_context(cafile=str(self.cert))
        if not no_cert:
            context.load_cert_chain(str(cert or self.cert), str(key or self.key))
        return context.wrap_socket(socket.create_connection(("127.0.0.1", self.port), 1), server_hostname="127.0.0.1")

    def test_actual_sender_fresh_stale_invalid_unplug_reconnect_and_eof(self):
        process = self.sender()
        state, records = source_records(time.monotonic_ns())
        self.write_records(process, [{**r, "provenance": "recorded"} for r in records])
        fresh = self.packet(lambda p: p["fresh_mask"] == 7)
        self.assertEqual(fresh["provenance"], "recorded")
        self.assertTrue(fresh["peer_authenticated"])
        self.assertFalse(fresh["qualified_for_control"])
        validator = os.environ.get("HEXAPOD_IMU_VIZ_VALIDATOR")
        if validator:
            result = subprocess.run([validator, "--validate-stdin"], input=json.dumps(fresh, separators=(",", ":")),
                                    text=True, capture_output=True, timeout=2)
            self.assertEqual(result.returncode, 0, result.stderr)
        self.assertAlmostEqual(fresh["imu_quaternion_values"][0], 0.9983124, places=7)
        stale = self.packet(lambda p: p.get("imu_raw_state") == "stale")
        self.assertGreaterEqual(stale["imu_raw_age_upper_ms"], 200)
        invalid = state.ingest(frame(0x16, struct.pack("<4f", 0, 0, 0, 0)), time.monotonic_ns(), 0)
        self.write_records(process, [{**r, "provenance": "recorded"} for r in invalid])
        self.packet(lambda p: p["imu_quaternion_state"] == "invalid")
        disconnected = state.disconnect(time.monotonic_ns(), 0, "unplug")
        self.write_records(process, [{**disconnected, "provenance": "recorded"}])
        lost = self.packet(lambda p: p["transport_state"] == "connected" and p["imu_raw_state"] == "disconnected")
        self.assertNotIn("imu_raw_values", lost)
        self.write_records(process, [{**state.connect(time.monotonic_ns(), 0, {}), "provenance": "recorded"}])
        empty = self.packet(lambda p: p["source_epoch"] == 2)
        self.assertEqual(empty["fresh_mask"], 0)
        self.write_records(process, [{**r, "provenance": "recorded"} for r in state.ingest(INERTIAL, time.monotonic_ns(), 0)])
        self.packet(lambda p: p["fresh_mask"] == 7 and p["source_epoch"] == 2)
        process.stdin.close()
        self.packet(lambda p: p["source_epoch"] == 2 and p["imu_raw_state"] == "disconnected")
        process.send_signal(signal.SIGTERM)
        self.assertEqual(process.wait(2), 0)
        self.packet(lambda p: not p["peer_authenticated"])
        replacement = self.sender()
        empty = self.packet(lambda p: p["peer_authenticated"] and p["source_epoch"] == 0)
        self.assertEqual(empty["fresh_mask"], 0)
        self.assertNotIn("imu_raw_values", empty)
        _, records = source_records(time.monotonic_ns())
        self.write_records(replacement, records)
        newer = self.packet(lambda p: p["fresh_mask"] == 7)
        self.assertNotEqual(newer["source_stream_id"], fresh["source_stream_id"])

    def test_mutual_auth_pin_wrong_ca_and_server_hostname_rejection(self):
        for cert, key, missing in ((self.other_cert, self.other_key, False),
                                   (self.wrong_cert, self.wrong_key, False), (None, None, True)):
            try:
                with self.tls_peer(cert, key, no_cert=missing) as peer:
                    with self.assertRaises((OSError, EOFError)):
                        receive_message(peer, time.monotonic() + 1)
            except ssl.SSLError:
                pass
            rejected = self.packet(lambda p: p["transport_state"] == "rejected")
            self.assertFalse(rejected["peer_authenticated"])
            self.assertEqual(rejected["fresh_mask"], 0)
        context = ssl.create_default_context(cafile=str(self.cert))
        context.load_cert_chain(str(self.cert), str(self.key))
        with socket.create_connection(("127.0.0.1", self.port), 1) as raw:
            with self.assertRaises(ssl.SSLCertVerificationError):
                context.wrap_socket(raw, server_hostname="localhost")
        self.packet(lambda p: p["transport_state"] == "rejected")

    def test_fragmented_response_transit_age_and_wrong_nonce_fail_closed(self):
        with self.tls_peer() as peer:
            poll = receive_message(peer, time.monotonic() + 1)
            cache = SourceCache()
            _, records = source_records(time.monotonic_ns())
            for record in records:
                cache.accept(record)
            time.sleep(0.21)
            # Even a claimed zero source age cannot hide the request's RTT.
            response = response_for(poll, cache, "imu")
            for channel in response["snapshot"]["channels"].values():
                if channel["sample"]:
                    channel["sample"]["receipt_age_ms"] = 0
            wire = json.dumps(response).encode()
            prefix = struct.pack("!I", len(wire))
            peer.sendall(prefix[:2])
            peer.sendall(prefix[2:] + wire[:31])
            peer.sendall(wire[31:])
            packet = self.packet(lambda p: p["peer_authenticated"])
            self.assertGreaterEqual(packet["round_trip_ms"], 200)
            self.assertEqual(packet["fresh_mask"], 0)
            poll = receive_message(peer, time.monotonic() + 1)
            bad = response_for(poll, cache, "imu")
            bad["request_id"] = uuid.uuid4().hex
            send_message(peer, bad, time.monotonic() + 1)
            self.packet(lambda p: p["transport_state"] == "rejected")
        with self.tls_peer() as peer:
            receive_message(peer, time.monotonic() + 1)
            peer.sendall(struct.pack("!I", MAX_MESSAGE + 1))
            self.packet(lambda p: p["transport_state"] == "rejected")


if __name__ == "__main__":
    unittest.main()
