"""Linux IMU reader unit and real PTY tests; no physical sensor/device writes."""
import errno
import fcntl
import importlib.util
import json
import math
import os
from pathlib import Path
import pty
import select
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

TOOLS = Path(__file__).parents[1] / "tools"
sys.path.insert(0, str(TOOLS))
spec = importlib.util.spec_from_file_location("reader", TOOLS / "read_imu_linux.py")
reader = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reader)


def frame(kind, payload):
    body = bytes((0x7e, 0x23, len(payload) + 5, kind)) + payload
    return body + bytes((sum(body) & 255,))


RAW = frame(4, struct.pack("<9h", 0, 0, 2048, 0, 0, -100, 1, 2, 3))
QUAT = frame(0x16, struct.pack("<4f", 0.9983124, 0, 0, 0))
EULER = frame(0x26, struct.pack("<3f", 0, 0, 0))
BARO = frame(0x32, struct.pack("<4f", 0, 20, 100000, 100000))
INERTIAL = RAW + QUAT + EULER


class AcquisitionTests(unittest.TestCase):
    def new(self, barometer=False):
        state = reader.Acquisition("/dev/serial/by-id/bench", 200_000_000,
                                   expect_barometer=barometer)
        state.connect(1, 100, {"resolved_path": "/dev/ttyUSB0"})
        return state

    def test_freshness_is_independent_by_channel_and_never_control_qualification(self):
        state = self.new()
        self.assertEqual(state.status(2, 101, {})["inertial_stream"], "waiting")
        records = state.ingest(INERTIAL, 10, 200)
        self.assertEqual(len(records), 3)
        self.assertTrue(all(r["qualified_for_control"] is False for r in records))
        self.assertEqual(records[1]["wire_hex"], QUAT.hex())
        self.assertAlmostEqual(records[1]["values"]["quat_w"], 0.9983124, places=7)
        self.assertNotEqual(records[1]["values"]["quat_w"], 1)  # No normalisation.
        self.assertLess(records[0]["values"]["gyro_rad_s_z"], 0)
        status = state.status(11, 201, {})
        self.assertEqual(status["inertial_stream"], "fresh")
        self.assertEqual(status["channels"]["0x32"]["state"], "missing")
        state.ingest(RAW, 100_000_010, 300)
        status = state.status(200_000_010, 400, {})
        self.assertEqual(status["channels"]["0x04"]["state"], "fresh")
        self.assertEqual(status["channels"]["0x16"]["state"], "stale")
        self.assertEqual(status["inertial_stream"], "stale")
        state.ingest(QUAT + EULER, 200_000_011, 401)
        self.assertEqual(state.status(200_000_012, 402, {})["inertial_stream"], "fresh")

    def test_barometer_requirement_is_explicit_and_diagnostics_do_not_refresh(self):
        state = self.new(True)
        state.ingest(INERTIAL, 10, 100)
        self.assertEqual(state.status(11, 101, {})["inertial_stream"], "waiting")
        state.ingest(BARO, 12, 102)
        self.assertEqual(state.status(13, 103, {})["inertial_stream"], "fresh")
        diagnostic = frame(1, b"\x01\x00\x00") + frame(0x81, b"\x71\x01")
        records = state.ingest(diagnostic, 300_000_000, 104)
        self.assertTrue(all(r["record"] == "diagnostic" for r in records))
        self.assertEqual(state.status(300_000_001, 105, {})["inertial_stream"], "stale")

    def test_invalid_nonfinite_and_zero_quaternion_invalidate_only_their_channel(self):
        state = self.new()
        state.ingest(INERTIAL, 10, 100)
        zero = frame(0x16, struct.pack("<4f", 0, 0, 0, 0))
        result = state.ingest(zero, 20, 200)[0]
        self.assertEqual(result["invalid_reason"], "zero_quaternion")
        self.assertIsNone(result["values"])
        self.assertEqual(state.status(21, 201, {})["inertial_stream"], "invalid")
        invalid = frame(0x26, struct.pack("<3f", float("nan"), 0, 0))
        result = state.ingest(EULER + invalid, 22, 202)
        self.assertEqual([r["record"] for r in result], ["sample", "invalid_frame"])
        self.assertEqual(state.status(23, 203, {})["channels"]["0x26"]["state"], "invalid")
        result = state.ingest(invalid + EULER + QUAT, 24, 204)
        self.assertEqual([r["record"] for r in result], ["invalid_frame", "sample", "sample"])
        self.assertEqual(state.status(25, 205, {})["inertial_stream"], "fresh")
        for record in result:
            json.dumps(record, allow_nan=False)

    def test_ascii_corrupt_unknown_and_partial_frames_never_refresh_channels(self):
        state = self.new()
        state.ingest(INERTIAL, 10, 100)
        bad = RAW[:-1] + bytes((RAW[-1] ^ 1,))
        self.assertEqual(state.ingest(b"euler: 1,2,3\r\n" + bad + frame(0xf0, b"x"), 20, 200), [])
        self.assertEqual(state.status(300_000_000, 201, {})["inertial_stream"], "stale")
        counts = state.decoder.counts
        self.assertEqual(counts["checksum_errors"], 1)
        self.assertEqual(counts["unknown_frames"], 1)
        state.ingest(RAW[:-1], 300_000_001, 202)
        self.assertEqual(len(state.decoder.buffer), len(RAW) - 1)
        event = state.disconnect(300_000_002, 203, "unplug")
        self.assertEqual(event["discarded_partial_bytes"], len(RAW) - 1)
        self.assertEqual(state.channels, {})
        state.connect(300_000_003, 204, {})
        self.assertEqual(state.ingest(RAW[-1:], 300_000_004, 205), [])
        result = state.ingest(INERTIAL, 300_000_005, 206)
        self.assertEqual([r["epoch"] for r in result], [2, 2, 2])
        self.assertEqual([r["frame_sequence"] for r in result], [1, 2, 3])
        self.assertEqual(state.status(300_000_006, 207, {})["decoder_counts"]["checksum_errors"], 1)
        with self.assertRaises(ValueError):
            state.connect(300_000_007, 208, {})

    def test_clock_jumps_stream_identity_and_sequence_are_explicit(self):
        state = self.new()
        first = state.ingest(INERTIAL, 100, 1000)
        later = state.status(200, 1, {})  # Wall clock stepped backwards.
        self.assertEqual(later["inertial_stream"], "fresh")
        self.assertAlmostEqual(later["channels"]["0x04"]["receipt_age_ms"], 0.0001)
        self.assertTrue(all(a["record_sequence"] < b["record_sequence"]
                            for a, b in zip(first, [*first[1:], later])))
        self.assertNotEqual(state.stream_id, self.new().stream_id)
        before = state.sequence
        state.status_fields(201, {})
        state.status_fields(202, {})
        self.assertEqual(state.sequence, before)  # Unpublished status checks create no gaps.
        with self.assertRaises(ValueError):
            state.ingest(RAW, 50, 2000)
        state.disconnect(300, 2001, "stop")
        self.assertEqual(state.status(301, 2002, {})["inertial_stream"], "disconnected")
        with self.assertRaises(ValueError):
            state.ingest(RAW, 302, 2003)

    def test_parser_carry_is_bounded_under_fragmented_noise(self):
        state = self.new()
        for index in range(200):
            state.ingest((b"noise" * 800) + b"\x7e\x23\xff\xf0", index + 10, index)
            self.assertLessEqual(len(state.decoder.buffer), 254)
        # Complete the declared 255-byte unknown candidate before resyncing;
        # headers inside a valid unknown payload are not packet delimiters.
        result = state.ingest(b"noise" * 60 + INERTIAL, 1000, 1000)
        self.assertEqual(len(result), 3)


class OutputTests(unittest.TestCase):
    def test_slow_sink_drops_whole_old_records_and_bounds_queue(self):
        entered, release = threading.Event(), threading.Event()
        written = []

        def write(_fd, data):
            entered.set()
            release.wait(2)
            written.append(data)
            return len(data)

        output = reader.BoundedOutput(-1, 1024, write=write)
        try:
            output.publish({"sequence": 0, "payload": "a" * 200})
            self.assertTrue(entered.wait(1))
            for index in range(1, 101):
                output.publish({"sequence": index, "payload": "a" * 200})
            stats = output.statistics()
            self.assertLessEqual(stats["peak_queued_bytes"], 1024)
            self.assertLessEqual(stats["queued_bytes"], 1024)
            self.assertGreater(stats["dropped_records"], 90)
            self.assertFalse(output.publish({"payload": "a" * 2048}))
        finally:
            release.set()
            output.stop(2)
        values = [json.loads(data) for data in written]
        self.assertEqual(values[-1]["sequence"], 100)
        self.assertEqual(values[0]["sequence"], 0)
        self.assertTrue(all(a["sequence"] < b["sequence"] for a, b in zip(values, values[1:])))

    def test_partial_writes_broken_output_and_epoch_queue_discard(self):
        chunks = []
        def partial(_fd, data):
            chunks.append(data[:3])
            return min(3, len(data))
        output = reader.BoundedOutput(-1, 4096, write=partial)
        output.publish({"test": 1})
        output.stop(1)
        self.assertEqual(json.loads(b"".join(chunks)), {"test": 1})

        def broken(_fd, _data):
            raise BrokenPipeError(errno.EPIPE, "closed")
        output = reader.BoundedOutput(-1, 4096, write=broken)
        output.publish({"test": 2})
        deadline = time.monotonic() + 1
        while not output.statistics()["error"] and time.monotonic() < deadline:
            time.sleep(0.005)
        output.stop()
        self.assertEqual(output.statistics()["error"], f"output_error:{errno.EPIPE}")

        entered, release = threading.Event(), threading.Event()
        def blocked(_fd, data):
            entered.set()
            release.wait(2)
            return len(data)
        output = reader.BoundedOutput(-1, 4096, write=blocked)
        try:
            output.publish({"old_epoch": 1})
            self.assertTrue(entered.wait(1))
            output.publish({"old_epoch": 1})
            output.discard_pending_epoch()
            self.assertEqual(output.statistics()["epoch_discarded_records"], 1)
            self.assertEqual(output.statistics()["queued_bytes"], 0)
            output.publish({"new_epoch": 2})
        finally:
            release.set()
            output.stop(2)


class LinuxTests(unittest.TestCase):
    def test_configuration_failure_releases_port_and_non_tty_is_rejected(self):
        master, slave = pty.openpty()
        path = os.ttyname(slave)
        os.close(slave)
        try:
            with mock.patch.object(reader.termios, "tcsetattr",
                                   side_effect=reader.termios.error(errno.EIO, "unplug")):
                with self.assertRaises(OSError) as error:
                    reader.LinuxSerial(path, allow_unstable=True)
                self.assertEqual(error.exception.errno, errno.EIO)
            port = reader.LinuxSerial(path, allow_unstable=True)
            port.close()
            with tempfile.NamedTemporaryFile() as non_tty:
                with self.assertRaises(OSError) as error:
                    reader.LinuxSerial(non_tty.name, allow_unstable=True)
                self.assertEqual(error.exception.errno, errno.ENOTTY)
        finally:
            os.close(master)

    def test_receive_only_raw_settings_and_exclusive_owner(self):
        master, slave = pty.openpty()
        path = os.ttyname(slave)
        os.close(slave)
        port = None
        try:
            port = reader.LinuxSerial(path, allow_unstable=True)
            flags = fcntl.fcntl(port.fd, fcntl.F_GETFL)
            self.assertEqual(flags & os.O_ACCMODE, os.O_RDONLY)
            with self.assertRaises(OSError) as error:
                os.write(port.fd, b"must_not_send")
            self.assertEqual(error.exception.errno, errno.EBADF)
            with self.assertRaises(OSError):
                reader.LinuxSerial(path, allow_unstable=True)
            os.write(master, RAW)
            self.assertTrue(select.select([port.fd], [], [], 1)[0])
            self.assertEqual(os.read(port.fd, 4096), RAW)
            self.assertFalse(select.select([master], [], [], 0.05)[0])  # No commands or kernel echo.
            port.close()
            port = reader.LinuxSerial(path, allow_unstable=True)  # Lock properly released.
        finally:
            if port:
                port.close()
            os.close(master)

    def read_records(self, path):
        result = []
        for line in path.read_text().splitlines():
            try:
                result.append(json.loads(line))
            except json.JSONDecodeError:
                pass  # Only complete lines while the subprocess is writing.
        return result

    def wait_for(self, path, process, predicate, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            records = self.read_records(path)
            matches = [r for r in records if predicate(r)]
            if matches:
                return matches[-1]
            self.assertIsNone(process.poll(), f"reader exited: {process.returncode}; {records}")
            time.sleep(0.01)
        self.fail(f"missing event; records={self.read_records(path)}")

    def test_actual_process_fragmentation_stale_invalid_and_unplug_reconnect(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            log, alias = folder / "reader.jsonl", folder / "device"
            master, slave = pty.openpty()
            alias.symlink_to(os.ttyname(slave))
            os.close(slave)
            process = None
            try:
                with log.open("wb") as output:
                    process = subprocess.Popen([sys.executable, str(TOOLS / "read_imu_linux.py"),
                        "--serial-device", str(alias), "--allow-unstable-device", "--stale-after-ms", "80",
                        "--status-period-ms", "30", "--reconnect-ms", "50"],
                        stdout=output, stderr=subprocess.PIPE)
                self.wait_for(log, process, lambda r: r.get("event") == "connected")
                os.write(master, INERTIAL[:11])
                time.sleep(0.01)
                os.write(master, INERTIAL[11:])
                fresh = self.wait_for(log, process, lambda r: r.get("inertial_stream") == "fresh")
                self.assertEqual(fresh["epoch"], 1)
                self.assertFalse(select.select([master], [], [], 0.05)[0])
                self.wait_for(log, process, lambda r: r.get("inertial_stream") == "stale")
                os.write(master, frame(0x16, struct.pack("<4f", 0, 0, 0, 0)))
                self.wait_for(log, process, lambda r: r.get("record") == "invalid_frame")
                os.write(master, b"euler: 1,2,3\r\n" + INERTIAL)
                self.wait_for(log, process, lambda r: r.get("inertial_stream") == "fresh"
                              and r["record_sequence"] > fresh["record_sequence"])
                os.write(master, RAW[:-1])
                # Wait for the partial bytes to be acknowledged in a periodic status.
                self.wait_for(log, process, lambda r: r.get("parser_buffer_bytes") == len(RAW) - 1)
                os.close(master)
                master = -1
                self.wait_for(log, process, lambda r: r.get("event") == "disconnected")
                new_master, slave = pty.openpty()
                alias.unlink()
                alias.symlink_to(os.ttyname(slave))
                os.close(slave)
                master = new_master
                self.wait_for(log, process, lambda r: r.get("event") == "connected" and r["epoch"] == 2)
                os.write(master, RAW[-1:] + INERTIAL)
                self.wait_for(log, process, lambda r: r.get("inertial_stream") == "fresh" and r["epoch"] == 2)
                self.assertFalse(select.select([master], [], [], 0.05)[0])
                process.send_signal(signal.SIGTERM)
                self.assertEqual(process.wait(2), 0, process.stderr.read().decode())
                records = self.read_records(log)
                self.assertTrue(all(r["qualified_for_control"] is False for r in records))
                self.assertTrue(all(a["record_sequence"] < b["record_sequence"]
                                    for a, b in zip(records, records[1:])))
                self.assertTrue(all(a["epoch"] <= b["epoch"] for a, b in zip(records, records[1:])))
                second = [r for r in records if r["epoch"] == 2 and r["record"] == "sample"]
                self.assertEqual([r["frame_sequence"] for r in second[:3]], [1, 2, 3])
                self.assertEqual(records[-1]["inertial_stream"], "disconnected")
            finally:
                if process:
                    if process.poll() is None:
                        process.kill()
                    process.wait(2)
                    process.stderr.close()
                if master >= 0:
                    os.close(master)

    def test_missing_device_is_visible_and_invalid_cli_never_opens(self):
        script = str(TOOLS / "read_imu_linux.py")
        result = subprocess.run([sys.executable, script, "--serial-device", "/dev/serial/by-id/NO_IMU",
                                 "--duration-s", "0.1", "--status-period-ms", "10"],
                                capture_output=True, text=True, timeout=3)
        self.assertEqual(result.returncode, 0, result.stderr)
        records = [json.loads(line) for line in result.stdout.splitlines()]
        self.assertTrue(any(r.get("reason") == f"open_failed:{errno.ENOENT}" for r in records))
        self.assertFalse(any(r["record"] == "sample" for r in records))
        for arguments in (["--serial-device", "relative"], ["--serial-device", "/dev/ttyUSB0"],
                          ["--serial-device", "/dev/serial/by-id/../ttyUSB0"],
                          ["--stale-after-ms", "0"], ["--queue-bytes", "100"],
                          ["--reconnect-ms", "0"], ["--status-period-ms", "0"],
                          ["--duration-s", "nan"], ["--duration-s", "inf"],
                          ["--duration-s", "0"], ["--duration-s", "1e308"],
                          ["--algorithm", "6"], ["--apply-calibration"]):
            result = subprocess.run([sys.executable, script, "--serial-device", "/dev/serial/by-id/NO_IMU",
                                     *arguments], capture_output=True, text=True, timeout=3)
            self.assertEqual(result.returncode, 2, result.stderr)
            self.assertEqual(result.stdout, "")

    def test_busy_port_is_reported_then_retried_without_stealing_owner(self):
        master, slave = pty.openpty()
        path = os.ttyname(slave)
        os.close(slave)
        owner, process = None, None
        try:
            owner = reader.LinuxSerial(path, allow_unstable=True)
            with tempfile.TemporaryDirectory() as directory:
                log = Path(directory) / "reader.jsonl"
                with log.open("wb") as output:
                    process = subprocess.Popen([sys.executable, str(TOOLS / "read_imu_linux.py"),
                        "--serial-device", path, "--allow-unstable-device", "--reconnect-ms", "30",
                        "--status-period-ms", "20"], stdout=output, stderr=subprocess.PIPE)
                self.wait_for(log, process, lambda r: r.get("reason") == "device_busy")
                # An unsuccessful contender must not clear the owner's TIOCEXCL.
                with self.assertRaises(OSError):
                    os.open(path, os.O_RDONLY | os.O_NOCTTY)
                os.write(master, RAW)
                self.assertTrue(select.select([owner.fd], [], [], 1)[0])
                self.assertEqual(os.read(owner.fd, 4096), RAW)
                owner.close()
                owner = None
                self.wait_for(log, process, lambda r: r.get("event") == "connected")
                os.write(master, INERTIAL)
                self.wait_for(log, process, lambda r: r.get("inertial_stream") == "fresh")
                process.send_signal(signal.SIGTERM)
                self.assertEqual(process.wait(2), 0)
        finally:
            if process:
                if process.poll() is None:
                    process.kill()
                process.wait(2)
                process.stderr.close()
            if owner:
                owner.close()
            os.close(master)

    def wait_pipe_record(self, process, predicate):
        buffered = getattr(process, "imu_partial_line", b"")
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            if select.select([process.stdout], [], [], 0.05)[0]:
                buffered += os.read(process.stdout.fileno(), 4096)
                lines = buffered.split(b"\n")
                buffered = lines[-1]
                process.imu_partial_line = buffered
                for line in lines[:-1]:
                    record = json.loads(line)
                    if predicate(record):
                        return record
            self.assertIsNone(process.poll())
        self.fail("pipe reader did not produce the expected record")

    def wait_pipe_connection(self, process):
        return self.wait_pipe_record(process, lambda r: r.get("event") == "connected")

    def test_blocked_stdout_does_not_block_acquisition_shutdown_or_port_release(self):
        master, slave = pty.openpty()
        path = os.ttyname(slave)
        os.close(slave)
        process = None
        try:
            process = subprocess.Popen([sys.executable, str(TOOLS / "read_imu_linux.py"),
                "--serial-device", path, "--allow-unstable-device", "--queue-bytes", "4096"],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            self.wait_pipe_connection(process)
            os.set_blocking(master, False)
            # Deliberately stop consuming stdout, while sending far more than
            # the pipe and queue can hold. This never touches a physical port.
            deadline = time.monotonic() + 0.3
            sent = 0
            while time.monotonic() < deadline:
                try:
                    sent += os.write(master, INERTIAL * 50)
                except BlockingIOError:
                    time.sleep(0.001)
            self.assertGreater(sent, 20000)
            self.assertFalse(select.select([master], [], [], 0.03)[0])
            # Draining output must expose actual acquisition progress and loss,
            # not just prove the process was alive while its sink was blocked.
            status = self.wait_pipe_record(process, lambda r: r.get("record") == "status"
                and r["bytes_received"] > 20000 and r["output"]["dropped_records"] > 0)
            self.assertLessEqual(status["output"]["peak_queued_bytes"], 4096)
            self.assertLessEqual(status["output"]["inflight_bytes"], 4096)
            # Block the pipe again before shutdown, to check bounded cleanup.
            deadline = time.monotonic() + 0.1
            while time.monotonic() < deadline:
                try:
                    os.write(master, INERTIAL * 50)
                except BlockingIOError:
                    time.sleep(0.001)
            process.send_signal(signal.SIGTERM)
            self.assertEqual(process.wait(2), 0)
            port = reader.LinuxSerial(path, allow_unstable=True)
            port.close()
        finally:
            if process:
                if process.poll() is None:
                    process.kill()
                process.wait(2)
                process.stdout.close()
                process.stderr.close()
            os.close(master)

    def test_broken_stdout_stops_with_failure_and_releases_serial(self):
        master, slave = pty.openpty()
        path = os.ttyname(slave)
        os.close(slave)
        process = None
        try:
            process = subprocess.Popen([sys.executable, str(TOOLS / "read_imu_linux.py"),
                "--serial-device", path, "--allow-unstable-device", "--status-period-ms", "20"],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            self.wait_pipe_connection(process)
            process.stdout.close()
            os.write(master, INERTIAL)
            self.assertEqual(process.wait(2), 1)
            self.assertIn(b"serial port released", process.stderr.read())
            port = reader.LinuxSerial(path, allow_unstable=True)
            port.close()
        finally:
            if process:
                if process.poll() is None:
                    process.kill()
                process.wait(2)
                process.stdout.close()
                process.stderr.close()
            os.close(master)


if __name__ == "__main__":
    unittest.main()
