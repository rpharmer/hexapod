"""Explicit writer tests on pseudo-terminals only. Never opens physical hardware."""
import fcntl
import hashlib
import json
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
import tty
import unittest

BIN = REPLAY = None
sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from yahboom_imu import encode_report_rate, encode_algorithm, VERSION_QUERY
from analyze_yahboom_rate_trial import analyze, analyze_capture_only, analyze_configuration
from analyze_yahboom_receipt_profile import analyze as analyze_profile

PROFILE = Path(__file__).parents[2] / "docs/testing-baselines/hardware/imu-receipt-profile-software-100hz-v1.json"


def frame(kind, payload):
    body = bytes((0x7e, 0x23, len(payload) + 5, kind)) + payload
    return body + bytes((sum(body) & 255,))


FRAMES = [frame(4, struct.pack("<9h", 0, 0, 2048, 0, 0, 0, 1, 2, 3)),
          frame(0x16, struct.pack("<4f", 1, 0, 0, 0)),
          frame(0x26, struct.pack("<3f", 0, 0, 0)),
          frame(0x32, struct.pack("<4f", 20, 101325, 0, 0))]


class Trial(unittest.TestCase):
    def run_cli(self, args, success=True):
        result = subprocess.run([BIN] + args, capture_output=True, text=True, timeout=4)
        self.assertEqual(result.returncode == 0, success, (args, result.stdout, result.stderr))
        return result

    def test_preview_all_rates_matches_existing_encoder(self):
        for hz in range(10, 101):
            preview = json.loads(self.run_cli(["--report-rate-hz", str(hz)]).stdout)
            self.assertEqual(preview["command_hex"], encode_report_rate(hz).hex())
            self.assertFalse(preview["hardware_opened"])
            self.assertFalse(preview["transmits"])
        for value in ("9", "101", "25.0", "nan", "100x", "-1", "99999999999999999999"):
            self.run_cli(["--report-rate-hz", value], False)
        self.run_cli(["--report-rate-hz", "50", "--report-rate-hz", "100"], False)
        for flag in ("--algorithm", "--reset", "--calibrate", "--raw-command"):
            self.run_cli([flag, "1"], False)

    def test_execution_requires_explicit_consent_and_paths(self):
        for args in (["--execute"], ["--execute", "--report-rate-hz", "100"],
                     ["--execute", "--confirm-rate-change"]):
            self.run_cli(args, False)
        with tempfile.TemporaryDirectory() as directory:
            for device in ("/dev/null", "/dev/pts/../null", "/dev/ttyACM0", "/dev/serial/by-id/../BAD"):
                self.run_cli(["--execute", "--confirm-rate-change", "--report-rate-hz", "100",
                              "--test-pty", "--serial-device", device, "--capture-file", directory + "/raw",
                              "--report-file", directory + "/report"], False)
            self.assertEqual(list(Path(directory).iterdir()), [])

    def emulate(self, mode="change", *, interrupted=False, disconnect=False, locked=False, existing=None, settle_ms=60,
                binary=None, replay=None, configuration=False, algorithm=None, query=False):
        with tempfile.TemporaryDirectory(prefix="imu-rate-test-") as directory:
            root = Path(directory)
            raw, report = root / "raw.jsonl", root / "trial.jsonl"
            if existing:
                (raw if existing == "raw" else report).write_text("preserve me")
            master, slave = pty.openpty()
            tty.setraw(slave)
            if locked:
                fcntl.flock(slave, fcntl.LOCK_EX | fcntl.LOCK_NB)
            selector = ["--algorithm", str(algorithm)] if algorithm is not None else ["--report-rate-hz", "100"]
            flags = ["--confirm-setting-change"] if configuration else ["--confirm-rate-change"]
            if query:
                selector, flags = ["--query-firmware"], ["--confirm-imu-reviewed"]
            if algorithm is not None:
                flags += ["--confirm-9-or-10-axis", "--confirm-heading-impact"]
            args = ["--execute"] + flags + selector + ["--test-pty",
                    "--serial-device", os.ttyname(slave), "--capture-file", str(raw), "--report-file", str(report),
                    "--baseline-ms", "400" if mode == "stale" else "220", "--settle-ms", str(settle_ms), "--after-ms", "240"]
            child = subprocess.Popen([binary or BIN] + args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            halted = threading.Event()
            received = bytearray()
            errors = []

            def stream():
                period = .02
                next_frame = time.monotonic()
                started = next_frame
                end = next_frame + 2
                try:
                    while not halted.is_set() and time.monotonic() < end:
                        if select.select([master], [], [], .001)[0]:
                            received.extend(os.read(master, 4096))
                            if len(received) >= 7:
                                period = .01 if mode == "change" else .02
                                if interrupted:
                                    child.send_signal(signal.SIGTERM)
                                if disconnect:
                                    os.close(master)
                                    return
                        clock = time.monotonic()
                        if clock >= next_frame:
                            next_frame = clock + period
                            if mode == "silent" or (mode == "post-silent" and received) or (mode == "stale" and clock - started > .05):
                                continue
                            frames = FRAMES[:-1] if mode in ("missing", "no-barometer") else FRAMES
                            if configuration and mode == "missing":
                                frames = FRAMES[:2] + FRAMES[3:] # Required Euler, not optional barometer.
                            if mode == "post-invalid" and received:
                                frames = FRAMES[:1] + [frame(0x16, struct.pack("<4f", float("nan"), 0, 0, 0))] + FRAMES[2:]
                            body = b"".join(frames)
                            if mode == "diagnostic":
                                body += (frame(1, b"\x01\x00\x00") + frame(0x81, b"\x71\x01") +
                                         frame(0x81, b"\x61\x01") + frame(0x81, b"\x60\x01"))
                            if query:
                                if mode == "firmware-stale" and not received:
                                    body += frame(1, b"\x01\x00\x00")
                                if received:
                                    if mode in ("firmware-valid", "firmware-fragment", "no-barometer"):
                                        body += frame(1, b"\x01\x00\x00")
                                    elif mode == "firmware-conflict":
                                        body += frame(1, b"\x01\x00\x00") + frame(1, b"\x02\x00\x00")
                                    elif mode == "firmware-bad-checksum":
                                        bad = frame(1, b"\x01\x00\x00")
                                        body += bad[:-1] + bytes((bad[-1] ^ 1,))
                                    elif mode == "firmware-wrong-reply":
                                        body += frame(0x81, b"\x80\x01")
                                    elif mode == "firmware-short":
                                        body += frame(1, b"\x01\x00")
                            if mode == "corrupt" or mode == "post-corrupt" and received:
                                body = body[:22] + bytes((body[22] ^ 1,)) + body[23:]
                            # Fragmentation is across reads; batch mode also
                            # includes repeated channels at one receipt time.
                            if mode == "batch":
                                os.write(master, body * 3)
                            elif mode in ("fragment", "firmware-fragment"):
                                os.write(master, body[:5])
                                halted.wait(.001)
                                os.write(master, body[5:])
                            else:
                                os.write(master, body)
                except OSError:
                    if not halted.is_set():
                        errors.append("PTY I/O error")

            worker = threading.Thread(target=stream, daemon=True)
            worker.start()
            try:
                stdout, stderr = child.communicate(timeout=4)
                halted.set()
                worker.join(1)
                self.assertFalse(errors, errors)
                data = raw.read_bytes() if raw.exists() else None
                events = [json.loads(line) for line in report.read_text().splitlines()] if report.exists() and existing != "report" else []
                footer = events[-1] if events else None
                sent = mode not in ("silent", "missing", "corrupt", "stale") and not locked and not existing
                expected_command = VERSION_QUERY if query else encode_algorithm(algorithm) if algorithm is not None else encode_report_rate(100)
                self.assertEqual(bytes(received), expected_command if sent else b"", stderr)
                if existing:
                    self.assertEqual((raw if existing == "raw" else report).read_text(), "preserve me")
                elif locked:
                    self.assertNotEqual(child.returncode, 0)
                    self.assertEqual(footer["bytes_written"], 0)
                elif sent and not interrupted and not disconnect:
                    reply_missing = mode in ("firmware-missing", "firmware-stale", "firmware-bad-checksum", "firmware-wrong-reply", "firmware-short")
                    unhealthy = mode in ("post-silent", "post-corrupt", "post-invalid") or query and (reply_missing or mode == "firmware-conflict")
                    self.assertEqual(child.returncode, 2 if unhealthy else 0, (stdout, stderr))
                    expected_status = "firmware_reply_missing" if reply_missing else "firmware_reply_conflict" if mode == "firmware-conflict" else "firmware_reply_observed"
                    self.assertEqual(footer["status"], expected_status if query else "requested_unconfirmed")
                    self.assertEqual(footer["bytes_written"], 7)
                    self.assertFalse(footer["persistence_verified"])
                    self.assertFalse(footer["timing_qualified"])
                    self.assertFalse(footer["qualified_for_control"])
                    decoded = subprocess.run([replay or REPLAY, str(raw)], capture_output=True, text=True, timeout=3)
                    self.assertEqual(decoded.returncode, 0, decoded.stderr)
                    lines = data.splitlines(keepends=True)
                    raw_end = json.loads(lines[-1])
                    digest = hashlib.sha256(b"".join(lines[:-1])).hexdigest()
                    self.assertEqual(raw_end["sha256"], digest)
                    self.assertEqual(footer["capture_sha256"], digest)
                    summaries = {e["record"]: e["statistics"] for e in events if "statistics" in e}
                    for phase in ("baseline", "after"):
                        self.assertEqual(len(summaries[phase]["channels"]), 4)
                    if mode == "change":
                        for channel in summaries["after"]["channels"]:
                            self.assertGreater(channel["span_rate_hz"], 65)
                    if mode == "unchanged":
                        self.assertLess(summaries["after"]["channels"][0]["span_rate_hz"], 75)
                    if mode == "batch":
                        self.assertGreater(summaries["after"]["channels"][0]["same_receipt_frames"], 0)
                    self.assertEqual(raw.stat().st_mode & 0o777, 0o600)
                    self.assertEqual(report.stat().st_mode & 0o777, 0o600)
                    analyze_trial = analyze_configuration if configuration else analyze
                    analysis = analyze_trial(report, raw)
                    if configuration:
                        self.assertFalse(footer["active_algorithm_known"])
                        self.assertFalse(footer["operation_effect_confirmed"])
                    if query:
                        self.assertIn("firmware_reply", analysis)
                        if not reply_missing and mode != "firmware-conflict":
                            self.assertEqual(analysis["firmware_reply"]["version"], [1, 0, 0])
                        altered = json.loads(json.dumps(events))
                        altered[-2]["version"] = [99, 99, 99]
                        bad = root / "bad-firmware.jsonl"
                        bad.write_text("\n".join(json.dumps(x) for x in altered) + "\n")
                        with self.assertRaises(ValueError):
                            analyze_configuration(bad, raw)
                        with self.assertRaises(ValueError):
                            analyze_profile(PROFILE, raw, report)
                    elif algorithm is not None:
                        with self.assertRaises(ValueError):
                            analyze_profile(PROFILE, raw, report)
                    else:
                        profiled = analyze_profile(PROFILE, raw, report)
                        self.assertEqual(profiled["window"], "declared_after_rate_trial")
                        self.assertEqual(profiled["request_evidence"], "host_transmit_record_not_readback")
                        self.assertEqual(profiled["channels"][0]["frames"], summaries["after"]["channels"][0]["frames"])
                        self.assertFalse(profiled["qualified_for_control"])
                        if mode == "unchanged":
                            self.assertFalse(profiled["receipt_compatible"])
                    receive_only = analyze_capture_only(raw)
                    self.assertFalse(receive_only["persistence_verified"])
                    self.assertGreater(receive_only["statistics"]["channels"][0]["frames"], 3)
                    self.assertEqual(analysis["status"], "validated_receipt_evidence_only")
                    self.assertFalse(analysis["setting_confirmed"])
                    self.assertFalse(analysis["packet_loss_measurable"])
                    if mode == "change":
                        # Frozen-output mutation tests need no device replay.
                        original = report.read_bytes()
                        changes = []
                        def mutated(update):
                            items = json.loads("[" + ",".join(original.decode().splitlines()) + "]")
                            update(items)
                            changes.append(("\n".join(json.dumps(x) for x in items) + "\n").encode())
                        mutated(lambda x: x[-1].update(qualified_for_control=True))
                        if configuration:
                            mutated(lambda x: x[-1].update(active_algorithm_known=True))
                            mutated(lambda x: x[-1].update(operation_effect_confirmed=True))
                            mutated(lambda x: x[0].update(required_channels=[4]))
                            mutated(lambda x: x[0].update(reply_kind=1))
                            mutated(lambda x: x[0].update(module_requirement="any_device"))
                        mutated(lambda x: x[-1].update(capture_sha256="0" * 64))
                        mutated(lambda x: x[0].update(command_hex="7e2307a0015fc8"))
                        mutated(lambda x: x[1]["statistics"]["channels"][0].update(frames=999))
                        mutated(lambda x: x[2].update(elapsed_us=0))
                        mutated(lambda x: x[3].update(bytes_written=14))
                        mutated(lambda x: x[-1].update(source_stream="0" * 32))
                        changes += [original[:-1], original + b"{}\n",
                                    original.replace(b'"schema_version":1', b'"schema_version":1,"schema_version":1', 1),
                                    original.replace(b'"requested_value":100' if configuration else b'"requested_hz":100',
                                                     b'"requested_value":NaN' if configuration else b'"requested_hz":NaN', 1),
                                    original.replace(b'"requested_value":100' if configuration else b'"requested_hz":100',
                                                     b'"requested_value":1e309' if configuration else b'"requested_hz":1e309', 1)]
                        for n, body in enumerate(changes):
                            bad = root / f"bad-{n}.jsonl"
                            bad.write_bytes(body)
                            with self.assertRaises((ValueError, TypeError)):
                                analyze_trial(bad, raw)
                        bad_raw = root / "bad-raw.jsonl"
                        bad_raw.write_bytes(data.replace(b'"hex":"', b'"hex":"00', 1))
                        with self.assertRaises(ValueError):
                            analyze_trial(report, bad_raw)
                        linked = root / "linked.jsonl"
                        linked.symlink_to(raw)
                        with self.assertRaises(OSError):
                            analyze_trial(report, linked)
                        script = str(Path(__file__).parents[1] / ("tools/analyze_yahboom_configuration.py" if configuration else "tools/analyze_yahboom_rate_trial.py"))
                        saved = root / "analysis.json"
                        result = subprocess.run([sys.executable, script, str(report), str(raw), "--report", str(saved)],
                                                capture_output=True, text=True, timeout=3)
                        self.assertEqual(result.returncode, 0, result.stderr)
                        self.assertEqual(json.loads(saved.read_text()), analysis)
                        result = subprocess.run([sys.executable, script, str(report), str(raw), "--report", str(saved)],
                                                capture_output=True, text=True, timeout=3)
                        self.assertNotEqual(result.returncode, 0)
                        self.assertEqual(json.loads(saved.read_text()), analysis)
                else:
                    self.assertNotEqual(child.returncode, 0, (stdout, stderr))
                    self.assertEqual(footer["bytes_written"], 7 if sent else 0)
                    self.assertEqual(footer["status"], "trial_failed")
                    self.assertEqual(footer["setting_may_have_changed"], bool(sent and not query))
                    self.assertFalse(footer["qualified_for_control"])
                    raw_end = json.loads(data.splitlines()[-1])
                    self.assertEqual(raw_end["status"], "interrupted" if interrupted else "source_fault")
            finally:
                halted.set()
                worker.join(1)
                if child.poll() is None:
                    child.kill()
                    child.communicate()
                if not disconnect:
                    os.close(master)
                os.close(slave)

    def test_changed_unchanged_fragmented_batched_and_missing_post_stream(self):
        for mode in ("change", "unchanged", "fragment", "batch", "diagnostic", "post-silent", "post-corrupt", "post-invalid"):
            with self.subTest(mode=mode):
                self.emulate(mode)
        self.emulate(settle_ms=0)

    def test_no_write_without_healthy_baseline_or_ownership_or_evidence(self):
        for mode in ("silent", "missing", "corrupt", "stale"):
            with self.subTest(mode=mode):
                self.emulate(mode)
        self.emulate(locked=True)
        self.emulate(existing="raw")
        self.emulate(existing="report")

    def test_disconnect_and_signal_never_reissue_or_restore(self):
        self.emulate(interrupted=True)
        self.emulate(disconnect=True)


if __name__ == "__main__":
    BIN, REPLAY = sys.argv[1:3]
    del sys.argv[1:3]
    unittest.main()
