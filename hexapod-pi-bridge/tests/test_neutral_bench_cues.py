import contextlib
import io
import json
import os
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
import neutral_bench_cues as cues
import rehearse_neutral_cues as tool
from test_bench_single_servo_supported import FakeClock, FakePico


class LedPico(FakePico):
    def __init__(self):
        super().__init__()
        self.capabilities = 4
    def request(self, fd, seq, command, payload):
        if command in (0x19, 0x1A):
            self.calls.append((command, payload))
            return b"\x01\x06" if command == 0x19 else b""
        return super().request(fd, seq, command, payload)


class CueTests(unittest.TestCase):
    def test_neutral_cue_contract_probe_is_read_only(self):
        import probe_pico_rail_off as probe
        calls = []
        def request(fd, seq, command, payload=b""):
            calls.append((command, payload))
            return {0x10: b"\x04\x00\x01\x86", 0x16: bytes(18),
                    0x14: bytes(78) + struct.pack("<ff", .06, 0), 0x1E: b"\x01\x06\x01"}[command]
        with patch.object(sys, "argv", ["probe", "--serial-device", "/dev/serial/by-id/pico",
                                         "--require-neutral-cues"]), \
                patch.object(probe, "request", side_effect=request), \
                patch.object(probe.os, "open", return_value=999), patch.object(probe.os, "close"), \
                patch.object(probe.fcntl, "flock"), patch.object(probe.fcntl, "ioctl"), \
                patch.object(probe.tty, "setraw"), patch.object(probe.termios, "tcflush"), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            probe.main()
        self.assertEqual(calls, [(0x10, b"\x04\x86"), (0x16, b""), (0x14, b""), (0x1E, b"")])
        self.assertTrue(json.loads(out.getvalue())["neutral_shutdown_red_override"])

    def test_frames_flash_and_count_down_without_changing_red(self):
        for phase, color, duration in (("lower", cues.GREEN, 10), ("raise", cues.AMBER, 20)):
            self.assertEqual(cues.frame(phase, 0, duration), bytes(color) * 6)
            self.assertEqual(cues.frame(phase, .25, duration), bytes(18))
            self.assertEqual(cues.frame(phase, .5, duration / 2), bytes(color) * 3 + bytes(9))
        for t in (0, .25, 5):
            self.assertEqual(cues.frame("stopped", t), bytes(cues.RED) * 6)
        for bad in (float("nan"), float("inf"), -1):
            with self.assertRaises(ValueError):
                cues.frame("lower", bad, 10)
            with self.assertRaises(ValueError):
                cues.frame("raise", 0, bad)

    def session(self):
        pico, clock = LedPico(), FakeClock()
        return pico, clock, tool.CueRehearsal(pico.request, clock.time, clock.sleep)

    def test_rehearsal_never_sends_any_actuator_command(self):
        pico, clock, session = self.session()
        out = io.StringIO()
        r = session.run(None, stream=out)
        self.assertEqual({c for c, _ in pico.calls}, {0x10, 0x16, 0x14, 0x19, 0x1A})
        self.assertEqual([e["event"] for e in r["events"]],
                         ["rehearsal_supported", "rehearsal_lower", "rehearsal_raise"])
        self.assertLess(clock.time(), 33.1)
        self.assertTrue(session.rail_off_confirmed)
        self.assertFalse(pico.rail_on)
        self.assertFalse(any(pico.enabled))
        self.assertEqual(pico.calls[-3], (0x1A, bytes(cues.RED) * 6))
        self.assertIn("10 seconds", out.getvalue())
        self.assertIn("20 seconds", out.getvalue())

    def test_rehearsal_rejects_live_outputs_rail_and_old_firmware(self):
        for failure in ("output", "rail", "caps", "led-info"):
            pico, _, session = self.session()
            if failure == "output":
                pico.enabled[3] = 1
            elif failure == "rail":
                pico.rail_on = True
            elif failure == "caps":
                pico.capabilities = 0
            else:
                original = pico.request
                session.request_fn = lambda fd, seq, c, p: b"\x01\x05" if c == 0x19 else original(fd, seq, c, p)
            with self.assertRaises(RuntimeError):
                session.run(None, stream=io.StringIO())
            self.assertFalse(any(c == 0x1A for c, _ in pico.calls))
            self.assertTrue({c for c, _ in pico.calls} <= {0x10, 0x16, 0x14, 0x19})

    def test_mid_rehearsal_faults_do_not_send_stop_or_relay_commands(self):
        for failure in ("current", "voltage", "nan", "output", "led-ack", "interrupt"):
            pico, clock, session = self.session()
            original = pico.request
            def request(fd, seq, command, payload):
                if clock.time() > 4 and command == 0x14:
                    if failure == "interrupt":
                        raise KeyboardInterrupt()
                    if failure in ("current", "voltage", "nan"):
                        return bytes(78) + struct.pack("<ff", .6 if failure == "voltage" else .06,
                                             float("nan") if failure == "nan" else .2 if failure == "current" else 0)
                    if failure == "output":
                        pico.enabled[2] = 1
                result = original(fd, seq, command, payload)
                if clock.time() > 4 and command == 0x1A and failure == "led-ack":
                    return b"bad"
                return result
            session.request_fn = request
            with self.assertRaises((RuntimeError, KeyboardInterrupt)):
                session.run(None, stream=io.StringIO())
            self.assertFalse(session.rail_off_confirmed)
            self.assertTrue({c for c, _ in pico.calls} <= {0x10, 0x16, 0x14, 0x19, 0x1A})

    def test_plan_only_and_readiness_and_existing_capture(self):
        base = ["--serial-device", "/dev/serial/by-id/pico"]
        with patch.object(tool.os, "open", side_effect=AssertionError("unexpected IO")), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(tool.main(base), 0)
        self.assertEqual(json.loads(out.getvalue())["status"], "plan_only_no_serial_access")
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            tool.main(base + ["--execute", "--capture-json", "new.json"])
        with tempfile.TemporaryDirectory() as temp:
            file = Path(temp) / "existing.json"
            file.write_text("unchanged")
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(tool.main(base + ["--execute", "--confirm-servo-supply-off",
                                                 "--capture-json", str(file)]), 1)
            self.assertEqual(file.read_text(), "unchanged")

    def test_main_persists_success_and_fault_trace(self):
        for fault in (False, True):
            pico, _, session = self.session()
            if fault:
                pico.rail_on = True
            original_open = os.open
            def fake_open(path, flags, *args):
                return 999 if str(path) == "/dev/serial/by-id/pico" else original_open(path, flags, *args)
            with tempfile.TemporaryDirectory() as temp:
                file = Path(temp) / "capture.json"
                with patch.object(tool, "CueRehearsal", return_value=session), \
                        patch.object(tool.os, "open", side_effect=fake_open), patch.object(tool.os, "close"), \
                        patch.object(tool.fcntl, "flock"), patch.object(tool.fcntl, "ioctl"), \
                        patch.object(tool.tty, "setraw"), patch.object(tool.termios, "tcflush"), \
                        contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()):
                    result = tool.main(["--serial-device", "/dev/serial/by-id/pico", "--execute",
                                       "--confirm-servo-supply-off", "--capture-json", str(file)])
                self.assertEqual(result, 1 if fault else 0)
                data = json.loads(file.read_text())
                self.assertEqual(data["capture"]["sample_history"], session.sample_history)
                self.assertEqual(data["capture"]["rail_off_readback_confirmed"], not fault)
                self.assertNotIn("sample_history", json.loads(out.getvalue()))
                self.assertEqual(file.stat().st_mode & 0o777, 0o600)


if __name__ == "__main__":
    unittest.main()
