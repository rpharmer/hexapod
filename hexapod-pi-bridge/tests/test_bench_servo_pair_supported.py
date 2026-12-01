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
from bench_single_servo_supported import BenchSession
import bench_servo_pair_supported as pair_tool
from test_bench_single_servo_supported import FakeClock, FakePico


class PairPico(FakePico):
    def __init__(self):
        super().__init__()
        self.capabilities = 0x66
        self.angles = [None, None]

    def request(self, fd, seq, cmd, data):
        if cmd == 0x1C:
            self.calls.append((cmd, data))
            i, a, j, b = struct.unpack("<BfBf", data)
            self.enabled[i] = self.enabled[j] = 1
            self.angles = [a, b]
            return b""
        return super().request(fd, seq, cmd, data)


BASE = ["--serial-device", "/dev/serial/by-id/pico", "--joint-indices", "2", "5",
        "--observed-start-rads", "0", "0", "--delta-rads", "0.122", "-0.122",
        "--visible-step", "--max-current-a", "3"]
CONFIRM = ["--execute", "--confirm-robot-supported", "--confirm-cutoff-operator-ready",
           "--confirm-both-start-angles-observed", "--confirm-both-arcs-clear"]


class PairTests(unittest.TestCase):
    def run_pair(self, pico=None, **kwargs):
        pico = pico or PairPico()
        clock = FakeClock()
        session = BenchSession(pico.request, clock.time, clock.sleep)
        result = session.run(None, 2, 0, .122, 500, 3, visible_step=True,
                             sample_interval_ms=10, pair=(5, 0, -.122), **kwargs)
        return pico, session, result

    def test_atomic_pair_and_return_never_use_single_or_full_targets(self):
        pico, session, result = self.run_pair()
        self.assertEqual(result["joint_indices"], [2, 5])
        self.assertEqual(result["enabled_channels_during_trial"], 2)
        targets = [struct.unpack("<BfBf", p) for cmd, p in pico.calls if cmd == 0x1C]
        self.assertEqual({(i, j) for i, _, j, _ in targets}, {(2, 5)})
        self.assertTrue(any(abs(a - .122) < 1e-6 and abs(b + .122) < 1e-6
                            for _, a, _, b in targets))
        self.assertEqual(targets[-1], (2, 0, 5, 0))
        self.assertNotIn(0x1B, [cmd for cmd, _ in pico.calls])
        self.assertNotIn(0x13, [cmd for cmd, _ in pico.calls])
        mask = bytes(1 if i in (2, 5) else 0 for i in range(18))
        self.assertTrue(all(m in (bytes(18), mask) for m in pico.enabled_history))
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)
        self.assertEqual(bytes(pico.enabled), bytes(18))
        self.assertTrue(all(s["joint_indices"] == [2, 5] and
                            len(s["commanded_angles_rad"]) == 2
                            for s in result["sample_history"]))

    def test_unsupported_firmware_stops_before_any_target_or_relay(self):
        for caps in (0x06, 0x0E, 0x2E, 0x46):
            pico = PairPico()
            pico.capabilities = caps
            with self.assertRaisesRegex(RuntimeError, "lacks isolated bench"):
                self.run_pair(pico)
            self.assertEqual([cmd for cmd, _ in pico.calls], [0x10])

    def test_pair_hold_has_no_deliberate_step(self):
        pico = PairPico()
        pico.capabilities = 0x46
        clock = FakeClock()
        s = BenchSession(pico.request, clock.time, clock.sleep)
        r = s.run(None, 2, 0, 0, 500, 3, hold_only=True,
                  pair=(5, .1, 0), sample_interval_ms=10)
        self.assertFalse(r["angle_step_acknowledged"])
        self.assertEqual({x["phase"] for x in r["sample_history"]}, {"relay_startup", "start"})
        self.assertTrue(s.shutdown_confirmed)

    def test_supply_faults_stop_both_outputs(self):
        for v, a in ((4.4, .1), (5.6, .1), (5.2, 3.01), (5.2, float("nan"))):
            pico = PairPico()
            pico.voltage, pico.current = v, a
            clock = FakeClock()
            s = BenchSession(pico.request, clock.time, clock.sleep)
            with self.assertRaises(RuntimeError):
                s.run(None, 2, 0, .122, 500, 3, visible_step=True, pair=(5, 0, -.122))
            self.assertTrue(s.shutdown_confirmed)
            self.assertFalse(pico.rail_on)
            self.assertEqual(bytes(pico.enabled), bytes(18))

    def test_wrong_or_missing_output_mask_stops_pair(self):
        for extra in (True, False):
            pico = PairPico()
            clock = FakeClock()
            def request(fd, seq, cmd, data):
                if cmd == 0x16 and pico.rail_on:
                    if extra:
                        pico.enabled[8] = 1
                    else:
                        pico.enabled[5] = 0
                return pico.request(fd, seq, cmd, data)
            s = BenchSession(request, clock.time, clock.sleep)
            with self.assertRaisesRegex(RuntimeError, "unexpected servo-enable mask"):
                s.run(None, 2, 0, .122, 500, 3, visible_step=True, pair=(5, 0, -.122))
            self.assertFalse(pico.rail_on)
            self.assertEqual(bytes(pico.enabled), bytes(18))
            self.assertTrue(s.shutdown_confirmed)

    def test_lost_pair_ack_attempts_both_cleanup_commands(self):
        pico = PairPico()
        clock = FakeClock()
        def request(fd, seq, cmd, data):
            response = pico.request(fd, seq, cmd, data)
            if cmd == 0x1C:
                raise TimeoutError("pair target ACK lost")
            return response
        s = BenchSession(request, clock.time, clock.sleep)
        with self.assertRaisesRegex(TimeoutError, "ACK lost"):
            s.run(None, 2, 0, .122, 500, 3, visible_step=True, pair=(5, 0, -.122))
        self.assertIn((0x03, b"\x00"), pico.calls)
        self.assertIn((0x15, bytes(18)), pico.calls)
        self.assertTrue(s.shutdown_confirmed)

    def test_cleanup_attempts_disable_after_relay_failure(self):
        pico = PairPico()
        pico.fail_relay_open = True
        with self.assertRaisesRegex(RuntimeError, "shutdown unconfirmed"):
            self.run_pair(pico)
        self.assertIn((0x15, bytes(18)), pico.calls)

    def test_unexpected_outputs_at_preflight_never_send_target(self):
        pico = PairPico()
        pico.enabled[8] = 1
        with self.assertRaisesRegex(RuntimeError, "unexpected servo-enable mask"):
            self.run_pair(pico)
        self.assertNotIn(0x1C, [cmd for cmd, _ in pico.calls])

    def test_cli_requires_review_and_bounded_canonical_pair(self):
        self.assertFalse(pair_tool.options(BASE).execute)
        self.assertTrue(pair_tool.options(BASE + CONFIRM + ["--capture-json", "new.json"]).execute)
        with contextlib.redirect_stderr(io.StringIO()):
            for extra in (CONFIRM, ["--joint-indices", "5", "2"], ["--joint-indices", "2", "2"],
                          ["--delta-rads", ".123", "-.122"], ["--delta-rads", "0", "-.122"],
                          ["--hold-ms", "1000"], ["--observed-start-rads", "nan", "0"],
                          ["--max-current-a", "6"], ["--hold-only"],
                          ["--observed-start-rads", "0", ".9"]):
                with self.assertRaises(SystemExit):
                    pair_tool.options(BASE + extra)
            for missing in CONFIRM[1:]:
                with self.assertRaises(SystemExit):
                    pair_tool.options(BASE + [x for x in CONFIRM if x != missing] +
                                      ["--capture-json", "new.json"])

    def test_runtime_invalid_pair_stops_before_io(self):
        for pair in ((2, 0, .02), (18, 0, .02), (5, float("nan"), .02),
                     (5, 0, .13), (5, 0, 0), (5, .8, .02)):
            pico = PairPico()
            c = FakeClock()
            with self.assertRaises(ValueError):
                BenchSession(pico.request, c.time, c.sleep).run(
                    None, 2, 0, .122, 500, 3, visible_step=True, pair=pair)
            self.assertEqual(pico.calls, [])

    def test_plan_only_never_opens_serial_or_capture(self):
        with patch.object(pair_tool.os, "open", side_effect=AssertionError("unexpected open")), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(pair_tool.main(BASE), 0)
        self.assertEqual(json.loads(out.getvalue())["status"], "plan_only_no_serial_access")

    def test_existing_capture_is_never_overwritten_and_no_serial(self):
        with tempfile.TemporaryDirectory() as temp:
            file = Path(temp) / "capture.json"
            file.write_text("existing")
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(pair_tool.main(BASE + CONFIRM + ["--capture-json", str(file)]), 1)
            self.assertEqual(file.read_text(), "existing")
            self.assertEqual(json.loads(out.getvalue())["status"], "capture_unavailable_no_serial_access")

    def test_full_trace_persisted_before_compact_summary_success_and_stop(self):
        for fault in (False, True):
            pico = PairPico()
            if fault:
                pico.current = 3.1
            c = FakeClock()
            s = BenchSession(pico.request, c.time, c.sleep)
            original_open = os.open
            serial_opens = []
            def fake_open(path, flags, *args):
                if str(path) == "/dev/serial/by-id/pico":
                    serial_opens.append(path)
                    return 999
                return original_open(path, flags, *args)
            with tempfile.TemporaryDirectory() as temp:
                file = Path(temp) / "capture.json"
                with patch.object(pair_tool, "BenchSession", return_value=s), \
                        patch.object(pair_tool.os, "open", side_effect=fake_open), \
                        patch.object(pair_tool.os, "close"), patch.object(pair_tool.fcntl, "flock"), \
                        patch.object(pair_tool.fcntl, "ioctl"), patch.object(pair_tool.tty, "setraw"), \
                        patch.object(pair_tool.termios, "tcflush"), \
                        contextlib.redirect_stdout(io.StringIO()) as out, \
                        contextlib.redirect_stderr(io.StringIO()):
                    self.assertEqual(pair_tool.main(BASE + CONFIRM + ["--capture-json", str(file)]),
                                     1 if fault else 0)
                recorded = json.loads(file.read_text())
                self.assertEqual(recorded["capture"]["sample_history"], s.sample_history)
                self.assertTrue(recorded["capture"]["shutdown_confirmed"])
                self.assertTrue(recorded["capture"]["sample_history"])
                self.assertNotIn("sample_history", json.loads(out.getvalue()))
                self.assertEqual(len(serial_opens), 1)
                self.assertEqual(file.stat().st_mode & 0o777, 0o600)


if __name__ == "__main__":
    unittest.main()
