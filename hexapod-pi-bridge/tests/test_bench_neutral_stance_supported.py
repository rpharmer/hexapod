import contextlib
import io
import json
import os
import re
from pathlib import Path
import sys
import tempfile
import struct
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
import bench_neutral_stance_supported as tool
from test_bench_single_servo_supported import FakeClock, FakePico


class NeutralPico(FakePico):
    def __init__(self):
        super().__init__()
        self.capabilities = tool.CAPABILITIES
        self.stage = 0

    def request(self, fd, seq, command, payload):
        if command in (0x19, 0x1A, 0x1E):
            self.calls.append((command, payload))
            return b"\x01\x06" if command == 0x19 else b"\x01\x06\x01" if command == 0x1E else b""
        if command == tool.STAGE_COMMAND:
            self.calls.append((command, payload))
            self.stage = payload[0]
            self.enabled[:] = bytes(int(i in tool.ORDER[:self.stage]) for i in range(18))
            return b""
        return super().request(fd, seq, command, payload)


BASE = ["--serial-device", "/dev/serial/by-id/pico", "--max-current-a", "3"]
CONFIRM = ["--execute", "--confirm-fixed-support", "--confirm-cutoff-operator-ready",
           "--confirm-zero-is-safe-neutral", "--confirm-all-joints-clear"]


class NeutralTests(unittest.TestCase):
    def test_neutral_rail_off_probe_never_sends_stage_or_relay(self):
        import probe_pico_rail_off as probe
        calls = []
        def request(fd, seq, command, payload=b""):
            calls.append((command, payload))
            if command == 0x10:
                return b"\x04\x00\x01\x86"
            if command == 0x16:
                return bytes(18)
            if command == 0x14:
                return bytes(78) + struct.pack("<ff", .06, 0)
            raise AssertionError("unexpected actuating command")
        argv = ["probe", "--serial-device", "/dev/serial/by-id/pico", "--require-neutral"]
        with patch.object(sys, "argv", argv), patch.object(probe, "request", side_effect=request), \
                patch.object(probe.os, "open", return_value=999), patch.object(probe.os, "close"), \
                patch.object(probe.fcntl, "flock"), patch.object(probe.fcntl, "ioctl"), \
                patch.object(probe.tty, "setraw"), patch.object(probe.termios, "tcflush"), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            probe.main()
        self.assertEqual(calls, [(0x10, b"\x04\x86"), (0x16, b""), (0x14, b"")])
        self.assertEqual(json.loads(out.getvalue())["outputs_disabled"], 18)

    def test_order_matches_shared_firmware_contract(self):
        header = Path(__file__).parents[2] / "hexapod-common/include/protocol_ids.hpp"
        # Standalone installed tools need not carry source; source-tree CI must check it.
        if not header.exists():
            self.skipTest("shared header not present in standalone tool bundle")
        body = re.search(r"kBenchNeutralOrder\{\{(.*?)\}\}", header.read_text(), re.S).group(1)
        self.assertEqual(tuple(int(x) for x in re.findall(r"\d+", body)), tool.ORDER)

    def session(self, pico=None):
        pico = pico or NeutralPico()
        clock = FakeClock()
        return pico, clock, tool.NeutralSession(pico.request, clock.time, clock.sleep)

    def test_zero_only_exact_order_and_dwell_through_18(self):
        pico, clock, s = self.session()
        result = s.run_neutral(None, 18, 1000, 3)
        stages = [p[0] for cmd, p in pico.calls if cmd == tool.STAGE_COMMAND]
        unique = [n for i, n in enumerate(stages) if i == 0 or n != stages[i - 1]]
        self.assertEqual(unique, list(range(19)))
        events = result["stage_events"]
        self.assertEqual([e["joint_index"] for e in events], list(tool.ORDER))
        self.assertTrue(all(b["elapsed_s"] - a["elapsed_s"] >= .5
                            for a, b in zip(events, events[1:])))
        self.assertTrue(all(x["commanded_angle_rad"] == 0 for x in s.sample_history))
        self.assertTrue(s.shutdown_confirmed)
        self.assertFalse(pico.rail_on)
        self.assertEqual(bytes(pico.enabled), bytes(18))
        self.assertFalse(any(cmd in (0x1B, 0x1C, 0x13, 0x02, 0x17) for cmd, _ in pico.calls))

    def test_count_limits_exact_prefix(self):
        for count in (1, 3, 6):
            pico, _, s = self.session()
            r = s.run_neutral(None, count, 100, 3)
            self.assertEqual(r["joint_indices"], list(tool.ORDER[:count]))
            self.assertEqual(max(p[0] for c, p in pico.calls if c == tool.STAGE_COMMAND), count)

    def test_guided_raise_cue_and_confirmation_before_routine_shutdown(self):
        pico, clock, s = self.session()
        events = []
        def poll():
            if events and events[-1]["event"] == "raise_now":
                self.assertTrue(pico.rail_on)
                self.assertEqual(sum(pico.enabled), 18)
                return "raised"
        r = s.run_neutral(None, 18, 30000, 3, operator_transfer=True,
                          operator_poll=poll, progress=events.append)
        self.assertEqual([e["event"] for e in events],
                         ["neutral_ready_transfer_window", "raise_now", "operator_confirmed_raised"])
        self.assertGreaterEqual(events[1]["elapsed_s"] - events[0]["elapsed_s"], 10)
        self.assertTrue(r["operator_confirmed_raised"])
        self.assertTrue(s.shutdown_confirmed)
        self.assertFalse(pico.rail_on)
        hold = [x["elapsed_s"] for x in s.sample_history if x["phase"] == "neutral_hold"]
        self.assertLess(max(b - a for a, b in zip(hold, hold[1:])), .05)

    def test_local_led_transfer_frames_and_shutdown(self):
        pico, _, s = self.session()
        events = []
        with contextlib.redirect_stderr(io.StringIO()) as out:
            r = s.run_neutral(None, 18, 30000, 3, operator_transfer=True, local_cues=True,
                operator_poll=lambda: "raised" if events and events[-1]["event"] == "raise_now" else None,
                progress=events.append)
        frames = [p for c, p in pico.calls if c == 0x1A]
        self.assertIn(bytes((0, 0, 64)) * 6, frames)
        self.assertIn(bytes((0, 64, 0)) * 6, frames)
        self.assertIn(bytes((64, 28, 0)) * 6, frames)
        self.assertEqual(frames[-1], bytes((64, 0, 0)) * 6)
        self.assertIn("LOWER GENTLY", out.getvalue())
        self.assertIn("RAISE / SUPPORT NOW", out.getvalue())
        self.assertTrue(r["local_led_cues"])
        self.assertTrue(s.shutdown_confirmed)

    def test_local_missing_override_fails_before_any_power_on(self):
        pico, _, s = self.session()
        def request(fd, seq, command, payload):
            result = pico.request(fd, seq, command, payload)
            return b"\x01\x06\x00" if command == 0x1E else result
        s.request_fn = request
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaisesRegex(RuntimeError, "override"):
            s.run_neutral(None, 18, 30000, 3, operator_transfer=True, local_cues=True,
                operator_poll=lambda: None, progress=lambda _: None)
        self.assertNotIn((0x03, b"\x01"), pico.calls)
        self.assertFalse(any(c == tool.STAGE_COMMAND for c, _ in pico.calls))
        self.assertTrue(s.shutdown_confirmed)

    def test_cli_blocks_chat_only_guided_transfer(self):
        args = BASE + CONFIRM + ["--servo-count", "18", "--hold-ms", "30000",
            "--operator-guided-transfer", "--capture-json", "new.json", "--confirm-catch-support"]
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            tool.options(args)
        self.assertTrue(tool.options(args + ["--local-cues"]).local_cues)
        with patch.object(tool.sys.stdin, "isatty", return_value=False), \
                patch.object(tool.os, "open", side_effect=AssertionError("unexpected IO")), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(tool.main(args + ["--local-cues"]), 1)
        self.assertEqual(json.loads(out.getvalue())["status"], "local_terminal_required_no_serial_access")

    def test_led_failure_during_transfer_stops_actuators_first(self):
        pico, _, s = self.session()
        original = pico.request
        def request(fd, seq, command, payload):
            result = original(fd, seq, command, payload)
            if command == 0x1A and payload == bytes((0, 64, 0)) * 6:
                raise TimeoutError("green LED ACK lost")
            return result
        s.request_fn = request
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaisesRegex(TimeoutError, "LED ACK lost"):
            s.run_neutral(None, 18, 30000, 3, operator_transfer=True, local_cues=True,
                operator_poll=lambda: None, progress=lambda _: None)
        self.assertTrue(s.shutdown_confirmed)
        self.assertFalse(pico.rail_on)
        self.assertFalse(any(pico.enabled))
        tail = pico.calls[-4:]
        self.assertEqual([c for c, _ in tail], [0x03, 0x15, 0x16, 0x1A])

    def test_local_console_main_saves_confirmed_raised_before_stopping(self):
        pico, clock, session = self.session()
        class Input:
            def poll(self):
                return "raised" if clock.time() >= 21 else None
        original_open = os.open
        def fake_open(path, flags, *args):
            return 999 if str(path) == "/dev/serial/by-id/pico" else original_open(path, flags, *args)
        with tempfile.TemporaryDirectory() as temp:
            file = Path(temp) / "capture.json"
            with patch.object(tool, "NeutralSession", return_value=session), \
                    patch.object(tool, "OperatorInput", return_value=Input()), \
                    patch.object(tool.sys.stdin, "isatty", return_value=True), \
                    patch.object(tool.sys.stdin, "fileno", return_value=888), \
                    patch.object(tool.os, "open", side_effect=fake_open), patch.object(tool.os, "close"), \
                    patch.object(tool.fcntl, "flock"), patch.object(tool.fcntl, "ioctl"), \
                    patch.object(tool.tty, "setraw"), patch.object(tool.termios, "tcflush"), \
                    contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(tool.main(BASE + CONFIRM + ["--servo-count", "18", "--hold-ms", "30000",
                    "--operator-guided-transfer", "--local-cues", "--confirm-catch-support",
                    "--capture-json", str(file)]), 0)
            capture = json.loads(file.read_text())["capture"]
            self.assertTrue(capture["local_led_cues"])
            self.assertTrue(capture["operator_confirmed_raised"])
            self.assertTrue(capture["shutdown_confirmed"])
            self.assertEqual(capture["operator_events"][-1]["event"], "operator_confirmed_raised")
            self.assertTrue(json.loads(out.getvalue().splitlines()[-1])["shutdown_confirmed"])

    def test_guided_no_confirmation_is_bounded_and_faults_still_stop(self):
        for failure in ("timeout", "current", "voltage", "stop", "disconnect"):
            pico, clock, s = self.session()
            events = []
            def poll():
                if not events:
                    return None
                if failure == "current":
                    pico.current = 3.01
                elif failure == "voltage":
                    pico.voltage = 4.4
                elif failure == "stop":
                    return "stop"
                elif failure == "disconnect":
                    raise RuntimeError("operator control disconnected")
            with self.assertRaises(RuntimeError):
                s.run_neutral(None, 18, 30000, 3, operator_transfer=True,
                              operator_poll=poll, progress=events.append)
            self.assertLess(clock.time(), 50)
            self.assertTrue(s.shutdown_confirmed)
            self.assertFalse(pico.rail_on)
            self.assertFalse(any(pico.enabled))
            if failure == "timeout":
                self.assertGreaterEqual(clock.time() - events[0]["elapsed_s"], 30)

    def test_guided_requires_explicit_full_setup_before_io(self):
        for count, hold, poll, progress in ((3, 30000, lambda: None, lambda _: None),
                (18, 1000, lambda: None, lambda _: None),
                (18, 30000, None, lambda _: None), (18, 30000, lambda: None, None)):
            pico, _, s = self.session()
            with self.assertRaises(ValueError):
                s.run_neutral(None, count, hold, 3, operator_transfer=True,
                              operator_poll=poll, progress=progress)
            self.assertFalse(pico.calls)
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            tool.options(BASE + CONFIRM + ["--servo-count", "18", "--hold-ms", "30000",
                "--operator-guided-transfer", "--capture-json", "new.json"])

    def test_guided_premature_confirmation_stops_and_no_transfer_if_deadline_short(self):
        pico, _, s = self.session()
        with self.assertRaisesRegex(RuntimeError, "premature"):
            s.run_neutral(None, 18, 30000, 3, operator_transfer=True,
                          operator_poll=lambda: "raised", progress=lambda _: None)
        self.assertTrue(s.shutdown_confirmed)
        pico, clock, s = self.session()
        original_sleep = clock.sleep
        def slow_sleep(seconds):
            original_sleep(max(seconds, 1.1))
        s.sleep = slow_sleep
        events = []
        with self.assertRaisesRegex(RuntimeError, "insufficient session time"):
            s.run_neutral(None, 18, 30000, 3, operator_transfer=True,
                          operator_poll=lambda: None, progress=events.append)
        self.assertFalse(events)
        self.assertTrue(s.shutdown_confirmed)

    def test_operator_input_fragmented_line_and_eof_and_bad_command(self):
        read_fd, write_fd = os.pipe()
        try:
            operator = tool.OperatorInput(read_fd)
            self.assertIsNone(operator.poll())
            os.write(write_fd, b"rai")
            self.assertIsNone(operator.poll())
            os.write(write_fd, b"sed\n")
            self.assertEqual(operator.poll(), "raised")
            os.write(write_fd, b"stop\n")
            self.assertEqual(operator.poll(), "stop")
            os.write(write_fd, b"go\n")
            with self.assertRaisesRegex(RuntimeError, "requires one"):
                operator.poll()
            os.close(write_fd)
            write_fd = None
            with self.assertRaisesRegex(RuntimeError, "disconnected"):
                operator.poll()
        finally:
            os.close(read_fd)
            if write_fd is not None:
                os.close(write_fd)

    def test_operator_rejects_multiple_queued_or_unbounded_lines(self):
        for data in (b"raised\nraised\n", b"x" * 257):
            read_fd, write_fd = os.pipe()
            try:
                operator = tool.OperatorInput(read_fd)
                os.write(write_fd, data)
                if len(data) > 256:
                    self.assertIsNone(operator.poll())
                with self.assertRaises(RuntimeError):
                    operator.poll()
            finally:
                os.close(read_fd)
                os.close(write_fd)

    def test_old_firmware_no_fallback_or_actuation(self):
        for caps in (4, 6, 14, 46, 70, 102, 130, 255):
            pico, _, s = self.session()
            pico.capabilities = caps
            with self.assertRaisesRegex(RuntimeError, "lacks exact"):
                s.run_neutral(None, 3, 100, 3)
            self.assertEqual([cmd for cmd, _ in pico.calls], [0x10])

    def test_invalid_settings_no_io(self):
        for count, hold, current, interval in ((0, 100, 3, 10), (19, 100, 3, 10),
                (3, 10001, 3, 10), (3, 100, 3.1, 10), (3, 100, float("nan"), 10),
                (3, 100, 3, 1)):
            pico, _, s = self.session()
            with self.assertRaises(ValueError):
                s.run_neutral(None, count, hold, current, interval)
            self.assertFalse(pico.calls)

    def test_current_voltage_nonfinite_faults_stop(self):
        for voltage, current in ((4.4, .1), (5.6, .1), (5.2, 3.01),
                                 (5.2, float("nan")), (float("nan"), .1)):
            pico, _, s = self.session()
            pico.voltage, pico.current = voltage, current
            with self.assertRaises(RuntimeError):
                s.run_neutral(None, 3, 100, 3)
            self.assertTrue(s.shutdown_confirmed)
            self.assertFalse(pico.rail_on)
            self.assertEqual(bytes(pico.enabled), bytes(18))

    def test_unsettled_joint_not_advanced_and_stops(self):
        pico, clock, s = self.session()
        def request(fd, seq, cmd, payload):
            pico.current = .9 if pico.stage else .1
            return pico.request(fd, seq, cmd, payload)
        s.request_fn = request
        with self.assertRaisesRegex(RuntimeError, "did not settle"):
            s.run_neutral(None, 3, 100, 3)
        self.assertEqual(pico.stage, 1)
        self.assertTrue(s.shutdown_confirmed)

    def test_incremental_baseline_and_stable_window(self):
        pico, _, s = self.session()
        def request(fd, seq, cmd, payload):
            pico.current = .05 + .08 * pico.stage
            return pico.request(fd, seq, cmd, payload)
        s.request_fn = request
        r = s.run_neutral(None, 6, 100, 3)
        self.assertGreater(r["stage_events"][-1]["steady_current_a"], .5)
        self.assertTrue(s.shutdown_confirmed)

    def test_wrong_mask_or_target_ack_loss_stops_all(self):
        for fault in ("mask", "ack", "interrupt"):
            pico, _, s = self.session()
            def request(fd, seq, cmd, payload):
                result = pico.request(fd, seq, cmd, payload)
                if cmd == tool.STAGE_COMMAND and payload == b"\x01":
                    if fault == "ack":
                        raise TimeoutError("stage ACK lost")
                    if fault == "interrupt":
                        raise KeyboardInterrupt()
                    pico.enabled[8] = 1
                return result
            s.request_fn = request
            with self.assertRaises((RuntimeError, TimeoutError, KeyboardInterrupt)):
                s.run_neutral(None, 3, 100, 3)
            self.assertTrue(s.shutdown_confirmed)
            self.assertFalse(pico.rail_on)
            self.assertEqual(bytes(pico.enabled), bytes(18))

    def test_cleanup_both_stops_even_lost_relay_ack(self):
        pico, _, s = self.session()
        pico.fail_relay_open = True
        with self.assertRaisesRegex(RuntimeError, "shutdown unconfirmed"):
            s.run_neutral(None, 3, 100, 3)
        self.assertIn((0x15, bytes(18)), pico.calls)
        self.assertFalse(s.shutdown_confirmed)

    def test_malformed_stage_ack_stops_without_next_stage(self):
        pico, _, s = self.session()
        def request(fd, seq, cmd, payload):
            result = pico.request(fd, seq, cmd, payload)
            return b"bad" if cmd == tool.STAGE_COMMAND and payload == b"\x01" else result
        s.request_fn = request
        with self.assertRaisesRegex(RuntimeError, "invalid neutral stage ACK"):
            s.run_neutral(None, 3, 100, 3)
        self.assertEqual(pico.stage, 1)
        self.assertTrue(s.shutdown_confirmed)

    def test_slow_session_deadline_no_automatic_extension(self):
        pico, clock, s = self.session()
        def sleep(seconds):
            clock.sleep(seconds)
            if pico.stage == 1:
                clock.sleep(50)
        s.sleep = sleep
        with self.assertRaisesRegex(RuntimeError, "deadline"):
            s.run_neutral(None, 3, 100, 3)
        self.assertEqual(pico.stage, 1)
        self.assertTrue(s.shutdown_confirmed)

    def test_finite_spikes_prevent_early_advancement(self):
        pico, clock, s = self.session()
        stage_one_start = None
        def request(fd, seq, cmd, payload):
            nonlocal stage_one_start
            if pico.stage == 1 and stage_one_start is None:
                stage_one_start = clock.time()
            pico.current = 1.0 if stage_one_start is not None and \
                clock.time() - stage_one_start < .7 else .1
            return pico.request(fd, seq, cmd, payload)
        s.request_fn = request
        result = s.run_neutral(None, 2, 100, 3)
        first, second = result["stage_events"]
        self.assertGreater(second["elapsed_s"] - first["elapsed_s"], .85)


    def test_no_live_rail_or_outputs_accepted(self):
        for fault in ("outputs", "rail"):
            pico, _, s = self.session()
            if fault == "outputs":
                pico.enabled[8] = 1
            else:
                pico.rail_on = True
            with self.assertRaises(RuntimeError):
                s.run_neutral(None, 3, 100, 3)
            self.assertNotIn(tool.STAGE_COMMAND, [cmd for cmd, _ in pico.calls])

    def test_plan_and_confirmations_and_new_artifact(self):
        with patch.object(tool.os, "open", side_effect=AssertionError("unexpected IO")), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(tool.main(BASE), 0)
        self.assertEqual(json.loads(out.getvalue())["status"], "plan_only_no_serial_access")
        with contextlib.redirect_stderr(io.StringIO()):
            for missing in CONFIRM[1:]:
                with self.assertRaises(SystemExit):
                    tool.options(BASE + [x for x in CONFIRM if x != missing] +
                                 ["--capture-json", "new.json"])
        with tempfile.TemporaryDirectory() as temp:
            file = Path(temp) / "capture.json"
            file.write_text("existing")
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(tool.main(BASE + CONFIRM + ["--capture-json", str(file)]), 1)
            self.assertEqual(file.read_text(), "existing")

    def test_trace_saved_before_compact_output_on_success_and_stop(self):
        for fault in (False, True):
            pico, _, session = self.session()
            if fault:
                pico.current = 3.1
            original_open = os.open
            def fake_open(path, flags, *args):
                return 999 if str(path) == "/dev/serial/by-id/pico" else original_open(path, flags, *args)
            with tempfile.TemporaryDirectory() as temp:
                file = Path(temp) / "capture.json"
                with patch.object(tool, "NeutralSession", return_value=session), \
                        patch.object(tool.os, "open", side_effect=fake_open), \
                        patch.object(tool.os, "close"), patch.object(tool.fcntl, "flock"), \
                        patch.object(tool.fcntl, "ioctl"), patch.object(tool.tty, "setraw"), \
                        patch.object(tool.termios, "tcflush"), \
                        contextlib.redirect_stdout(io.StringIO()) as out, \
                        contextlib.redirect_stderr(io.StringIO()):
                    self.assertEqual(tool.main(BASE + CONFIRM + ["--capture-json", str(file)]),
                                     1 if fault else 0)
                data = json.loads(file.read_text())
                self.assertEqual(data["capture"]["sample_history"], session.sample_history)
                self.assertTrue(data["capture"]["shutdown_confirmed"])
                self.assertNotIn("sample_history", json.loads(out.getvalue()))
                self.assertEqual(file.stat().st_mode & 0o777, 0o600)


if __name__ == "__main__":
    unittest.main()
