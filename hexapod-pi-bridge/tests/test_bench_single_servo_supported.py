import contextlib
import io
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from bench_single_servo_supported import BenchSession, options


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def time(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class FakePico:
    def __init__(self):
        self.calls = []
        self.enabled = bytearray(18)
        self.rail_on = False
        self.voltage = 5.2
        self.current = 0.2
        self.angle = None
        self.capabilities = 0x0E
        self.fail_relay_open = False
        self.enabled_history = []
        self.startup_low_reads = 0

    def request(self, _fd, _seq, command, payload):
        self.calls.append((command, payload))
        if command == 0x10:
            return bytes((4, 0, 1, self.capabilities))
        if command == 0x16:
            self.enabled_history.append(bytes(self.enabled))
            return bytes(self.enabled)
        if command == 0x14:
            if self.rail_on and self.startup_low_reads:
                self.startup_low_reads -= 1
                return bytes(78) + struct.pack("<ff", 0.06, 0.0)
            return bytes(78) + struct.pack("<ff",
                                           self.voltage if self.rail_on else 0.06,
                                           self.current if self.rail_on else 0.0)
        if command == 0x1B:
            index, self.angle = struct.unpack("<Bf", payload)
            self.enabled[index] = 1
            return b""
        if command == 0x03:
            if payload == b"\x00" and self.fail_relay_open:
                raise TimeoutError("relay-open ACK lost")
            self.rail_on = payload == b"\x01"
            return b""
        if command == 0x15:
            self.enabled[:] = payload
            return b""
        raise AssertionError(f"unexpected command {command}")


class BenchTests(unittest.TestCase):
    def test_visible_step_old_firmware_is_rejected_before_actuation(self):
        pico = FakePico()
        clock = FakeClock()
        session = BenchSession(pico.request, clock.time, clock.sleep)
        with self.assertRaisesRegex(RuntimeError, "lacks isolated bench"):
            session.run(None, 5, 0, 0.122, 500, 3, visible_step=True)
        self.assertEqual([command for command, _ in pico.calls], [0x10])
        self.assertFalse(pico.rail_on)

    def test_visible_step_only_moves_selected_joint_then_returns(self):
        pico = FakePico()
        pico.capabilities = 0x2E
        clock = FakeClock()
        session = BenchSession(pico.request, clock.time, clock.sleep)
        result = session.run(None, 5, 0, 0.122, 500, 3,
                             sample_interval_ms=10, visible_step=True)
        self.assertEqual(result["granted_capabilities"], 0x2E)
        self.assertTrue(result["visible_step"])
        self.assertTrue(result["angle_step_acknowledged"])
        targets = [struct.unpack("<Bf", p) for command, p in pico.calls if command == 0x1B]
        self.assertTrue(all(index == 5 for index, _ in targets))
        self.assertEqual({round(angle, 3) for _, angle in targets}, {0, 0.122})
        self.assertEqual(targets[-1][1], 0)
        self.assertTrue(all(sum(mask) <= 1 for mask in pico.enabled_history))
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)

    def test_visible_step_is_explicit_and_bounded(self):
        base = ["--serial-device", "/dev/serial/by-id/pico", "--joint-index", "5",
                "--observed-start-rad", "0", "--delta-rad", "0.122", "--max-current-a", "3"]
        self.assertTrue(options(base + ["--visible-step"]).visible_step)
        with contextlib.redirect_stderr(io.StringIO()):
            for args in (base, base + ["--visible-step", "--delta-rad", "0.123"],
                         base + ["--visible-step", "--hold-only"],
                         base + ["--visible-step", "--unloaded-statistics"],
                         base + ["--visible-step", "--extended-hold"],
                         base + ["--visible-step", "--observed-start-rad", "0.7"],
                         base + ["--visible-step", "--transient-current-a", "3"]):
                with self.assertRaises(SystemExit):
                    options(args)
        pico = FakePico()
        clock = FakeClock()
        with self.assertRaises(ValueError):
            BenchSession(pico.request, clock.time, clock.sleep).run(
                None, 5, 0, 0.122, 500, 3)
        self.assertEqual(pico.calls, [])

    def test_visible_step_preserves_immediate_current_stop(self):
        pico = FakePico()
        pico.capabilities = 0x2E
        clock = FakeClock()
        def request(*args):
            if args[2] == 0x14 and pico.rail_on and pico.angle > 0.1:
                pico.current = 3.1
            return pico.request(*args)
        session = BenchSession(request, clock.time, clock.sleep)
        with self.assertRaisesRegex(RuntimeError, "during small_move"):
            session.run(None, 5, 0, 0.122, 500, 3, visible_step=True)
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)
        self.assertEqual(bytes(pico.enabled), bytes(18))

    def test_extended_hold_is_explicit_and_cannot_extend_angle_steps(self):
        base = ["--serial-device", "/dev/serial/by-id/pico", "--joint-index", "5",
                "--observed-start-rad", "0", "--hold-only", "--max-current-a", "3",
                "--hold-ms", "1000"]
        self.assertTrue(options(base + ["--extended-hold"]).extended_hold)
        with contextlib.redirect_stderr(io.StringIO()):
            for args in (base, base + ["--extended-hold", "--hold-ms", "1001"],
                         base + ["--extended-hold", "--transient-current-a", "3"],
                         [x for x in base if x != "--hold-only"] +
                         ["--delta-rad", "0.02", "--extended-hold"]):
                with self.assertRaises(SystemExit):
                    options(args)

    def test_extended_hold_collects_settling_without_angle_change(self):
        pico, clock, session = self.run_transient_hold(
            lambda t: 2.1 if 0.08 <= t < 0.3 else 0.08)
        result = session.run(None, 5, 0, 0, 1000, 3, hold_only=True,
                             sample_interval_ms=10, extended_hold=True)
        self.assertGreaterEqual(clock.now, 1)
        self.assertFalse(result["angle_step_acknowledged"])
        self.assertAlmostEqual(result["max_current_a"], 2.1, places=5)
        self.assertEqual(result["hold_ms_each_phase"], 1000)
        self.assertTrue(result["extended_hold"])
        self.assertLess(result["sample_history"][-1]["current_a"], 0.1)
        self.assertTrue(all(sum(mask) <= 1 for mask in pico.enabled_history))
        targets = [struct.unpack("<Bf", payload) for command, payload in pico.calls
                   if command == 0x1B]
        self.assertTrue(all(index == 5 and angle == 0 for index, angle in targets))
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)

    def test_extended_hold_keeps_absolute_current_and_voltage_stops(self):
        for over_current in (True, False):
            pico, clock, session = self.run_transient_hold(
                lambda t: 3.1 if t >= 0.1 and over_current else 0.08)
            if not over_current:
                pico.voltage = 4.4
            with self.assertRaisesRegex(RuntimeError, "supply outside"):
                session.run(None, 5, 0, 0, 1000, 3, hold_only=True,
                            sample_interval_ms=10, extended_hold=True)
            self.assertLess(clock.now, 0.2)
            self.assertTrue(session.shutdown_confirmed)
            self.assertFalse(pico.rail_on)

    def test_extended_hold_runtime_rejects_unreviewed_duration_before_io(self):
        pico = FakePico()
        clock = FakeClock()
        session = BenchSession(pico.request, clock.time, clock.sleep)
        with self.assertRaises(ValueError):
            session.run(None, 5, 0, 0, 1000, 3, hold_only=True)
        self.assertEqual(pico.calls, [])

    def test_powered_baseline_keeps_pwm_off_until_motor_enable(self):
        pico = FakePico()
        pico.capabilities = 0x1E
        clock = FakeClock()
        samples = []

        def request(*args):
            if args[2] == 0x14 and pico.rail_on:
                samples.append((clock.now, sum(pico.enabled)))
            return pico.request(*args)

        session = BenchSession(request, clock.time, clock.sleep)
        result = session.run(None, 5, 0, 0.02, 100, 1,
                             sample_interval_ms=10, powered_baseline_ms=100)
        first_on = next(t for t, enabled in samples if enabled)
        self.assertGreaterEqual(first_on, 0.1)
        phases = {s["phase"] for s in result["sample_history"]}
        self.assertTrue({"rail_startup_pwm_off", "powered_pwm_off", "motor_enable",
                         "small_move", "return"}.issubset(phases))
        self.assertNotIn("start", phases)
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)
        self.assertEqual(bytes(pico.enabled), bytes(18))

    def test_old_firmware_cannot_start_powered_baseline(self):
        pico = FakePico()
        clock = FakeClock()
        with self.assertRaisesRegex(RuntimeError, "lacks isolated bench"):
            BenchSession(pico.request, clock.time, clock.sleep).run(
                None, 5, 0, 0.02, 100, 1, powered_baseline_ms=100)
        self.assertNotIn(0x1B, [command for command, _ in pico.calls])
        self.assertFalse(pico.rail_on)

    def test_powered_baseline_is_included_in_overall_peak(self):
        pico = FakePico()
        pico.capabilities = 0x1E
        clock = FakeClock()

        def request(*args):
            if args[2] == 0x14 and pico.rail_on:
                pico.current = 0.9 if sum(pico.enabled) == 0 else 0.08
            return pico.request(*args)

        result = BenchSession(request, clock.time, clock.sleep).run(
            None, 5, 0, 0.02, 100, 1, powered_baseline_ms=100)
        self.assertAlmostEqual(result["max_current_a"], 0.9, places=5)

    def test_powered_baseline_cli_is_bounded_and_unloaded_only(self):
        base = ["--serial-device", "/dev/serial/by-id/pico", "--joint-index", "5",
                "--observed-start-rad", "0", "--delta-rad", "0.02",
                "--max-current-a", "1", "--unloaded-statistics"]
        self.assertEqual(options(base + ["--powered-baseline-ms", "100"]).powered_baseline_ms, 100)
        with contextlib.redirect_stderr(io.StringIO()):
            for extra in (["--powered-baseline-ms", "101"],
                          ["--powered-baseline-ms", "49"],
                          ["--powered-baseline-ms", "100", "--execute",
                           "--confirm-robot-supported", "--confirm-cutoff-operator-ready",
                           "--confirm-start-angle-observed"]):
                with self.assertRaises(SystemExit):
                    options(base + extra)
            with self.assertRaises(SystemExit):
                options(base[:-1] + ["--powered-baseline-ms", "100"])

    def test_late_baseline_aborts_without_powered_target(self):
        pico = FakePico()
        pico.capabilities = 0x1E
        clock = FakeClock()

        def request(*args):
            if args[2] == 0x14 and pico.rail_on:
                clock.now += 0.15
            return pico.request(*args)

        session = BenchSession(request, clock.time, clock.sleep)
        with self.assertRaisesRegex(RuntimeError, "watchdog margin"):
            session.run(None, 5, 0, 0.02, 100, 1, powered_baseline_ms=100)
        self.assertEqual(sum(command == 0x1B for command, _ in pico.calls), 1)
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)

    def test_slow_preparation_ack_does_not_extend_enable_margin(self):
        pico = FakePico()
        pico.capabilities = 0x1E
        clock = FakeClock()

        def request(*args):
            if args[2] == 0x1B:
                clock.now += 0.15
            return pico.request(*args)

        session = BenchSession(request, clock.time, clock.sleep)
        with self.assertRaisesRegex(RuntimeError, "watchdog margin"):
            session.run(None, 5, 0, 0.02, 100, 1, powered_baseline_ms=100)
        self.assertEqual(sum(command == 0x1B for command, _ in pico.calls), 1)
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)

    def test_powered_baseline_fault_does_not_use_motor_transient_allowance(self):
        pico = FakePico()
        pico.capabilities = 0x1E
        pico.current = 1.5
        clock = FakeClock()
        session = BenchSession(pico.request, clock.time, clock.sleep)
        with self.assertRaisesRegex(RuntimeError, "supply outside"):
            session.run(None, 5, 0, 0.02, 100, 1, transient_current_a=3,
                        transient_ms=100, powered_baseline_ms=100)
        self.assertEqual(sum(command == 0x1B for command, _ in pico.calls), 1)
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)

    def run_trial(self, pico):
        clock = FakeClock()
        return BenchSession(pico.request, clock.time, clock.sleep).run(
            None, 4, 0.1, 0.02, 100, 1.0)

    def test_only_selected_output_is_enabled_and_cleanup_opens_relay(self):
        pico = FakePico()
        result = self.run_trial(pico)
        self.assertEqual(result["status"], "bench_trial_completed_not_motion_qualified")
        self.assertEqual(result["enabled_channels_during_trial"], 1)
        self.assertFalse(pico.rail_on)
        self.assertEqual(bytes(pico.enabled), bytes(18))
        self.assertTrue(any(mask[4] == 1 for mask in pico.enabled_history))
        self.assertTrue(all(sum(mask) <= 1 for mask in pico.enabled_history))
        self.assertEqual({command for command, _ in pico.calls},
                         {0x10, 0x16, 0x14, 0x1B, 0x03, 0x15})
        self.assertEqual([payload for command, payload in pico.calls if command == 0x03],
                         [b"\x01", b"\x00"])

    def test_supply_fault_still_disables_and_opens(self):
        pico = FakePico()
        pico.voltage = 4.0
        with self.assertRaisesRegex(RuntimeError, "supply outside"):
            self.run_trial(pico)
        self.assertFalse(pico.rail_on)
        self.assertEqual(bytes(pico.enabled), bytes(18))

    def test_start_current_stop_records_sample_before_any_angle_step(self):
        pico = FakePico()
        clock = FakeClock()
        powered_reads = 0

        def request(*args):
            nonlocal powered_reads
            if args[2] == 0x14 and pico.rail_on:
                powered_reads += 1
                if powered_reads == 2:
                    pico.current = 1.779
            return pico.request(*args)

        session = BenchSession(request, clock.time, clock.sleep)
        with self.assertRaisesRegex(RuntimeError, "during start at 0.100 rad"):
            session.run(None, 4, 0.1, 0.02, 100, 1.0)
        sample = session.sample_history[-1]
        self.assertEqual(sample["phase"], "start")
        self.assertAlmostEqual(sample["current_a"], 1.779, places=5)
        self.assertFalse(session.angle_step_acknowledged)
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)
        self.assertEqual(bytes(pico.enabled), bytes(18))

    def test_success_peak_includes_powerup_current(self):
        pico = FakePico()
        clock = FakeClock()
        powered_reads = 0

        def request(*args):
            nonlocal powered_reads
            if args[2] == 0x14 and pico.rail_on:
                powered_reads += 1
                pico.current = 0.9 if powered_reads == 1 else 0.2
            return pico.request(*args)

        result = BenchSession(request, clock.time, clock.sleep).run(
            None, 4, 0.1, 0.02, 100, 1.0)
        self.assertAlmostEqual(result["max_current_a"], 0.9, places=5)
        self.assertAlmostEqual(result["startup_peak_current_a"], 0.9, places=5)
        self.assertEqual(result["sample_history"][0]["phase"], "relay_startup")

    def test_move_current_stop_identifies_acknowledged_angle_step(self):
        pico = FakePico()
        clock = FakeClock()

        def request(*args):
            if args[2] == 0x14 and pico.rail_on and pico.angle > 0.11:
                pico.current = 1.779
            return pico.request(*args)

        session = BenchSession(request, clock.time, clock.sleep)
        with self.assertRaisesRegex(RuntimeError, "during small_move at 0.120 rad"):
            session.run(None, 4, 0.1, 0.02, 100, 1.0)
        sample = session.sample_history[-1]
        self.assertEqual(sample["phase"], "small_move")
        self.assertAlmostEqual(sample["commanded_angle_rad"], 0.12)
        self.assertGreaterEqual(sample["elapsed_s"], 0.1)
        self.assertTrue(session.angle_step_acknowledged)
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)
        self.assertEqual(bytes(pico.enabled), bytes(18))

    def test_hold_only_never_requests_a_second_angle(self):
        pico = FakePico()
        clock = FakeClock()
        result = BenchSession(pico.request, clock.time, clock.sleep).run(
            None, 5, 0.0, 0.0, 100, 1.0, hold_only=True)
        self.assertEqual(result["status"],
                         "bench_hold_completed_not_motion_qualified")
        angles = [struct.unpack("<Bf", payload) for command, payload in pico.calls
                  if command == 0x1B]
        self.assertTrue(angles)
        self.assertTrue(all(index == 5 and angle == 0.0 for index, angle in angles))
        self.assertGreaterEqual(clock.now, 0.10)
        self.assertFalse(pico.rail_on)
        self.assertEqual(bytes(pico.enabled), bytes(18))

    def test_relay_startup_waits_for_voltage_without_angle_step(self):
        pico = FakePico()
        pico.startup_low_reads = 3
        clock = FakeClock()
        result = BenchSession(pico.request, clock.time, clock.sleep).run(
            None, 5, 0.0, 0.0, 100, 1.0, hold_only=True)
        self.assertEqual(result["rail_startup_samples"], 4)
        self.assertGreaterEqual(clock.now, 0.13)
        self.assertFalse(pico.rail_on)
        self.assertEqual(bytes(pico.enabled), bytes(18))

    def test_rail_never_rises_aborts_and_opens_relay(self):
        pico = FakePico()
        pico.startup_low_reads = 20
        clock = FakeClock()
        with self.assertRaisesRegex(RuntimeError, "rail did not rise"):
            BenchSession(pico.request, clock.time, clock.sleep).run(
                None, 5, 0.0, 0.0, 100, 1.0, hold_only=True)
        self.assertFalse(pico.rail_on)
        self.assertEqual(bytes(pico.enabled), bytes(18))

    def test_missing_capability_never_sends_target(self):
        pico = FakePico()
        pico.capabilities = 0x06
        with self.assertRaisesRegex(RuntimeError, "lacks isolated bench"):
            self.run_trial(pico)
        self.assertNotIn(0x1B, [command for command, _ in pico.calls])

    def test_shutdown_attempts_disable_even_if_relay_ack_lost(self):
        pico = FakePico()
        pico.fail_relay_open = True
        with self.assertRaisesRegex(RuntimeError, "software shutdown unconfirmed"):
            self.run_trial(pico)
        self.assertIn((0x15, bytes(18)), pico.calls)

    def test_execute_is_opt_in_and_parameters_are_bounded(self):
        base = ["--serial-device", "/dev/serial/by-id/pico", "--joint-index", "4",
                "--observed-start-rad", "0.1", "--delta-rad", "0.02",
                "--max-current-a", "1.0"]
        self.assertFalse(options(base).execute)
        hold = ["--serial-device", "/dev/serial/by-id/pico", "--joint-index", "5",
                "--observed-start-rad", "0.0", "--max-current-a", "1.0",
                "--hold-only"]
        self.assertTrue(options(hold).hold_only)
        with contextlib.redirect_stderr(io.StringIO()):
            for extra in (["--execute"], ["--delta-rad", "0.1"],
                          ["--joint-index", "18"], ["--hold-ms", "1000"],
                          ["--observed-start-rad", "0.8"]):
                with self.assertRaises(SystemExit):
                    options(base + extra)
            with self.assertRaises(SystemExit):
                options(hold + ["--delta-rad", "0.01"])
            with self.assertRaises(SystemExit):
                options(hold[:-1])

    def run_transient_hold(self, current_at_time):
        pico = FakePico()
        clock = FakeClock()

        def request(*args):
            if args[2] == 0x14 and pico.rail_on:
                pico.current = current_at_time(clock.now)
            return pico.request(*args)

        session = BenchSession(request, clock.time, clock.sleep)
        return pico, clock, session

    def test_short_peak_can_settle_during_longer_hold(self):
        pico, clock, session = self.run_transient_hold(
            lambda t: 1.8 if 0.08 <= t < 0.14 else 0.08)
        result = session.run(None, 5, 0.0, 0.0, 500, 1.0, hold_only=True,
                             transient_current_a=3.0, transient_ms=100,
                             sample_interval_ms=10)
        self.assertAlmostEqual(result["max_current_a"], 1.8, places=5)
        self.assertLess(result["max_over_limit_s"], 0.1)
        self.assertLess(result["sample_history"][-1]["current_a"], 1.0)
        self.assertFalse(result["angle_step_acknowledged"])
        self.assertGreaterEqual(clock.now, 0.5)
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)

    def test_sustained_high_current_stops_before_long_hold_finishes(self):
        pico, clock, session = self.run_transient_hold(
            lambda t: 1.8 if t >= 0.08 else 0.08)
        with self.assertRaisesRegex(RuntimeError, "supply outside bench envelope"):
            session.run(None, 5, 0.0, 0.0, 500, 1.0, hold_only=True,
                        transient_current_a=3.0, transient_ms=100,
                        sample_interval_ms=10)
        self.assertGreaterEqual(session.max_over_limit_s, 0.1)
        self.assertLess(clock.now, 0.21)
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)
        self.assertEqual(bytes(pico.enabled), bytes(18))

    def test_absolute_peak_limit_still_stops_immediately(self):
        pico, clock, session = self.run_transient_hold(
            lambda t: 3.1 if t >= 0.08 else 0.08)
        with self.assertRaisesRegex(RuntimeError, "supply outside bench envelope"):
            session.run(None, 5, 0.0, 0.0, 500, 1.0, hold_only=True,
                        transient_current_a=3.0, transient_ms=100,
                        sample_interval_ms=10)
        self.assertLess(clock.now, 0.1)
        self.assertTrue(session.shutdown_confirmed)
        self.assertFalse(pico.rail_on)

    def test_transient_policy_is_explicit_and_hold_only(self):
        base = ["--serial-device", "/dev/serial/by-id/pico", "--joint-index", "5",
                "--observed-start-rad", "0", "--hold-only", "--max-current-a", "1"]
        valid = ["--transient-current-a", "3", "--transient-ms", "100",
                 "--sample-interval-ms", "10"]
        args = options(base + valid)
        self.assertEqual(args.transient_ms, 100)
        with contextlib.redirect_stderr(io.StringIO()):
            for extra in (["--transient-current-a", "3"],
                          ["--transient-ms", "100"],
                          valid + ["--transient-current-a", "3.1"],
                          valid + ["--transient-ms", "151"],
                          ["--sample-interval-ms", "0"]):
                with self.assertRaises(SystemExit):
                    options(base + extra)
            with self.assertRaises(SystemExit):
                options([x for x in base if x != "--hold-only"] +
                        ["--delta-rad", "0.02"] + valid)

    def test_unloaded_spare_confirmation_does_not_claim_observed_angle(self):
        base = ["--serial-device", "/dev/serial/by-id/pico", "--joint-index", "5",
                "--observed-start-rad", "0", "--hold-only", "--max-current-a", "1",
                "--transient-current-a", "3", "--transient-ms", "100", "--execute",
                "--confirm-robot-supported", "--confirm-cutoff-operator-ready"]
        args = options(base + ["--confirm-servo-unloaded"])
        self.assertFalse(args.confirm_start_angle_observed)
        self.assertTrue(args.confirm_servo_unloaded)
        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                options(base + ["--confirm-start-angle-observed"])

    def test_statistics_path_keeps_one_output_and_rail_on_across_target_phases(self):
        pico = FakePico()
        clock = FakeClock()
        session = BenchSession(pico.request, clock.time, clock.sleep)
        result = session.run(None, 5, 0.0, 0.02, 500, 1.0,
                             transient_current_a=3.0, transient_ms=100,
                             sample_interval_ms=10)
        self.assertEqual({s["phase"] for s in result["sample_history"]},
                         {"relay_startup", "start", "small_move", "return"})
        self.assertTrue(result["angle_step_acknowledged"])
        self.assertEqual([payload for command, payload in pico.calls if command == 0x03],
                         [b"\x01", b"\x00"])
        self.assertTrue(all(sum(mask) <= 1 for mask in pico.enabled_history))
        self.assertGreaterEqual(clock.now, 1.5)
        self.assertTrue(session.shutdown_confirmed)

    def test_statistics_execution_requires_unloaded_confirmation(self):
        base = ["--serial-device", "/dev/serial/by-id/pico", "--joint-index", "5",
                "--observed-start-rad", "0", "--delta-rad", "0.02",
                "--max-current-a", "1", "--transient-current-a", "3",
                "--transient-ms", "100", "--unloaded-statistics", "--execute",
                "--confirm-robot-supported", "--confirm-cutoff-operator-ready"]
        self.assertTrue(options(base + ["--confirm-servo-unloaded"]).unloaded_statistics)
        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                options(base + ["--confirm-start-angle-observed"])
            with self.assertRaises(SystemExit):
                options(base + ["--confirm-servo-unloaded", "--hold-only"])


if __name__ == "__main__":
    unittest.main()
