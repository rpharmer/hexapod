import contextlib
import io
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from bench_relay_only_supported import RelayOnlyProbe, options


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def time(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def probe(pico):
    clock = FakeClock()
    return RelayOnlyProbe(pico.request, clock.sleep, clock.time)


class FakePico:
    def __init__(self):
        self.calls = []
        self.rail_on = False
        self.outputs = bytes(18)
        self.fail_powered_read = False
        self.post_open_voltage = None
        self.had_pulse = False

    def request(self, _fd, _sequence, command, payload):
        self.calls.append((command, payload))
        if command == 0x10:
            return bytes((4, 0, 1, 4))
        if command == 0x16:
            return self.outputs
        if command == 0x03:
            self.rail_on = payload == b"\x01"
            self.had_pulse = self.had_pulse or self.rail_on
            return b""
        if command == 0x14:
            if self.rail_on and self.fail_powered_read:
                raise TimeoutError("powered state read failed")
            voltage = 5.0 if self.rail_on else 0.06
            if self.had_pulse and not self.rail_on and self.post_open_voltage is not None:
                voltage = (self.post_open_voltage.pop(0)
                           if isinstance(self.post_open_voltage, list)
                           else self.post_open_voltage)
            return bytes(78) + struct.pack("<ff", voltage,
                                           0.1 if self.rail_on else 0.0)
        raise AssertionError("unexpected command")


class RelayOnlyTests(unittest.TestCase):
    def test_pulse_uses_no_servo_enable_or_target_and_opens_relay(self):
        pico = FakePico()
        result = probe(pico).run(None)
        self.assertEqual(result["status"], "relay_only_observation_pass")
        self.assertFalse(result["qualified_for_servo_motion"])
        self.assertFalse(pico.rail_on)
        self.assertEqual([payload for command, payload in pico.calls if command == 0x03],
                         [b"\x01", b"\x00"])
        self.assertTrue({command for command, _ in pico.calls} <= {0x10, 0x16, 0x14, 0x03})

    def test_powered_read_failure_still_opens_relay(self):
        pico = FakePico()
        pico.fail_powered_read = True
        with self.assertRaisesRegex(TimeoutError, "powered state"):
            probe(pico).run(None)
        self.assertFalse(pico.rail_on)
        self.assertEqual(pico.calls[-1], (0x03, b"\x00"))

    def test_enabled_output_stops_before_relay_close(self):
        pico = FakePico()
        pico.outputs = bytes((1,)) + bytes(17)
        with self.assertRaisesRegex(RuntimeError, "output enabled"):
            probe(pico).run(None)
        self.assertNotIn((0x03, b"\x01"), pico.calls)

    def test_post_open_residual_reports_the_during_pulse_voltage(self):
        pico = FakePico()
        pico.post_open_voltage = 1.2
        with self.assertRaisesRegex(RuntimeError, "during_pulse=.*5.0"):
            probe(pico).run(None)
        self.assertFalse(pico.rail_on)

    def test_post_open_capacitor_discharge_is_observed_before_pass(self):
        pico = FakePico()
        pico.post_open_voltage = [1.2, 0.8, 0.3]
        result = probe(pico).run(None)
        self.assertEqual(result["post_samples"], 3)
        self.assertAlmostEqual(result["post"]["rail_voltage_v"], 0.3)
        self.assertFalse(pico.rail_on)

    def test_transient_current_is_captured_and_stops_before_end(self):
        pico = FakePico()
        clock = FakeClock()

        def request(*args):
            result = pico.request(*args)
            if args[2] == 0x14 and pico.rail_on and clock.now >= 0.09:
                return bytes(78) + struct.pack("<ff", 4.8, 1.7)
            return result

        session = RelayOnlyProbe(request, clock.sleep, clock.time)
        with self.assertRaisesRegex(RuntimeError, "relay pulse outside voltage/current"):
            session.run(None, pulse_ms=200)
        self.assertLess(clock.now, 0.2)
        self.assertAlmostEqual(session.sample_history[-1]["rail_current_a"], 1.7,
                               places=5)
        self.assertTrue(session.relay_open_acknowledged)
        self.assertFalse(pico.rail_on)

    def test_startup_low_voltage_is_recorded_without_early_rejection(self):
        pico = FakePico()
        clock = FakeClock()

        def request(*args):
            result = pico.request(*args)
            if args[2] == 0x14 and pico.rail_on and clock.now < 0.02:
                return bytes(78) + struct.pack("<ff", 0.06, 0.0)
            return result

        result = RelayOnlyProbe(request, clock.sleep, clock.time).run(None)
        self.assertEqual(result["status"], "relay_only_observation_pass")
        self.assertLess(result["sample_history"][0]["rail_voltage_v"], 0.5)
        self.assertGreaterEqual(result["sample_history"][-1]["elapsed_s"], 0.2)
        self.assertFalse(pico.rail_on)

    def test_explicit_operator_confirmations_required(self):
        with contextlib.redirect_stderr(io.StringIO()):
            for argv in (["--serial-device", "/dev/ttyACM0"],
                         ["--serial-device", "/dev/serial/by-id/pico"],
                         ["--serial-device", "/dev/serial/by-id/pico",
                          "--confirm-robot-supported", "--confirm-cutoff-operator-ready",
                          "--pulse-ms", "1000"]):
                with self.assertRaises(SystemExit):
                    options(argv)


if __name__ == "__main__":
    unittest.main()
