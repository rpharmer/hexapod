import contextlib
import io
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from probe_pico_adc_mux_rail_off import MuxProbe, options


class FakePico:
    def __init__(self):
        self.calls = []
        self.rail_v = 0.06
        self.outputs = bytes(18)
        self.voltages = [0.31, 0.07, 0.06]

    def request(self, _fd, _sequence, command, payload):
        self.calls.append((command, payload))
        if command == 0x10:
            return bytes((4, 0, 1, 4))
        if command == 0x16:
            return self.outputs
        if command == 0x14:
            return bytes(78) + struct.pack("<ff", self.rail_v, 0.0)
        if command == 0x07:
            return struct.pack("<f", 3.0)
        if command == 0x06:
            return struct.pack("<f", self.voltages.pop(0))
        raise AssertionError("unexpected command")


class MuxProbeTests(unittest.TestCase):
    def test_only_read_commands_and_first_sample_is_preserved(self):
        pico = FakePico()
        probe = MuxProbe(pico.request)
        probe.handshake(None)
        result = probe.cycle(None)
        self.assertAlmostEqual(result["first_minus_third_v"], 0.25)
        self.assertEqual([command for command, _ in pico.calls],
                         [0x10, 0x16, 0x14, 0x07, 0x14, 0x06, 0x06, 0x06, 0x16, 0x14])
        self.assertEqual(pico.calls[3][1], b"\x05")

    def test_refuses_live_rail_before_sensor_reads(self):
        pico = FakePico()
        pico.rail_v = 0.6
        with self.assertRaisesRegex(RuntimeError, "rail"):
            MuxProbe(pico.request).cycle(None)
        self.assertNotIn(0x07, [command for command, _ in pico.calls])

    def test_refuses_enabled_outputs_before_sensor_reads(self):
        pico = FakePico()
        pico.outputs = bytes((1,)) + bytes(17)
        with self.assertRaisesRegex(RuntimeError, "outputs"):
            MuxProbe(pico.request).cycle(None)
        self.assertNotIn(0x07, [command for command, _ in pico.calls])

    def test_cli_rejects_unstable_device_or_invalid_bounds(self):
        with contextlib.redirect_stderr(io.StringIO()):
            for argv in (["--serial-device", "/dev/ttyACM0"],
                         ["--serial-device", "/dev/serial/by-id/pico", "--cycles", "301"],
                         ["--serial-device", "/dev/serial/by-id/pico", "--sensor-index", "6"]):
                with self.assertRaises(SystemExit):
                    options(argv)


if __name__ == "__main__":
    unittest.main()
