import contextlib
import io
from pathlib import Path
import struct
import sys
import unittest


sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from probe_pico_contacts_rail_off import ReadOnlyContactProbe, options


def state(contacts=(0, 0, 0, 0, 0, 0), rail_v=0.05):
    return struct.pack("<18f", *([0.0] * 18)) + bytes(contacts) + \
        struct.pack("<ff", rail_v, 0.0)


class FakePico:
    def __init__(self):
        self.calls = []
        self.capabilities = 4
        self.outputs = bytes(18)
        self.contacts = (0, 1, 0, 0, 0, 0)
        self.rail_v = 0.05
        self.analog = [0.1, 3.0, 0.2, 0.2, 0.1, 0.1]
        self.second_contacts = None

    def request(self, _fd, sequence, command, payload):
        self.calls.append((sequence, command, payload))
        if command == 0x10:
            return bytes((4, 0, 1, self.capabilities))
        if command == 0x16:
            return self.outputs
        if command == 0x14:
            count = sum(call[1] == 0x14 for call in self.calls)
            contacts = self.second_contacts if count == 2 and self.second_contacts else self.contacts
            return state(contacts, self.rail_v)
        if command == 0x07:
            return struct.pack("<f", self.analog[payload[0]])
        raise AssertionError("writer or unsupported command")


class ContactProbeTests(unittest.TestCase):
    def test_only_safe_read_commands_and_six_analog_values(self):
        pico = FakePico()
        probe = ReadOnlyContactProbe(pico.request)
        self.assertEqual(probe.handshake(None), 4)
        sample = probe.snapshot(None)
        self.assertEqual(sample["contact_bits"], [0, 1, 0, 0, 0, 0])
        self.assertTrue(sample["coherent_contact_scan"])
        self.assertAlmostEqual(sample["sensor_volts"][1], 3.0)
        self.assertFalse(sample["physical_foot_mapping_verified"])
        self.assertEqual([call[1] for call in pico.calls],
                         [0x10, 0x16, 0x14, *([0x07] * 6), 0x16, 0x14])
        self.assertEqual([call[2] for call in pico.calls if call[1] == 0x07],
                         [bytes((index,)) for index in range(6)])

    def test_missing_safe_boot_or_live_outputs_refuse_sensor_read(self):
        pico = FakePico()
        pico.capabilities = 0
        with self.assertRaisesRegex(RuntimeError, "safe-boot"):
            ReadOnlyContactProbe(pico.request).handshake(None)
        pico = FakePico()
        pico.outputs = bytes((1,)) + bytes(17)
        with self.assertRaisesRegex(RuntimeError, "outputs"):
            ReadOnlyContactProbe(pico.request).snapshot(None)
        self.assertNotIn(0x07, [call[1] for call in pico.calls])

    def test_rail_or_invalid_analog_refuses_snapshot(self):
        pico = FakePico()
        pico.rail_v = 0.6
        with self.assertRaisesRegex(RuntimeError, "rail"):
            ReadOnlyContactProbe(pico.request).snapshot(None)
        self.assertNotIn(0x07, [call[1] for call in pico.calls])
        pico = FakePico()
        pico.analog[2] = float("nan")
        with self.assertRaisesRegex(RuntimeError, "non-finite"):
            ReadOnlyContactProbe(pico.request).snapshot(None)

    def test_contact_change_inside_scan_is_labelled_incoherent(self):
        pico = FakePico()
        pico.second_contacts = (0, 0, 0, 0, 0, 0)
        sample = ReadOnlyContactProbe(pico.request).snapshot(None)
        self.assertFalse(sample["coherent_contact_scan"])
        self.assertEqual(sample["contact_bits_before"], [0, 1, 0, 0, 0, 0])
        self.assertEqual(sample["contact_bits"], [0] * 6)

    def test_cli_is_limited_to_stable_device_and_rail_off(self):
        with contextlib.redirect_stderr(io.StringIO()):
            for args in (["--serial-device", "/dev/ttyACM0"],
                         ["--serial-device", "/dev/serial/by-id/test", "--max-rail-v", "1"],
                         ["--serial-device", "/dev/serial/by-id/test", "--duration-s", "100"]):
                with self.assertRaises(SystemExit):
                    options(args)


if __name__ == "__main__":
    unittest.main()
