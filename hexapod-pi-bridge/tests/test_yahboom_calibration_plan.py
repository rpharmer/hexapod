import json
import subprocess
import sys
import unittest

BIN = sys.argv.pop(1)


class Preview(unittest.TestCase):
    def test_previews_are_write_free(self):
        for kind, expected in (("gyro-accelerometer", "7e230770015f78"), ("magnetometer", "7e230771015f79")):
            result = subprocess.run([BIN, "--kind", kind], capture_output=True, text=True, timeout=2)
            self.assertEqual(result.returncode, 0, result.stderr)
            data = json.loads(result.stdout)
            self.assertEqual(data["command_hex"], expected)
            for flag in ("hardware_opened", "transmits", "execute_available", "clear_reset_available", "coefficient_backup_available", "capture_expiry_cancels_calibration"):
                self.assertFalse(data[flag])
            self.assertTrue(data["requires_separate_operator_authorization"])

    def test_no_transport_or_unsupported_operation_options(self):
        for args in ([], ["--kind", "temperature"], ["--kind", "clear"], ["--kind", "reset"],
                     ["--kind", "magnetometer", "--execute"], ["--kind", "magnetometer", "--serial-device", "/dev/null"],
                     ["--kind", "gyro-accelerometer", "--duration-s", "601"], ["--kind", "magnetometer", "--duration-s", "0"],
                     ["--kind", "magnetometer", "--duration-s", "nan"], ["--kind", "magnetometer", "--kind", "gyro-accelerometer"]):
            result = subprocess.run([BIN] + args, capture_output=True, text=True, timeout=2)
            self.assertNotEqual(result.returncode, 0, args)


if __name__ == "__main__":
    unittest.main()
