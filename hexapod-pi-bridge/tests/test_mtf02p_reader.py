import importlib.util
import json
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import sys
import time
import unittest


TOOLS = Path(__file__).parents[1] / "tools"
SCRIPT = TOOLS / "read_mtf02p_linux.py"


def frame(sensor_ms=100):
    payload = struct.pack("<IIBBBBhhBBH", sensor_ms, 140, 10, 1, 0, 0,
                          100, -50, 60, 0, 0)
    prefix = bytes((0xEF, 1, 2, 0x51, 1, len(payload))) + payload
    return prefix + bytes((sum(prefix) & 0xFF,))


class ReaderTests(unittest.TestCase):
    def test_cli_fails_closed_without_explicit_stable_device(self):
        for args in (("--serial-device", "/dev/ttyAMA0"),
                     ("--serial-device", "relative"),
                     ("--serial-device", "/dev/serial/by-id/fake", "--stale-after-ms", "0")):
            result = subprocess.run([sys.executable, str(SCRIPT), *args],
                                    capture_output=True, text=True, timeout=5)
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse(result.stdout)

    def test_pty_capture_no_device_writes_and_unqualified_jsonl(self):
        master, slave = pty.openpty()
        path = os.ttyname(slave)
        process = subprocess.Popen(
            [sys.executable, str(SCRIPT), "--serial-device", path,
             "--allow-unstable-device", "--status-period-ms", "50",
             "--duration-s", "0.8", "--include-raw-chunks"], stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, bufsize=0)
        try:
            # Wait until the reader owns the PTY before sending synthetic bytes.
            output = bytearray()
            deadline = time.monotonic() + 2
            while b'"event":"connected"' not in output and time.monotonic() < deadline:
                ready, _, _ = select.select([process.stdout], [], [], 0.1)
                if ready:
                    output.extend(os.read(process.stdout.fileno(), 65536))
            self.assertIn(b'"event":"connected"', output, output.decode(errors="replace"))
            os.write(master, b"other-protocol-noise" + frame()[:10])
            os.write(master, frame()[10:])
            ready, _, _ = select.select([master], [], [], 0.05)
            self.assertFalse(ready, "reader wrote bytes to the sensor PTY")
            stdout, stderr = process.communicate(timeout=3)
            records = [json.loads(line) for line in (bytes(output) + stdout).splitlines()]
            samples = [record for record in records if record["record"] == "sample"]
            self.assertEqual(process.returncode, 0, stderr)
            self.assertEqual(len(samples), 1)
            self.assertEqual(samples[0]["velocity_candidate_sensor_mps"], [0.14, -0.07])
            self.assertFalse(samples[0]["qualified_for_control"])
            self.assertEqual(samples[0]["frame"], "sensor_unmapped")
            self.assertEqual(samples[0]["protocol"], "micolink")
            raw = b"".join(bytes.fromhex(record["wire_hex"]) for record in records
                           if record["record"] == "raw_chunk")
            self.assertIn(frame(), raw)
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate()
            os.close(master)
            os.close(slave)


if __name__ == "__main__":
    unittest.main()
