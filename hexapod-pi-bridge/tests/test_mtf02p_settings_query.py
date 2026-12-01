import json
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import sys
import threading
import time
import tty
import unittest

TOOLS = Path(__file__).parents[1] / "tools"
sys.path.insert(0, str(TOOLS))
from query_mtf02p_settings import Exchange, Frames, audit_ranges, probe, read_packet, settings
from mtf02p_msp import crc8_dvb_s2


def response(message, payload, peer=15, system=7):
    prefix = bytes((239, peer, system, message, 9, len(payload))) + payload
    return prefix + bytes((sum(prefix) & 255,))


HEARTBEAT = struct.pack("<I5BI", 1234, 3, 2, 4, 5, 6, 0)
PARAMS = b"\x01\x00" + struct.pack("<BBBHBBBBB", 1, 5, 2, 100, 0, 4, 9, 0, 0)


class SettingsTests(unittest.TestCase):
    def test_auto_transition_preserves_range_in_both_formats(self):
        msp_body = struct.pack("<BHHBi", 0, 0x1f01, 5, 255, 150)
        msp = b"$X<" + msp_body + bytes((crc8_dvb_s2(msp_body),))
        micolink = bytes.fromhex("ef0f00510214013f230096000000ff6401ff000000001000ffffcf")
        audit = audit_ranges([{"phase": "before", "elapsed_s": 0, "wire_hex": msp.hex()},
                              {"phase": "after", "elapsed_s": 6, "wire_hex": micolink.hex()}])
        self.assertEqual(audit["range_statistics"]["before"]["msp-v2"]["median_mm"], 150)
        self.assertEqual(audit["range_statistics"]["after"]["micolink"]["median_mm"], 150)
        self.assertEqual([x["protocol"] for x in audit["range_protocol_transitions"]],
                         ["msp-v2", "micolink"])

    def test_fixed_transmit_allowlist(self):
        self.assertEqual(read_packet("get_params_1", 0, 7).hex(), "ef01070200020100fc")
        heartbeat = read_packet("heartbeat", 255, unix_ms=123)
        self.assertEqual(heartbeat[6:-1], struct.pack("<I5BI", 123, 30, 0, 1, 0, 1, 0))
        for kind in ("set_params_1", "reset", "raw", 2):
            with self.assertRaises(ValueError):
                read_packet(kind, 0)

    def test_fragmented_frames_checksum_and_bounds(self):
        decoder = Frames()
        valid = response(1, HEARTBEAT)
        corrupt = valid[:-1] + bytes((valid[-1] ^ 1,))
        self.assertEqual(decoder.feed(b"$X<noise" + corrupt + valid[:5]), [])
        self.assertEqual(decoder.feed(valid[5:])[0]["payload"], HEARTBEAT)
        self.assertEqual(decoder.counts["bad_checksum"], 1)
        decoder.feed(bytes((239, 1, 0, 1, 0, 101)))
        self.assertEqual(decoder.counts["bad_length"], 1)

    def test_optional_fields_are_not_invented(self):
        decoded = settings(PARAMS)
        self.assertEqual(decoded["flow_scale_multiplier"], 1)
        self.assertEqual(decoded["range_frequency_hz"], 50)
        self.assertIsNone(decoded["mav_system_id"])
        self.assertFalse(decoded["range_offset_exposed"])
        decoded = settings(PARAMS + b"\x02\x03\x99")
        self.assertEqual(decoded["mav_system_id"], 2)
        self.assertEqual(decoded["unparsed_extension_hex"], "99")
        for payload in (PARAMS[:10], b"\x02\x00" + PARAMS[2:]):
            with self.assertRaises(ValueError):
                settings(payload)

    def test_requires_identity_then_query_then_correct_peer_ack(self):
        exchange = Exchange()
        def feed(message, payload, peer=15, system=7):
            return exchange.accept(Frames().feed(response(message, payload, peer, system))[0])
        self.assertIsNone(feed(3, PARAMS))
        self.assertIsNone(feed(1, HEARTBEAT, peer=1))
        self.assertEqual(feed(1, HEARTBEAT), "identity")
        self.assertEqual(exchange.identity["software_version"], "6.5.4")
        self.assertIsNone(feed(3, PARAMS))
        exchange.query_sent = True
        self.assertIsNone(feed(3, PARAMS, system=8))
        self.assertIsNone(feed(3, b"\x02\x00" + PARAMS[2:]))
        self.assertEqual(feed(3, PARAMS), "settings")

    def test_dry_run_and_cli_cannot_target_pico(self):
        script = str(TOOLS / "query_mtf02p_settings.py")
        result = subprocess.run([sys.executable, script], capture_output=True, text=True, timeout=3)
        self.assertEqual(json.loads(result.stdout)["status"], "dry_run")
        for path in ("/dev/ttyACM0", "/dev/ttyAMA10", "/dev/pts/../ttyACM0"):
            result = subprocess.run([sys.executable, script, "--test-pty", path],
                                    capture_output=True, text=True, timeout=3)
            self.assertNotEqual(result.returncode, 0)

    def test_pty_actual_exchange_and_timeout_only_send_allowed_messages(self):
        for reply in (False, True):
            master, slave = pty.openpty()
            tty.setraw(slave)
            sent, errors = [], []
            def emulate():
                decoder = Frames()
                deadline = time.monotonic() + 1.2
                try:
                    while time.monotonic() < deadline:
                        if not select.select([master], [], [], 0.02)[0]:
                            continue
                        for frame in decoder.feed(os.read(master, 4096)):
                            sent.append(frame)
                            if not reply:
                                continue
                            if frame["message_id"] == 1:
                                os.write(master, response(1, HEARTBEAT))
                            elif frame["payload"] == b"\x01\x00":
                                os.write(master, response(3, PARAMS))
                except BaseException as error:
                    errors.append(error)
            thread = threading.Thread(target=emulate)
            thread.start()
            try:
                report = probe(slave, 0.8)
                thread.join(2)
                self.assertFalse(errors)
                self.assertEqual(report["status"], "settings_read" if reply else "no_micolink_identity")
                self.assertEqual(sum(frame["message_id"] == 2 for frame in sent), int(reply))
                for frame in sent:
                    self.assertTrue(frame["message_id"] == 1 or
                                    frame["message_id"] == 2 and frame["payload"] == b"\x01\x00")
            finally:
                thread.join(2)
                os.close(master)
                os.close(slave)


if __name__ == "__main__":
    unittest.main()
