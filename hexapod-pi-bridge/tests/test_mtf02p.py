import importlib.util
from pathlib import Path
import struct
import unittest


spec = importlib.util.spec_from_file_location(
    "mtf02p", Path(__file__).parents[1] / "tools/mtf02p.py")
mtf = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mtf)


def frame(*, sensor_ms=100, distance_mm=140, flow_x=100, flow_y=-50,
          flow_quality=80, distance_status=0, flow_status=0, message=0x51,
          payload=None, sequence=1):
    if payload is None:
        payload = struct.pack("<IIBBBBhhBBH", sensor_ms, distance_mm, 12, 2,
                              distance_status, 0, flow_x, flow_y,
                              flow_quality, flow_status, 0)
    prefix = bytes((0xEF, 0x01, 0x02, message, sequence, len(payload))) + payload
    return prefix + bytes((sum(prefix) % 256,))


class DecoderTests(unittest.TestCase):
    def test_live_mtf02_firmware_110_twenty_byte_payload(self):
        # Actual GPIO capture: firmware 1.1.0, AUTO chose MicoLink on heartbeat.
        wire = bytes.fromhex("ef0f00510214013f230096000000ff6401ff000000001000ffffcf")
        sample, = mtf.MicolinkDecoder().feed(wire)
        self.assertEqual(sample["distance_mm"], 150)
        self.assertEqual(mtf.RANGE_PAYLOAD.size, 20)
        self.assertEqual(sample["device_id"], 15)
        self.assertEqual(sample["distance_status"], 1)
        self.assertEqual(sample["flow_status"], 0)
        for length in (19, 21, 22):
            self.assertEqual(mtf.MicolinkDecoder().feed(frame(payload=b"\x00" * length)), [])

    def test_fragmentation_signed_values_and_noise(self):
        wire = frame(flow_x=-32768, flow_y=32767)
        decoder = mtf.MicolinkDecoder()
        self.assertEqual(decoder.feed(b"noise" + wire[:4]), [])
        self.assertEqual(decoder.feed(wire[4:19]), [])
        samples = decoder.feed(wire[19:])
        self.assertEqual(len(samples), 1)
        self.assertEqual(samples[0]["flow_x_cm_s_at_1m"], -32768)
        self.assertEqual(samples[0]["flow_y_cm_s_at_1m"], 32767)
        self.assertEqual(samples[0]["distance_mm"], 140)
        self.assertEqual(samples[0]["sensor_ms"], 100)
        self.assertEqual(samples[0]["wire_sequence"], 1)
        self.assertEqual(samples[0]["wire_hex"], wire.hex())
        self.assertEqual(decoder.counts["noise_bytes"], 5)

    def test_bad_checksum_length_and_other_message_recover(self):
        decoder = mtf.MicolinkDecoder()
        broken = bytearray(frame())
        broken[-1] ^= 0xFF
        oversized = bytes((0xEF, 0, 0, 0x51, 0, 65))
        result = decoder.feed(bytes(broken) + oversized + frame(message=0x50)
                              + frame(payload=b"x") + frame(sequence=9))
        self.assertEqual(len(result), 1)
        self.assertEqual(result[0]["wire_sequence"], 9)
        self.assertGreaterEqual(decoder.counts["bad_checksum"], 1)
        self.assertGreaterEqual(decoder.counts["bad_length"], 1)
        self.assertEqual(decoder.counts["other_message"], 1)
        self.assertEqual(decoder.counts["bad_range_length"], 1)

    def test_long_non_micolink_stream_is_bounded(self):
        decoder = mtf.MicolinkDecoder()
        for _ in range(20):
            self.assertEqual(decoder.feed(b"x" * 10000), [])
            self.assertEqual(len(decoder.buffer), 0)
        self.assertEqual(decoder.counts["noise_bytes"], 200000)


class AcquisitionTests(unittest.TestCase):
    def acquisition(self):
        acquisition = mtf.Acquisition("synthetic", stale_after_ms=200)
        acquisition.connect(1_000_000_000, 1000, identity={"test": True})
        return acquisition

    def test_velocity_is_only_an_unqualified_sensor_frame_candidate(self):
        acquisition = self.acquisition()
        sample, = acquisition.ingest(frame(), 1_010_000_000, 1001)
        self.assertEqual(sample["record"], "sample")
        self.assertEqual(sample["velocity_candidate_sensor_mps"], [0.14, -0.07])
        self.assertEqual(sample["frame"], "sensor_unmapped")
        self.assertFalse(sample["qualified_for_control"])
        self.assertEqual(acquisition.status(1_209_999_999, 1002)["state"], "fresh")
        self.assertEqual(acquisition.status(1_210_000_000, 1003)["state"], "stale")

    def test_range_and_quality_do_not_create_false_velocity(self):
        acquisition = self.acquisition()
        for n, (distance, quality) in enumerate(((0, 80), (20, 80), (79, 80),
                                                  (80, 0), (6001, 80)), 1):
            sample, = acquisition.ingest(frame(sensor_ms=100 + n,
                                                distance_mm=distance,
                                                flow_quality=quality),
                                          1_000_000_000 + n, 1000 + n)
            self.assertIsNone(sample["velocity_candidate_sensor_mps"])
            self.assertFalse(sample["qualified_for_control"])
        # Raw status bytes are preserved, never interpreted as known-good.
        sample, = acquisition.ingest(frame(sensor_ms=106, distance_status=7,
                                            flow_status=9), 1_000_000_010, 1010)
        self.assertEqual((sample["distance_status"], sample["flow_status"]), (7, 9))
        self.assertFalse(sample["qualified_for_control"])

    def test_duplicate_reverse_and_reconnect_epoch(self):
        acquisition = self.acquisition()
        for n, sensor_ms in enumerate((100, 100, 99, 101), 1):
            acquisition.ingest(frame(sensor_ms=sensor_ms),
                               1_000_000_000 + n, 1000)
        self.assertEqual(acquisition.counts["duplicate_sensor_time"], 1)
        self.assertEqual(acquisition.counts["sensor_time_reversed"], 1)
        self.assertEqual(acquisition.counts["sensor_time_fault_latched"], 1)
        self.assertEqual(acquisition.status(1_001_000_000, 1001)["state"],
                         "sensor_time_fault")
        acquisition.disconnect(1_002_000_000, 1002, "test")
        acquisition.connect(1_003_000_000, 1003)
        sample, = acquisition.ingest(frame(sensor_ms=1), 1_004_000_000, 1004)
        self.assertEqual(sample["epoch"], 2)
        self.assertEqual(sample["sample_sequence"], 1)
        self.assertEqual(sample["record"], "sample")

    def test_sensor_millisecond_rollover_and_host_clock_regression(self):
        acquisition = self.acquisition()
        first, = acquisition.ingest(frame(sensor_ms=0xFFFFFFFE), 1_001_000_000, 1001)
        second, = acquisition.ingest(frame(sensor_ms=2), 1_002_000_000, 1002)
        self.assertEqual(second["sensor_unwrapped_ms"] - first["sensor_unwrapped_ms"], 4)
        with self.assertRaises(ValueError):
            acquisition.status(1_001_999_999, 1003)
        with self.assertRaises(ValueError):
            acquisition.ingest(frame(), 1_001_999_999, 1003)


if __name__ == "__main__":
    unittest.main()
