"""Receive-only MSP v2 range/flow decoding for an MTF-02P in MSP mode.

Motion remains raw; mounting, range, rotation and units are not qualified.
"""
from collections import Counter
import struct
import uuid

HEADER = b"$X<"
MAX_PAYLOAD = 64
RANGE_ID = 0x1F01
FLOW_ID = 0x1F02


def crc8_dvb_s2(data):
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ (0xD5 if crc & 0x80 else 0)) & 0xFF
    return crc


class MspV2Decoder:
    def __init__(self):
        self.buffer = bytearray()
        self.counts = Counter()

    def feed(self, data):
        self.buffer.extend(data)
        samples = []
        while self.buffer:
            start = self.buffer.find(HEADER)
            if start < 0:
                keep = 2 if self.buffer.endswith(b"$X") else 1 if self.buffer.endswith(b"$") else 0
                self.counts["noise_bytes"] += len(self.buffer) - keep
                del self.buffer[:len(self.buffer) - keep]
                break
            if start:
                self.counts["noise_bytes"] += start
                del self.buffer[:start]
            if len(self.buffer) < 9:
                break
            flags, message_id, length = struct.unpack_from("<BHH", self.buffer, 3)
            if length > MAX_PAYLOAD:
                self.counts["bad_length"] += 1
                del self.buffer[0]
                continue
            frame_length = 9 + length
            if len(self.buffer) < frame_length:
                break
            frame = bytes(self.buffer[:frame_length])
            if crc8_dvb_s2(frame[3:-1]) != frame[-1]:
                self.counts["bad_crc"] += 1
                del self.buffer[0]
                continue
            del self.buffer[:frame_length]
            payload = frame[8:-1]
            if flags != 0:
                self.counts["unsupported_flags"] += 1
            elif message_id == RANGE_ID and length == 5:
                quality, distance_mm = struct.unpack("<Bi", payload)
                self.counts["range_frames"] += 1
                samples.append({"kind": "range", "range_quality": quality,
                                "distance_mm": distance_mm, "wire_hex": frame.hex()})
            elif message_id == FLOW_ID and length == 9:
                quality, motion_x, motion_y = struct.unpack("<Bii", payload)
                self.counts["flow_frames"] += 1
                samples.append({"kind": "flow", "flow_quality": quality,
                                "motion_x_raw": motion_x, "motion_y_raw": motion_y,
                                "wire_hex": frame.hex()})
            else:
                self.counts["unknown_or_wrong_length"] += 1
        return samples


class Acquisition:
    def __init__(self, device, stale_after_ms=200):
        if not 1 <= stale_after_ms <= 60000:
            raise ValueError("stale_after_ms must be 1..60000")
        self.device = device
        self.stale_ns = stale_after_ms * 1_000_000
        self.stream_id = uuid.uuid4().hex
        self.epoch = self.record_sequence = self.sample_sequence = 0
        self.last_host_ns = -1
        self.last_sample_ns = None
        self.connected = False
        self.decoder = None
        self.counts = Counter()

    def record(self, record_type, now_ns, unix_ns, **fields):
        if now_ns < self.last_host_ns:
            raise ValueError("host monotonic clock regressed")
        self.last_host_ns = now_ns
        self.record_sequence += 1
        return {"schema_version": 1, "format": "hexapod_mtf02p_acquisition",
                "record": record_type, "stream_id": self.stream_id, "epoch": self.epoch,
                "record_sequence": self.record_sequence,
                "receipt_monotonic_ns": now_ns, "receipt_unix_ns": unix_ns,
                "device": self.device, "protocol": "msp-v2",
                "frame": "sensor_unmapped", "qualified_for_control": False, **fields}

    def connect(self, now_ns, unix_ns, identity=None):
        if self.connected:
            raise ValueError("connection already active")
        self.epoch += 1
        self.sample_sequence = 0
        self.last_sample_ns = None
        self.decoder = MspV2Decoder()
        self.connected = True
        return self.record("connection", now_ns, unix_ns, event="connected",
                           identity=identity, baud=115200,
                           timing="host receipt only; MSP packets have no device timestamp")

    def disconnect(self, now_ns, unix_ns, reason):
        if self.decoder:
            self.counts.update(self.decoder.counts)
        self.decoder = None
        self.connected = False
        self.last_sample_ns = None
        return self.record("connection", now_ns, unix_ns, event="disconnected", reason=reason)

    def ingest(self, data, now_ns, unix_ns):
        if not self.connected:
            raise ValueError("data outside a connection epoch")
        output = []
        for sample in self.decoder.feed(data):
            self.sample_sequence += 1
            self.last_sample_ns = now_ns
            fields = {"sample_sequence": self.sample_sequence, **sample,
                      "velocity_candidate_sensor_mps": None,
                      "candidate_warning": "MSP motion units, axes, mount, rotation and range not qualified"}
            if sample["kind"] == "range":
                fields["range_plausible"] = 20 <= sample["distance_mm"] <= 6000
            output.append(self.record("sample", now_ns, unix_ns, **fields))
        return output

    def status(self, now_ns, unix_ns):
        age = None if self.last_sample_ns is None else now_ns - self.last_sample_ns
        state = ("disconnected" if not self.connected else "waiting" if age is None else
                 "fresh" if age < self.stale_ns else "stale")
        counts = self.counts + (self.decoder.counts if self.decoder else Counter())
        return self.record("status", now_ns, unix_ns, state=state,
                           last_sample_age_ms=age / 1e6 if age is not None else None,
                           stale_after_ms=self.stale_ns / 1e6,
                           parser_buffer_bytes=len(self.decoder.buffer) if self.decoder else 0,
                           counts=dict(counts))
