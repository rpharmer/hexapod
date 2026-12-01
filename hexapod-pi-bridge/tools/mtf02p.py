"""Receive-only MTF-02P Micolink decoding and unqualified sensor-frame samples.

The published Micolink range/flow payload is shared with the MTF-01 family.
No device configuration, body-frame mapping, estimator or actuator input lives
here. Other module output protocols deliberately produce no samples.
"""

from collections import Counter
import struct
import uuid


HEADER = 0xEF
RANGE_MESSAGE = 0x51
MAX_PAYLOAD = 64
RANGE_PAYLOAD = struct.Struct("<IIBBBBhhBBH")
MAX_FRAME = MAX_PAYLOAD + 7


class MicolinkDecoder:
    def __init__(self):
        self.buffer = bytearray()
        self.counts = Counter()

    def feed(self, data):
        """Return complete range/flow packets; recover from noise and bad frames."""
        self.buffer.extend(data)
        samples = []
        while self.buffer:
            start = self.buffer.find(HEADER)
            if start < 0:
                self.counts["noise_bytes"] += len(self.buffer)
                self.buffer.clear()
                break
            if start:
                self.counts["noise_bytes"] += start
                del self.buffer[:start]
            if len(self.buffer) < 6:
                break
            length = self.buffer[5]
            if length > MAX_PAYLOAD:
                self.counts["bad_length"] += 1
                del self.buffer[0]
                continue
            frame_size = 7 + length
            if len(self.buffer) < frame_size:
                break
            frame = bytes(self.buffer[:frame_size])
            if sum(frame[:-1]) & 0xFF != frame[-1]:
                self.counts["bad_checksum"] += 1
                del self.buffer[0]
                continue
            del self.buffer[:frame_size]
            if frame[3] != RANGE_MESSAGE:
                self.counts["other_message"] += 1
                continue
            if length != RANGE_PAYLOAD.size:
                self.counts["bad_range_length"] += 1
                continue
            (sensor_ms, distance_mm, strength, precision, distance_status,
             _reserved1, flow_x, flow_y, flow_quality, flow_status,
             _reserved2) = RANGE_PAYLOAD.unpack(frame[6:-1])
            self.counts["range_flow_frames"] += 1
            samples.append({"device_id": frame[1], "system_id": frame[2],
                            "wire_hex": frame.hex(), "wire_sequence": frame[4],
                            "sensor_ms": sensor_ms,
                            "distance_mm": distance_mm, "strength": strength,
                            "precision": precision, "distance_status": distance_status,
                            "flow_x_cm_s_at_1m": flow_x,
                            "flow_y_cm_s_at_1m": flow_y,
                            "flow_quality": flow_quality, "flow_status": flow_status})
        # A valid partial frame is at most MAX_FRAME-1 bytes.
        assert len(self.buffer) < MAX_FRAME
        return samples


class Acquisition:
    """Connection epochs, sensor-time continuity and host-receipt freshness."""
    def __init__(self, device, stale_after_ms=200):
        if not 1 <= stale_after_ms <= 60_000:
            raise ValueError("stale_after_ms must be 1..60000")
        self.device = device
        self.stale_ns = stale_after_ms * 1_000_000
        self.stream_id = uuid.uuid4().hex
        self.epoch = self.record_sequence = self.sample_sequence = 0
        self.last_host_ns = -1
        self.last_sensor_ms = None
        self.unwrapped_sensor_ms = None
        self.last_sample_ns = None
        self.time_faulted = False
        self.connected = False
        self.decoder = None
        self.counts = Counter()

    def record(self, kind, now_ns, unix_ns, **fields):
        if now_ns < self.last_host_ns:
            raise ValueError("host monotonic clock regressed")
        self.last_host_ns = now_ns
        self.record_sequence += 1
        return {"schema_version": 1, "format": "hexapod_mtf02p_acquisition",
                "record": kind, "stream_id": self.stream_id, "epoch": self.epoch,
                "record_sequence": self.record_sequence,
                "receipt_monotonic_ns": now_ns, "receipt_unix_ns": unix_ns,
                "device": self.device, "protocol": "micolink",
                "frame": "sensor_unmapped", "qualified_for_control": False, **fields}

    def connect(self, now_ns, unix_ns, identity=None):
        if self.connected:
            raise ValueError("connection already active")
        self.epoch += 1
        self.sample_sequence = 0
        self.last_sensor_ms = self.unwrapped_sensor_ms = self.last_sample_ns = None
        self.time_faulted = False
        self.decoder = MicolinkDecoder()
        self.connected = True
        return self.record("connection", now_ns, unix_ns, event="connected",
                           identity=identity, baud=115200,
                           timing="host receipt; device clock not mapped to host")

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
        if now_ns < self.last_host_ns:
            raise ValueError("host monotonic clock regressed")
        output = []
        for sample in self.decoder.feed(data):
            self.sample_sequence += 1
            sensor_ms = sample["sensor_ms"]
            invalid = None
            if self.time_faulted:
                invalid = "sensor_time_fault_latched"
            elif self.last_sensor_ms is not None:
                delta = (sensor_ms - self.last_sensor_ms) & 0xFFFFFFFF
                if delta == 0:
                    invalid = "duplicate_sensor_time"
                elif delta >= 0x80000000:
                    invalid = "sensor_time_reversed"
                    self.time_faulted = True
                    self.last_sample_ns = None
                else:
                    self.unwrapped_sensor_ms += delta
            else:
                self.unwrapped_sensor_ms = sensor_ms
            if invalid is None:
                self.last_sensor_ms = sensor_ms
                self.last_sample_ns = now_ns
            self.counts[invalid or "accepted_samples"] += 1
            distance_mm = sample["distance_mm"]
            # MicoAir specifies 0 as unavailable, a 20 mm range dead zone and
            # >=80 mm flow working distance. Status-code meanings are not
            # specified in its decoder reference, so preserve them verbatim.
            range_plausible = 20 <= distance_mm <= 6000
            flow_scalable = range_plausible and distance_mm >= 80 and sample["flow_quality"] > 0
            height_m = distance_mm / 1000.0
            velocity = ([sample["flow_x_cm_s_at_1m"] * height_m / 100.0,
                         sample["flow_y_cm_s_at_1m"] * height_m / 100.0]
                        if flow_scalable and invalid is None else None)
            output.append(self.record(
                "sample" if invalid is None else "invalid_sample", now_ns, unix_ns,
                sample_sequence=self.sample_sequence,
                sensor_unwrapped_ms=self.unwrapped_sensor_ms if invalid is None else None,
                invalid_reason=invalid, range_plausible=range_plausible,
                flow_scalable=flow_scalable, velocity_candidate_sensor_mps=velocity,
                candidate_warning="status codes, axes, mounting and motion compensation unverified",
                **sample))
        return output

    def status(self, now_ns, unix_ns):
        if now_ns < self.last_host_ns:
            raise ValueError("host monotonic clock regressed")
        age = None if self.last_sample_ns is None else now_ns - self.last_sample_ns
        state = ("disconnected" if not self.connected else
                 "sensor_time_fault" if self.time_faulted else
                 "waiting" if age is None else
                 "fresh" if age < self.stale_ns else "stale")
        counts = self.counts + (self.decoder.counts if self.decoder else Counter())
        return self.record("status", now_ns, unix_ns, state=state,
                           last_sample_age_ms=age / 1e6 if age is not None else None,
                           stale_after_ms=self.stale_ns / 1e6,
                           parser_buffer_bytes=len(self.decoder.buffer) if self.decoder else 0,
                           counts=dict(counts))
