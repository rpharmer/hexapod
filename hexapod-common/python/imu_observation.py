"""Observe-only IMU snapshot protocol; no actuator or control-estimator interfaces.

Repository-run tools reuse the strict Yahboom decoder. Poll/response freshness
uses source-host monotonic age plus the server's entire request round trip.
This bounds host-receipt age, not sensor acquisition age or control suitability.
"""
from collections import deque
import json
import math
import re
import stat
import struct
import os
import threading
import time

from yahboom_imu import Decoder, LENGTHS

VERSION = 1
MAX_MESSAGE = 8192
MAX_SEQUENCE = (1 << 63) - 1
CHANNELS = ("0x04", "0x16", "0x26", "0x32")
NAMES = ("raw", "quaternion", "euler", "barometer")
STATES = ("disconnected", "missing", "invalid", "fresh", "stale")


def integer(value, low=0, high=MAX_SEQUENCE):
    if type(value) is not int or not low <= value <= high:
        raise ValueError("invalid integer")
    return value


def number(value, low=0, high=1e12):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError("invalid finite number")
    return value


def identifier(value):
    if not isinstance(value, str) or not re.fullmatch(r"[a-zA-Z0-9_.-]{1,32}", value):
        raise ValueError("invalid sensor identifier")
    return value


def token(value):
    if not isinstance(value, str) or not re.fullmatch(r"[0-9a-f]{32}", value):
        raise ValueError("invalid identity/nonce")
    return value


def strict_json(data):
    def pairs(entries):
        result = {}
        for key, value in entries:
            if key in result:
                raise ValueError("duplicate JSON field")
            result[key] = value
        return result
    def nonfinite(_):
        raise ValueError("non-finite JSON literal")
    def floating(text):
        value = float(text)
        if not math.isfinite(value):
            raise ValueError("non-finite JSON number")
        return value
    if len(data) > MAX_MESSAGE:
        raise ValueError("oversize message")
    result = json.loads(data, object_pairs_hook=pairs, parse_constant=nonfinite, parse_float=floating)
    if not isinstance(result, dict):
        raise ValueError("expected JSON object")
    return result


def send_message(peer, message, deadline):
    data = json.dumps(message, allow_nan=False, separators=(",", ":")).encode()
    if not 0 < len(data) <= MAX_MESSAGE:
        raise ValueError("oversize message")
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise TimeoutError("message deadline")
    peer.settimeout(remaining)
    peer.sendall(struct.pack("!I", len(data)) + data)


def receive_message(peer, deadline):
    def receive(length):
        data = bytearray()
        while len(data) < length:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("message deadline")
            peer.settimeout(remaining)
            chunk = peer.recv(length - len(data))
            if not chunk:
                raise EOFError("sensor connection closed")
            data.extend(chunk)
        return bytes(data)
    length = struct.unpack("!I", receive(4))[0]
    if not 0 < length <= MAX_MESSAGE:
        raise ValueError("invalid message length")
    return strict_json(receive(length))


def private_key(path):
    info = os.stat(path)
    if not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid() or stat.S_IMODE(info.st_mode) not in (0o600, 0o400):
        raise ValueError("private key must be a regular file owned by this user, permissions 0600/0400")


def decoded_sample(kind, wire_hex):
    if kind not in CHANNELS or not isinstance(wire_hex, str) or len(wire_hex) != LENGTHS[int(kind, 16)] * 2:
        raise ValueError("invalid channel/wire length")
    wire = bytes.fromhex(wire_hex)
    decoder = Decoder(include_wire=True, include_invalid=True)
    result = decoder.feed(wire, 0)
    if len(result) != 1 or result[0]["kind"] != kind or decoder.buffer or decoder.counts["discarded_bytes"]:
        raise ValueError("invalid channel frame")
    sample = result[0]
    if kind == "0x16" and sample["values"] is not None and not any(sample["values"].values()):
        sample["invalid_reason"] = "zero_quaternion"
        sample["values"] = None
    return sample


def same_values(actual, expected):
    if expected is None:
        return actual is None
    return (isinstance(actual, dict) and set(actual) == set(expected)
            and all(type(v) in (int, float) and math.isfinite(v) and v == expected[k]
                    for k, v in actual.items()))


class SourceCache:
    """One bounded latest sample per channel, from same-host reader JSONL.

    Status metadata can invalidate a missed/dropped sample, never refresh it.
    No cached sample survives source disconnect, epoch or stream replacement.
    """
    def __init__(self):
        self.lock = threading.Lock()
        self.stream = None
        self.retired = deque(maxlen=32)
        self.epoch = self.sequence = self.gaps = 0
        self.connected = False
        self.provenance = "live_unqualified"
        self.reason = "waiting_for_reader"
        self.channels = {}
        self.states = {}
        self.last_frame = 0
        self.closed_epoch = False

    def end(self, reason="reader_eof"):
        with self.lock:
            self.connected = False
            self.closed_epoch = True
            self.channels.clear()
            self.states.clear()
            self.reason = reason

    def accept(self, record, now_ns=None):
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        if (type(record.get("schema_version")) is not int or record.get("schema_version") != VERSION or record.get("format") != "hexapod_imu_acquisition"
                or record.get("qualified_for_control") is not False or record.get("frame") != "sensor_unmapped"):
            raise ValueError("invalid acquisition schema/frame/qualification")
        stream = token(record.get("stream_id"))
        epoch = integer(record.get("epoch"))
        sequence = integer(record.get("record_sequence"), 1)
        receipt = integer(record.get("receipt_monotonic_ns"), 1)
        if receipt > now_ns:
            raise ValueError("future source monotonic time; reader and sender must share a host clock")
        kind = record.get("record")
        if kind not in ("startup", "connection", "sample", "invalid_frame", "status", "diagnostic"):
            raise ValueError("unknown acquisition record")
        provenance = record.get("provenance", "live_unqualified")
        if provenance not in ("live_unqualified", "recorded"):
            raise ValueError("invalid provenance")
        decoded = None
        if kind in ("sample", "invalid_frame"):
            decoded = decoded_sample(record.get("kind"), record.get("wire_hex"))
            if (not same_values(record.get("values"), decoded["values"]) or
                    decoded.get("invalid_reason") != record.get("invalid_reason") or
                    (kind == "invalid_frame") != (decoded["values"] is None)):
                raise ValueError("wire/value validity mismatch")
            integer(record.get("frame_sequence"), 1)
            if epoch < 1:
                raise ValueError("sample outside an epoch")
        with self.lock:
            if stream != self.stream:
                if stream in self.retired or (self.stream is not None and kind not in ("startup", "connection")):
                    raise ValueError("unexpected/retired source stream")
                if self.stream is not None:
                    self.retired.append(self.stream)
                self.stream, self.epoch, self.sequence = stream, epoch, 0
                self.provenance = provenance
                self.channels.clear()
                self.states.clear()
                self.connected = False
                self.last_frame = 0
                self.closed_epoch = False
            if provenance != self.provenance or epoch < self.epoch or sequence <= self.sequence:
                raise ValueError("source ordering/provenance regression")
            self.gaps += max(0, sequence - self.sequence - 1)
            if epoch > self.epoch:
                self.channels.clear()
                self.states.clear()
                self.connected = False
                self.last_frame = 0
                self.closed_epoch = False
            self.epoch, self.sequence = epoch, sequence
            if kind == "startup":
                self.connected = False
                self.channels.clear()
                self.states.clear()
            elif kind == "connection":
                if record.get("event") not in ("connected", "disconnected"):
                    raise ValueError("invalid connection event")
                if record["event"] == "connected" and (self.connected or self.closed_epoch or epoch < 1):
                    raise ValueError("connection reused an epoch")
                self.connected = record["event"] == "connected"
                self.closed_epoch = not self.connected
                self.channels.clear()
                self.states.clear()
            elif decoded:
                if self.closed_epoch or record["frame_sequence"] <= self.last_frame:
                    raise ValueError("closed epoch or frame ordering regression")
                self.last_frame = record["frame_sequence"]
                self.connected = True  # A dropped connection record cannot merge epochs.
                channel = record["kind"]
                previous = self.channels.get(channel)
                if previous and record["frame_sequence"] <= previous["frame_sequence"]:
                    raise ValueError("channel frame sequence regression")
                self.channels[channel] = {"wire_hex": record["wire_hex"], "values": decoded["values"],
                    "invalid_reason": decoded.get("invalid_reason"), "frame_sequence": record["frame_sequence"],
                    "receipt_ns": receipt}
                self.states[channel] = "invalid" if decoded["values"] is None else "fresh"
            elif kind == "status":
                if record.get("connection") not in ("connected", "disconnected"):
                    raise ValueError("invalid reader connection status")
                self.connected = record["connection"] == "connected"
                reports = record.get("channels")
                if not isinstance(reports, dict) or set(reports) != set(CHANNELS):
                    raise ValueError("invalid channel status map")
                for channel in CHANNELS:
                    report = reports[channel]
                    if not isinstance(report, dict) or report.get("state") not in STATES:
                        raise ValueError("invalid channel status")
                    self.states[channel] = report["state"]
                    sample = self.channels.get(channel)
                    index = report.get("last_frame_sequence")
                    if index is not None:
                        integer(index, 1)
                    if sample and (index != sample["frame_sequence"] or report["state"] in ("missing", "disconnected")):
                        self.channels.pop(channel)
                if not self.connected:
                    self.closed_epoch = True
                    self.channels.clear()
                    self.states.clear()
            self.reason = None if self.connected else "reader_disconnected"

    def snapshot(self, now_ns=None):
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        with self.lock:
            channels = {}
            for kind in CHANNELS:
                sample = self.channels.get(kind)
                exported = None
                if sample:
                    age = now_ns - sample["receipt_ns"]
                    if age < 0:
                        raise ValueError("source clock regressed")
                    exported = {k: v for k, v in sample.items() if k != "receipt_ns"}
                    exported["receipt_age_ms"] = age / 1e6
                channels[kind] = {"source_state": self.states.get(kind, "missing") if self.connected else "disconnected",
                                  "sample": exported}
            return {"stream_id": self.stream, "epoch": self.epoch, "record_sequence": self.sequence,
                    "connected": self.connected, "provenance": self.provenance, "source_record_gaps": self.gaps,
                    "reason": self.reason, "frame": "sensor_unmapped", "qualified_for_control": False,
                    "channels": channels}


class Observer:
    """Validate before display publication; no state used by robot control."""
    def __init__(self, sensor_id, stale_after_ms=200):
        self.sensor_id = identifier(sensor_id)
        self.stale_after_ms = number(stale_after_ms, 1, 60000)
        self.last_source = None

    def validate(self, request, response, round_trip_ms):
        number(round_trip_ms, 0, 60000)
        if (set(response) != {"schema_version", "type", "request_id", "session_id", "sensor_id", "snapshot"}
                or type(response["schema_version"]) is not int or response["schema_version"] != VERSION or response["type"] != "imu_observation_response"
                or response["request_id"] != request["request_id"] or response["session_id"] != request["session_id"]
                or response["sensor_id"] != self.sensor_id):
            raise ValueError("response version/identity/nonce mismatch")
        source = response["snapshot"]
        if (not isinstance(source, dict) or set(source) != {"stream_id", "epoch", "record_sequence", "connected",
                "provenance", "source_record_gaps", "reason", "frame", "qualified_for_control", "channels"}
                or source["frame"] != "sensor_unmapped" or source["qualified_for_control"] is not False
                or type(source["connected"]) is not bool or source["provenance"] not in ("live_unqualified", "recorded")
                or source["reason"] not in (None, "waiting_for_reader", "reader_eof", "reader_disconnected", "invalid_source_record")):
            raise ValueError("invalid snapshot schema")
        if source["stream_id"] is not None:
            token(source["stream_id"])
        epoch, sequence = integer(source["epoch"]), integer(source["record_sequence"])
        integer(source["source_record_gaps"])
        if source["connected"] and (source["stream_id"] is None or epoch < 1 or sequence < 1):
            raise ValueError("connected source lacks identity")
        current = (source["stream_id"], epoch, sequence)
        if self.last_source and current[0] == self.last_source[0] and (epoch < self.last_source[1] or sequence < self.last_source[2]):
            raise ValueError("snapshot ordering regression")
        channels = source["channels"]
        if not isinstance(channels, dict) or set(channels) != set(CHANNELS):
            raise ValueError("invalid channel map")
        packet = {"type": "imu_observation", "schema_version": VERSION, "sensor_id": self.sensor_id,
                  "transport_state": "connected", "peer_authenticated": True, "frame": "sensor_unmapped",
                  "qualified_for_control": False, "provenance": source["provenance"],
                  "source_stream_id": source["stream_id"] or "none", "source_epoch": epoch,
                  "source_record_sequence": sequence, "source_record_gaps": source["source_record_gaps"],
                  "source_reason": source["reason"] or "none",
                  "round_trip_ms": round_trip_ms, "stale_after_ms": self.stale_after_ms,
                  "age_basis": "host_receipt_plus_round_trip", "fresh_mask": 0}
        for index, (kind, name) in enumerate(zip(CHANNELS, NAMES)):
            channel = channels[kind]
            if not isinstance(channel, dict) or set(channel) != {"source_state", "sample"} or channel["source_state"] not in STATES:
                raise ValueError("invalid channel snapshot")
            sample = channel["sample"]
            state = "missing" if source["connected"] else "disconnected"
            age = -1
            if sample is not None:
                if not source["connected"] or not isinstance(sample, dict) or set(sample) != {
                        "wire_hex", "values", "invalid_reason", "frame_sequence", "receipt_age_ms"}:
                    raise ValueError("invalid sample schema/connection")
                integer(sample["frame_sequence"], 1)
                if sample["frame_sequence"] > sequence:
                    raise ValueError("frame sequence exceeds source record sequence")
                decoded = decoded_sample(kind, sample["wire_hex"])
                if not same_values(sample["values"], decoded["values"]) or sample["invalid_reason"] != decoded.get("invalid_reason"):
                    raise ValueError("snapshot wire/value mismatch")
                age = number(sample["receipt_age_ms"]) + round_trip_ms
                state = ("invalid" if sample["values"] is None or channel["source_state"] == "invalid"
                         else "stale" if age >= self.stale_after_ms or channel["source_state"] != "fresh" else "fresh")
                if sample["values"] is not None:
                    packet[f"imu_{name}_values"] = list(decoded["values"].values())
                    packet[f"imu_{name}_wire_hex"] = sample["wire_hex"]
                packet[f"imu_{name}_frame_sequence"] = sample["frame_sequence"]
            elif channel["source_state"] == "invalid" and source["connected"]:
                state = "invalid"
            packet[f"imu_{name}_state"] = state
            packet[f"imu_{name}_age_upper_ms"] = age
            if state == "fresh":
                packet["fresh_mask"] |= 1 << index
        self.last_source = current  # Invalid snapshots never advance accepted ordering.
        return packet
