"""Typed read-only source contract for non-controlling IMU experiments.

Provenance names match server ImuSourceKind. This does not construct RobotState
or a control-qualified ImuSample. No sensor timestamp is fabricated from ages.
"""
from dataclasses import dataclass, field
from enum import Enum
import math

from imu_observation import VERSION, decoded_sample, identifier, integer, number, token


class ImuSourceKind(str, Enum):
    UNKNOWN = "unknown"
    PHYSICS_SIMULATION = "physics_simulation"
    CONTACT_PLANE_SYNTHETIC = "contact_plane_synthetic"
    TEST_INJECTION = "test_injection"
    PHYSICAL_UNQUALIFIED = "physical_unqualified"
    RECORDED = "recorded"


@dataclass(frozen=True)
class ImuSourceIdentity:
    kind: ImuSourceKind
    sensor_id: str
    stream_id: str
    epoch: int


@dataclass(frozen=True)
class ImuSourceSample:
    identity: ImuSourceIdentity
    frame_sequence: int
    observed_monotonic_ms: float
    receipt_age_upper_ms: float
    stale_after_ms: float
    accel_mps2: tuple
    gyro_radps: tuple
    frame: str = field(default="sensor_unmapped", init=False)
    qualified_for_control: bool = field(default=False, init=False)

    def recent(self, now_ms):
        return (math.isfinite(now_ms) and now_ms >= self.observed_monotonic_ms
                and self.receipt_age_upper_ms + now_ms - self.observed_monotonic_ms < self.stale_after_ms)


def source_sample_from_observer(packet, observed_ms):
    """Adapt a validated TLS observer snapshot, additionally recheck the raw wire.

    Gyro and acceleration are taken from ONE 0x04 frame, never from independently
    aged Euler/quaternion records. observed_ms is a server poll timestamp only.
    """
    number(observed_ms)
    if (type(packet.get("schema_version")) is not int or packet["schema_version"] != VERSION
            or packet.get("type") != "imu_observation" or packet.get("qualified_for_control") is not False
            or packet.get("frame") != "sensor_unmapped" or packet.get("transport_state") != "connected"
            or packet.get("peer_authenticated") is not True
            or packet.get("provenance") not in ("recorded", "live_unqualified")):
        raise ValueError("not a connected unqualified observation")
    if packet.get("imu_raw_state") != "fresh":
        raise ValueError("raw channel is not recent")
    sensor = identifier(packet.get("sensor_id"))
    stream = token(packet.get("source_stream_id"))
    epoch = integer(packet.get("source_epoch"), 1)
    frame_sequence = integer(packet.get("imu_raw_frame_sequence"), 1)
    integer(packet.get("source_record_sequence"), frame_sequence)
    age = number(packet.get("imu_raw_age_upper_ms"))
    threshold = number(packet.get("stale_after_ms"), 1, 60000)
    if age >= threshold:
        raise ValueError("raw channel already expired")
    decoded = decoded_sample("0x04", packet.get("imu_raw_wire_hex"))
    expected = list(decoded["values"].values())
    actual = packet.get("imu_raw_values")
    if (not isinstance(actual, list) or len(actual) != 9
            or any(type(v) not in (int, float) or not math.isfinite(v) or v != wanted
                   for v, wanted in zip(actual, expected))):
        raise ValueError("raw wire/value mismatch")
    kind = ImuSourceKind.RECORDED if packet["provenance"] == "recorded" else ImuSourceKind.PHYSICAL_UNQUALIFIED
    return ImuSourceSample(ImuSourceIdentity(kind, sensor, stream, epoch), frame_sequence,
                           observed_ms, age, threshold, tuple(actual[:3]), tuple(actual[3:6]))
