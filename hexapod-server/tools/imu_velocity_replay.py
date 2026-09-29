#!/usr/bin/env python3
"""Strict host-only replay of synthetic IMU and point-velocity measurements.

There is deliberately no truth pose, hardware adapter, control interface or
automatic sensor qualification here. A future velocity source can be assessed
against this contract, but physical timestamps must not be invented from USB
receipt ages to make them fit a simulation-time fixture.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "hexapod-common/python"), str(ROOT / "hexapod-pi-bridge/tools")]

from imu_source import ImuSourceIdentity, ImuSourceKind, ImuSourceSample
from imu_observation import token
from imu_velocity_shadow import DirectVelocityShadowEstimator, VelocityObservation


TOP_KEYS = {"schema_version", "provenance", "clock", "world_frame_id", "point_body_m",
            "imu_sensor_id", "imu_stream_id", "velocity_sensor_id", "velocity_stream_id",
            "stale_after_ms", "events"}
COMMON_KEYS = {"kind", "epoch", "sequence", "acquisition_ms", "delivery_ms"}
IMU_KEYS = COMMON_KEYS | {"accel_mps2", "gyro_radps"}
VELOCITY_KEYS = COMMON_KEYS | {"velocity_world_mps", "declared_std_mps", "quality", "quality_detail"}


def _number(value, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError("replay value outside finite SI range")
    return float(value)


def _triple(value, limit):
    if type(value) is not list or len(value) != 3:
        raise ValueError("replay vector must have three SI values")
    return tuple(_number(component, -limit, limit) for component in value)


def _identifier(value):
    if type(value) is not str or not 1 <= len(value) <= 64 or not all(
            char.isascii() and (char.isalnum() or char in "-_") for char in value):
        raise ValueError("invalid replay source identifier")
    return value


class MeasuredVelocityReplay:
    """Deterministic packet delivery from a strict, truth-free JSON fixture."""

    def __init__(self, payload):
        if type(payload) is not dict or set(payload) != TOP_KEYS:
            raise ValueError("replay fixture fields do not match schema v1")
        if type(payload["schema_version"]) is not int or payload["schema_version"] != 1:
            raise ValueError("unsupported replay schema")
        if payload["provenance"] != "synthetic_measured_replay_not_hardware":
            raise ValueError("replay cannot qualify or impersonate physical input")
        if payload["clock"] != "simulation_time" or payload["world_frame_id"] != "analytic-world-v1":
            raise ValueError("replay has no mapped shared clock/world frame")
        self.point = _triple(payload["point_body_m"], 1)
        self.stale_after_ms = _number(payload["stale_after_ms"], 1, 60000)
        self.imu_identity = (_identifier(payload["imu_sensor_id"]), _identifier(payload["imu_stream_id"]))
        self.velocity_identity = (_identifier(payload["velocity_sensor_id"]), _identifier(payload["velocity_stream_id"]))
        token(self.imu_identity[1]); token(self.velocity_identity[1])
        if self.imu_identity == self.velocity_identity:
            raise ValueError("IMU and velocity must be separately identified streams")
        events = payload["events"]
        if type(events) is not list or not 1 <= len(events) <= 4096:
            raise ValueError("replay event list missing or unbounded")
        self.events = []
        sequence_times = {}
        previous_delivery = -1.
        for raw in events:
            if type(raw) is not dict or raw.get("kind") not in ("imu", "velocity"):
                raise ValueError("invalid replay event")
            kind = raw["kind"]
            if set(raw) != (IMU_KEYS if kind == "imu" else VELOCITY_KEYS):
                raise ValueError("missing or unexpected replay event field")
            epoch, sequence = raw["epoch"], raw["sequence"]
            if type(epoch) is not int or epoch < 1 or type(sequence) is not int or sequence < 1:
                raise ValueError("invalid replay epoch/sequence")
            acquisition = _number(raw["acquisition_ms"], 0, 1e12)
            delivery = _number(raw["delivery_ms"], acquisition, 1e12)
            if delivery < previous_delivery:
                raise ValueError("replay events must be ordered by delivery")
            previous_delivery = delivery
            key = kind, epoch, sequence
            if key in sequence_times:
                raise ValueError("duplicate replay source sequence")
            sequence_times[key] = acquisition
            if kind == "imu":
                _triple(raw["accel_mps2"], 100)
                _triple(raw["gyro_radps"], 100)
            else:
                _triple(raw["velocity_world_mps"], 100)
                _number(raw["declared_std_mps"], 0, 10)
                if raw["quality"] not in ("nominal", "degraded", "invalid"):
                    raise ValueError("invalid replay quality")
                if type(raw["quality_detail"]) is not str or len(raw["quality_detail"]) > 80:
                    raise ValueError("invalid replay quality detail")
                if raw["quality"] != "nominal" and not raw["quality_detail"]:
                    raise ValueError("replay quality fault requires a reason")
            self.events.append(raw)
        for kind_epoch in {(kind, epoch) for kind, epoch, _ in sequence_times}:
            ordered = sorted((seq, when) for (kind, epoch, seq), when in sequence_times.items()
                             if (kind, epoch) == kind_epoch)
            if any(later[1] <= earlier[1] for earlier, later in zip(ordered, ordered[1:])):
                raise ValueError("replay acquisition order disagrees with sequence")
        self.next_event = 0
        self.last_poll_ms = None
        self.latest_imu = None

    @classmethod
    def from_path(cls, path):
        path = Path(path)
        raw = path.read_bytes()
        def no_duplicate_keys(pairs):
            value = {}
            for key, item in pairs:
                if key in value:
                    raise ValueError("duplicate replay JSON key")
                value[key] = item
            return value
        fixture = cls(json.loads(raw, object_pairs_hook=no_duplicate_keys))
        fixture.sha256 = hashlib.sha256(raw).hexdigest()
        return fixture

    def poll(self, now_ms):
        now_ms = _number(now_ms, 0, 1e12)
        if self.last_poll_ms is not None and now_ms <= self.last_poll_ms:
            raise ValueError("replay poll clock must increase")
        self.last_poll_ms = now_ms
        delivered = []
        while self.next_event < len(self.events) and self.events[self.next_event]["delivery_ms"] <= now_ms:
            raw = self.events[self.next_event]
            self.next_event += 1
            if raw["kind"] == "imu":
                identity = ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION, *self.imu_identity, raw["epoch"])
                self.latest_imu = ImuSourceSample(identity, raw["sequence"], raw["delivery_ms"],
                    raw["delivery_ms"] - raw["acquisition_ms"], self.stale_after_ms,
                    _triple(raw["accel_mps2"], 100), _triple(raw["gyro_radps"], 100),
                    acquisition_time_ms=raw["acquisition_ms"], acquisition_clock="simulation_time")
            else:
                identity = ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION, *self.velocity_identity, raw["epoch"])
                delivered.append(VelocityObservation(identity, raw["sequence"], raw["acquisition_ms"],
                    raw["delivery_ms"], _triple(raw["velocity_world_mps"], 100), self.point,
                    declared_std_mps=raw["declared_std_mps"], quality=raw["quality"],
                    quality_detail=raw["quality_detail"]))
        return self.latest_imu, tuple(delivered)


def run_replay(fixture, poll_hz=200, duration_ms=None, capture=False):
    """Replay measurements only. No truth-based accuracy claim is possible."""
    _number(poll_hz, 1, 1000)
    if duration_ms is None:
        duration_ms = fixture.events[-1]["delivery_ms"] + 200
    _number(duration_ms, 1, 60000)
    estimator = DirectVelocityShadowEstimator(point=fixture.point)
    snapshots = []
    counts = {"polls": 0, "tilt_valid": 0, "velocity_aiding_valid": 0, "heading_valid": 0,
              "stale_valid": 0, "quality_fault_events": 0}
    nis_key = None
    previous_nis_count = previous_nis_sum = previous_nis_over = 0
    total_nis_count = total_nis_sum = total_nis_over = 0
    for tick in range(math.floor(duration_ms * poll_hz / 1000) + 1):
        now_ms = round(tick * 1000 / poll_hz, 6)
        sample, packets = fixture.poll(now_ms)
        snapshot = estimator.observe_simulated(sample, now_ms, packets)
        counts["polls"] += 1
        counts["tilt_valid"] += bool(snapshot["tilt_valid"])
        counts["velocity_aiding_valid"] += bool(snapshot["velocity_aiding_valid"])
        counts["heading_valid"] += bool(snapshot["heading_valid"])
        counts["stale_valid"] += bool(snapshot["tilt_valid"] and sample and not sample.recent(now_ms))
        counts["quality_fault_events"] += sum(packet.quality != "nominal" for packet in packets)
        if snapshot.get("velocity_nis_count") is not None:
            key = (snapshot["source_epoch"], snapshot["attitude_generation"], snapshot["reset_count"])
            if key != nis_key or snapshot["velocity_nis_count"] < previous_nis_count:
                nis_key = key
                previous_nis_count = previous_nis_sum = previous_nis_over = 0
            current_count = snapshot["velocity_nis_count"]
            current_sum = current_count * (snapshot["velocity_nis_mean"] or 0.)
            current_over = snapshot["velocity_nis_over_chi2_95"]
            total_nis_count += current_count - previous_nis_count
            total_nis_sum += current_sum - previous_nis_sum
            total_nis_over += current_over - previous_nis_over
            previous_nis_count, previous_nis_sum, previous_nis_over = current_count, current_sum, current_over
        if capture:
            snapshots.append((now_ms, snapshot))
    counts["velocity_nis_count"] = total_nis_count
    counts["velocity_nis_mean"] = total_nis_sum / total_nis_count if total_nis_count else None
    counts["velocity_nis_over_chi2_95"] = total_nis_over
    return counts, snapshots


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", help="versioned synthetic measurement JSON; no physical recordings")
    parser.add_argument("--poll-hz", type=float, default=200)
    parser.add_argument("--duration-ms", type=float)
    parser.add_argument("--output", help="new private JSON summary file; never overwrites")
    args = parser.parse_args(argv)
    fixture = MeasuredVelocityReplay.from_path(args.fixture)
    counts, _ = run_replay(fixture, args.poll_hz, args.duration_ms)
    summary = {"type": "imu_velocity_measurement_replay_summary", "schema_version": 1,
               "fixture_sha256": fixture.sha256, "provenance": "synthetic_measured_replay_not_hardware",
               "truth_available": False, "qualified_for_control": False,
               "poll_hz": args.poll_hz, "counts": counts,
               "source_sha256": {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                   for path in (Path(__file__).resolve(), ROOT / "hexapod-server/tools/imu_velocity_shadow.py",
                                ROOT / "hexapod-common/python/imu_source.py")}}
    encoded = json.dumps(summary, allow_nan=False, sort_keys=True) + "\n"
    if args.output:
        fd = os.open(args.output, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            stream.write(encoded)
    else:
        print(encoded, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
