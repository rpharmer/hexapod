#!/usr/bin/env python3
"""Compare measured lift response in archived lockstep handoff traces.

Pass the successful reference capture first, followed by independent captures.
Each directory contains result.json, server.log.gz and sim.log.gz from the
qualifier. The output is an offline audit. It does not qualify a lift veto.
"""

import argparse
from dataclasses import dataclass
import gzip
import hashlib
import json
import math
from pathlib import Path
import re

from qualify_gait_handoffs import FIRST_CONTROL_US, PERIOD_US, wave_landing_evidence

PERIOD_MS = PERIOD_US / 1000
OWNED_CLEARANCE_M = 0.002
RATE_WINDOW_MS = 40
# Same interval as the test-local ordinary release owner's transfer floor.
TRANSFER_FLOOR_MS = 1000 * (0.080 + 0.20 / 7.48)
MAX_BOOKED_MS = 580.0  # WaveStepExecutor maximum swing plus landing grace.
JOINT_NAMES = ("coxa", "femur", "tibia")
OWNER = re.compile(
    rb"\[ordinary-release-owner\] time_us=(\d+) leg=(\d+) stage=(book|ascent|expire)\b"
    rb"(?: remaining_ms=([\d.]+))?"
)


@dataclass(frozen=True)
class Ascent:
    kind: str
    leg: int
    start_ms: float
    end_ms: float
    booked_deadline_ms: float | None = None


def sequence(time_ms):
    return round(time_ms / PERIOD_MS) + 1


def control_ms(time_us):
    offset = time_us - FIRST_CONTROL_US
    if offset < 0 or offset % PERIOD_US:
        raise ValueError(f"Control time {time_us} is outside the lockstep trace")
    return offset / 1000


def capture(directory):
    result = json.loads((directory / "result.json").read_text())
    episodes = [
        Ascent("tripod", row["leg"], (row["launch_sample"] - 1) * PERIOD_MS,
               (row["end_sample"] - 1) * PERIOD_MS)
        for row in result["tripod_measured_returns"] if row["verified"]
    ] + [
        Ascent("wave", row["leg"], row["commit_ms"], row["end_ms"], row["deadline_ms"])
        for row in result["loaded_owned_wave_landings"] if row["verified"]
    ]

    decoder = json.JSONDecoder()
    bookings = {}
    server = {}
    with gzip.open(directory / "server.log.gz", "rb") as stream:
        for line in stream:
            if marker := OWNER.search(line):
                stamp, leg, action, remaining = marker.groups()
                time_ms, leg = control_ms(int(stamp)), int(leg)
                if action == b"book":
                    bookings[leg] = (time_ms + min(float(remaining), MAX_BOOKED_MS), None)
                elif action == b"ascent":
                    bookings[leg] = (bookings[leg][0], time_ms)
                else:
                    deadline, start_ms = bookings.pop(leg)
                    if start_ms is not None:
                        episodes.append(Ascent("expired_ascent", leg, start_ms, time_ms, deadline))
            for kind in (b'{"kind":"servo_track_trace"', b'{"kind":"foot_height_attribution"'):
                start = line.find(kind)
                if start != -1:
                    row, _ = decoder.raw_decode(line[start:].decode())
                    key = sequence(control_ms(row["time_us"])), row["leg"], row["kind"]
                    if key in server:
                        raise ValueError(f"Duplicate server sample {key}")
                    server[key] = row

    frames, chassis, capacity = {}, {}, {}
    windows = {}
    for episode in episodes:
        first = max(1, sequence(episode.start_ms - RATE_WINDOW_MS))
        for tick in range(first, sequence(episode.end_ms) + 1):
            windows.setdefault(tick, set()).add(episode.leg)
    last_tick = 0
    digest = hashlib.sha256()
    with gzip.open(directory / "sim.log.gz", "rb") as stream:
        for line in stream:
            start = line.find(b'{"kind":"foot_physics_trace"')
            if start != -1:
                row, _ = decoder.raw_decode(line[start:].decode())
                tick = row["sequence_id"]
                if (row["schema_version"] != 1 or tick != last_tick + 1 or
                        not math.isclose(row["dt_s"] * 1000, PERIOD_MS, rel_tol=1e-6)):
                    raise ValueError(f"Invalid physics sample {tick}")
                last_tick = tick
                digest.update(json.dumps(row, sort_keys=True, allow_nan=False).encode())
                if tick in windows:
                    feet = tuple((foot["plane_clearance_m"], foot["normal_impulse_ns"],
                                  foot["manifold_contact"]) for foot in row["legs"])
                    if [foot["leg"] for foot in row["legs"]] != list(range(6)):
                        raise ValueError(f"Invalid foot order at {tick}")
                    frames[tick] = (0.0, feet)
                    chassis[tick] = row["chassis_position_sim_m"][1]
            start = line.find(b'{"kind":"proximal_servo_capacity"')
            if start != -1:
                row, _ = decoder.raw_decode(line[start:].decode())
                # The lockstep capture uses three physics substeps per bus sample.\n                # Step 3*tick is the motor response before the new server command.
                tick, remainder = divmod(row["step"], 3)
                if remainder or tick not in windows:
                    continue
                if (row["schema_version"] != 1 or
                        not math.isclose(row["dt_s"] * 3000, PERIOD_MS, rel_tol=1e-6) or
                        sorted(joint["wire"] for joint in row["joints"]) != list(range(18))):
                    raise ValueError(f"Invalid actuator-capacity sample {row['step']}")
                for leg in windows[tick]:
                    joints = sorted((j for j in row["joints"] if j["leg"] == leg),
                                    key=lambda j: j["joint"])
                    if [joint["joint"] for joint in joints] != [0, 1, 2] or (tick, leg) in capacity:
                        raise ValueError(f"Invalid actuator mapping at sample {tick}, leg {leg}")
                    capacity[tick, leg] = joints
    if last_tick != result["physics_samples"] or set(frames) != set(windows):
        raise ValueError(f"Incomplete physics trace in {directory}")
    if digest.hexdigest() != result["physics_sha256"]:
        raise ValueError(f"Physics trace does not match the recorded digest in {directory}")

    return {
        "capture": str(directory),
        "physics_sha256": result["physics_sha256"],
        "episodes": [score(episode, frames, chassis, capacity, server)
                     for episode in sorted(episodes, key=lambda row: (row.start_ms, row.leg))],
    }


def score(episode, frames, chassis, capacity, server):
    leg = episode.leg
    first, last = sequence(episode.start_ms), sequence(episode.end_ms)
    evidence = wave_landing_evidence(leg, episode.start_ms, episode.end_ms, frames)
    clear = evidence["clearance_confirmed_ms"]
    loaded = evidence["loaded_contact_confirmed_ms"]
    if episode.kind != "expired_ascent" and (clear is None or not evidence["loaded_at_end"]):
        raise ValueError(f"Verified landing does not match raw evidence at {episode.start_ms} ms")
    samples = []
    clear_ticks = 0
    for tick in range(first, last + 1):
        time_ms = (tick - 1) * PERIOD_MS
        height, impulse, contact = frames[tick][1][leg]
        clear_ticks = clear_ticks + 1 if not contact and height >= OWNED_CLEARANCE_M else 0
        old = tick - round(RATE_WINDOW_MS / PERIOD_MS)
        previous = frames.get(old)
        eta = None
        if clear_ticks:
            eta = max(0, 2 - clear_ticks) * PERIOD_MS
        elif previous:
            gain = height - previous[1][leg][0]
            if gain > 0:
                eta = max(0.0, OWNED_CLEARANCE_M - height) * RATE_WINDOW_MS / gain + PERIOD_MS
        relative_height = height - chassis[tick]
        initial_relative_height = frames[first][1][leg][0] - chassis[first]
        sample = {
            "elapsed_ms": time_ms - episode.start_ms,
            "raw_clearance_m": height,
            "normal_load_n": impulse / (PERIOD_US / 1e6),
            "manifold_contact": contact,
            "body_height_change_m": chassis[tick] - chassis[first],
            "toe_minus_chassis_height_change_m": relative_height - initial_relative_height,
            "clearance_eta_ms": eta,
        }
        if row := server.get((tick, leg, "foot_height_attribution")):
            sample.update(
                body_z_tracking_error_m=row["z_commanded_m"] - row["z_measured_m"],
                body_z_final_rate_error_m=row["z_ik_m"] - row["z_commanded_m"],
            )
        if row := server.get((tick, leg, "servo_track_trace")):
            sample["command_minus_measured_rad"] = [row[f"{j}_cmd"] - row[f"{j}_meas"]
                                                     for j in JOINT_NAMES]
        if joints := capacity.get((tick, leg)):
            sample["preceding_substep_motor_utilization"] = [
                abs(j["applied_torque_nm"]) / j["available_torque_nm"]
                if j["available_torque_nm"] > 0 else None for j in joints
            ]
            sample["preceding_substep_saturation"] = [j["saturated"] for j in joints]
        samples.append(sample)

    return {
        "kind": episode.kind,
        "leg": leg,
        "start_ms": episode.start_ms,
        "end_ms": episode.end_ms,
        "booked_deadline_ms": episode.booked_deadline_ms,
        "observed_ascent_ms": None if clear is None else clear - episode.start_ms,
        "observed_clear_to_loaded_ms": None if loaded is None else loaded - clear,
        "samples": samples,
    }


def compare(report, reference_ascent_ms, reference_return_ms):
    for episode in report["episodes"]:
        if episode["kind"] == "wave":
            continue  # Different support and landing windows.
        start = episode["start_ms"]
        deadline = episode["booked_deadline_ms"]
        # The owned TRIPOD fits have no logged initial deadline on every path.
        # Their actual end is a retrospective comparison window only.
        horizon = (deadline if deadline is not None else episode["end_ms"]) - start
        clear = episode["observed_ascent_ms"]
        preclear = [s for s in episode["samples"] if clear is None or s["elapsed_ms"] < clear]
        at_window = next((s for s in preclear if s["elapsed_ms"] == RATE_WINDOW_MS), None)
        eta = at_window["clearance_eta_ms"] if at_window else None
        overrun = next((s["elapsed_ms"] for s in preclear
                        if s["elapsed_ms"] > reference_ascent_ms), None)
        episode["reservation_comparison"] = {
            "window_ms": horizon,
            "window_is_retrospective": deadline is None,
            "linear_clear_eta_at_40ms": eta,
            "linear_forecast_fits_reference_return_at_40ms": (
                None if at_window is None else
                eta is not None and RATE_WINDOW_MS + eta + reference_return_ms <= horizon
            ),
            "first_ascent_overrun_ms": overrun,
            "first_overrun_exceeds_return_budget": (
                None if overrun is None else horizon - overrun < reference_return_ms
            ),
            "remaining_at_clear_ms": None if clear is None else horizon - clear,
            "remaining_nominal_transfer_slack_at_clear_ms": (
                None if deadline is None or clear is None else horizon - clear - TRANSFER_FLOOR_MS
            ),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("comparisons", nargs="+", type=Path)
    args = parser.parse_args()
    reference = capture(args.reference)
    controls = [row for row in reference["episodes"] if row["kind"] == "tripod"]
    if not controls:
        raise SystemExit("The reference capture needs verified TRIPOD transfers")
    ascent_ms = max(row["observed_ascent_ms"] for row in controls)
    return_ms = max(row["observed_clear_to_loaded_ms"] for row in controls)
    reports = [reference, *(capture(path) for path in args.comparisons)]
    for report in reports:
        compare(report, ascent_ms, return_ms)
    print(json.dumps({
        "schema_version": 1,
        "reference_ascent_ms": ascent_ms,
        "reference_clear_to_loaded_ms": return_ms,
        "captures": reports,
    }, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
