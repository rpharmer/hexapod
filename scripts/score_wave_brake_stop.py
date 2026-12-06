#!/usr/bin/env python3
"""Score a pending WAVE brake without counting any lift."""
import argparse
import gzip
import json
import math
from pathlib import Path
import sys

FIRST_CONTROL_US = 1_007_000
CONTROL_US = 5_000
EXPECTED_SAMPLES = 9000
LAST_WALK_SAMPLE = 8980
MIN_CAPTURE_SAMPLES = 64
LOAD_DWELL_SAMPLES = 16

def records(path, kind):
    marker = f'{{"kind":"{kind}"'
    with gzip.open(path, "rt") as stream:
        for line in stream:
            start = line.find(marker)
            if start != -1:
                value, _ = json.JSONDecoder().raw_decode(line[start:])
                if value["schema_version"] != 1:
                    raise ValueError(f"Unsupported {kind} schema")
                yield value

def indexed(path, kind, key):
    result = {}
    for row in records(path, kind):
        sample = row[key]
        if sample in result:
            raise ValueError(f"Duplicate sample {sample} in {kind}")
        result[sample] = row
    return result

def score(case):
    server, sim = case / "server.log.gz", case / "sim.log.gz"
    decisions = indexed(server, "pending_wave_capture", "sample_id")
    physics = indexed(sim, "foot_physics_trace", "sequence_id")
    first = next((sample for sample, row in decisions.items() if row["stage"] == "brake"), None)
    if decisions and sorted(decisions) != list(range(min(decisions), max(decisions) + 1)):
        raise ValueError("Gap in pending-gait decisions")
    for sample, row in decisions.items():
        if sample not in physics or row["time_us"] != FIRST_CONTROL_US + (sample - 1) * CONTROL_US:
            raise ValueError(f"Unpaired pending-gait sample {sample}")
    approach = [row for row in decisions.values() if row["stage"] == "approach"]
    approach_report = {}
    if approach:
        scales = [row["approach_scale"] for row in approach]
        if any(not 0.0 <= value <= 1.0 for value in scales) or any(a < b for a, b in zip(scales, scales[1:])):
            raise ValueError("Invalid approach demand ramp")
        request_sample = approach[0]["sample_id"]
        if scales[0] != 1.0:
            raise ValueError("First pending tick did not retain outgoing demand")
        def speed(seq):
            return math.hypot(*(physics[seq]["chassis_velocity_sim_mps"][i] for i in (0, 2)))
        approach_report = {
            "request_sample": request_sample,
            "duration_ms": len(approach) * CONTROL_US / 1000,
            "budgeted_samples": sum(row["accel_budget_mps2"] > 0 for row in approach),
            "last_scale": scales[-1],
            "request_speed_mps": speed(request_sample),
            "last_speed_mps": speed(approach[-1]["sample_id"]),
            "drain_sample": next((row["sample_id"] for row in decisions.values() if row["stage"] == "drain"), None),
            "best_budgeted_toe_speed_mps": min(
                (row["approach_toe_speed_mps"] for row in approach if row["accel_budget_mps2"] > 0), default=None),
        }
    if first is None:
        return {"qualified": False, "failures": ["brake_not_entered"], "physics_samples": len(physics),
                "approach": approach_report,
                "abort_sample": next((seq for seq, row in decisions.items() if row["stage"] == "aborted"), None)}
    poses = indexed(server, "wave_exchange_pose", "sample_id")
    starts = list(records(server, "contact_wave_owned_start"))
    abort = next((sample for sample, row in decisions.items()
                  if sample > first and row["stage"] == "aborted"), None)
    final = abort - 1 if abort is not None else max(decisions)
    selected = decisions[first]["selected_mask"]
    failures = []
    if selected.bit_count() != 3:
        raise ValueError("Expected one selected support triangle")
    continuous = (1 << 64) - 1
    peak_tilt = 0.0
    initial = terminal = peak_speed = None
    first_loss = qualified = later_certificate = None
    recent_valid_triangles = []
    peak_gaps = [0.0] * 6
    for sample in range(first, final + 1):
        row = decisions[sample]
        frame, pose = physics[sample], poses[sample]
        if row["time_us"] != FIRST_CONTROL_US + (sample - 1) * CONTROL_US or pose["time_us"] != row["time_us"]:
            raise ValueError(f"Unpaired capture sample {sample}")
        if row["stage"] != "brake" or row["selected_mask"] != selected:
            raise ValueError(f"Unexpected phase or selected mask at {sample}")
        if frame["solver_status"] not in (0, 1) or not math.isclose(frame["dt_s"], CONTROL_US / 1e6, rel_tol=1e-6):
            raise ValueError(f"Unusable physics sample {sample}")
        load_mask = 0
        for foot in frame["legs"]:
            leg = foot["leg"]
            gap = foot["plane_clearance_m"]
            impulse = foot["normal_impulse_ns"]
            if not math.isfinite(gap) or not math.isfinite(impulse):
                raise ValueError(f"Unusable contact sample {sample}")
            peak_gaps[leg] = max(peak_gaps[leg], gap)
            if foot["manifold_contact"] and impulse > frame["dt_s"]:
                load_mask |= 1 << leg
        available = row["load_triangles"]
        raw_verified = sum(1 << mask for mask in range(64) if mask.bit_count() == 3 and mask & load_mask == mask)
        continuous &= available & raw_verified
        if qualified is None and first_loss is None and not (continuous & (1 << selected)):
            first_loss = {"sample": sample, "elapsed_ms": (sample - first) * 5,
                          "missing_load": [leg for leg in range(6) if selected & ~load_mask & (1 << leg)]}
        speed = math.hypot(*(frame["chassis_velocity_sim_mps"][i] for i in (0, 2)))
        tilt = math.hypot(*pose["attitude_rpy_rad"][:2])
        if not (math.isfinite(speed) and math.isfinite(tilt)):
            raise ValueError(f"Unusable chassis sample {sample}")
        peak_tilt = max(peak_tilt, tilt)
        if initial is None:
            initial = peak_speed = speed
        peak_speed = max(peak_speed, speed)
        terminal = speed
        # Look for a fresh certificate during the grounded hold. The original
        # first-triangle verdict above is still scored on its full history.
        grounded = all(foot["manifold_contact"] for foot in frame["legs"])
        current = available & raw_verified if grounded and speed <= .008 / .580 and tilt <= .20 else 0
        recent_valid_triangles.append(current)
        if len(recent_valid_triangles) > LOAD_DWELL_SAMPLES + 1:
            recent_valid_triangles.pop(0)
        if later_certificate is None and len(recent_valid_triangles) == LOAD_DWELL_SAMPLES + 1:
            candidates = row["sustained_triangles"]
            for observed in recent_valid_triangles:
                candidates &= observed
            if candidates:
                mask = (candidates & -candidates).bit_length() - 1
                later_certificate = {"sample": sample, "mask": mask,
                                     "elapsed_ms": (sample - first) * CONTROL_US / 1000}
        # The controller's supplied certificate covers reach, tilt, combined
        # residual motion and its full dwell. Recheck raw load and translation.
        if (qualified is None and sample - first >= MIN_CAPTURE_SAMPLES
                and continuous & row["sustained_triangles"] & (1 << selected)
                and speed <= .008 / .580 and tilt <= .20):
            qualified = sample
    if abort is not None:
        failures.append("brake_aborted")
    if abort is None and final < LAST_WALK_SAMPLE:
        failures.append("incomplete_brake_trace")
    if starts:
        failures.append("unexpected_owned_lift")
    if first_loss is not None:
        failures.append("selected_support_interrupted")
    if qualified is None:
        failures.append("brake_not_qualified")
    if terminal > .008 / .580:
        failures.append("moving_at_end")
    if peak_tilt > .20:
        failures.append("tilt")
    if sorted(physics) != list(range(1, EXPECTED_SAMPLES + 1)):
        failures.append("incomplete_replay")
    return dict(qualified=not failures, failures=failures, start_sample=first, abort_sample=abort,
                qualified_sample=qualified, selected_mask=selected, continuous_triangles=continuous,
                first_loss=first_loss, initial_planar_mps=initial, peak_planar_mps=peak_speed,
                terminal_planar_mps=terminal, peak_tilt_rad=peak_tilt, peak_gap_m=peak_gaps,
                physics_samples=len(physics), approach=approach_report, later_certificate=later_certificate)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path)
    args = parser.parse_args()
    results = {}
    for case in sorted(args.batch.glob("wave-tripod-owned-steps*")):
        if not (case / "result.json").exists():
            continue
        try:
            results[case.name] = score(case)
        except (KeyError, TypeError, ValueError) as error:
            results[case.name] = dict(qualified=False, failures=["trace_integrity"], error=str(error))
    print(json.dumps(results, indent=2))
    return 0 if len(results) == 3 and all(row.get("qualified", False) for row in results.values()) else 1

if __name__ == "__main__":
    sys.exit(main())
