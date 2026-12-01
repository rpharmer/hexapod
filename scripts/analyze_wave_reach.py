#!/usr/bin/env python3
"""Audit WAVE reach forecasts using later measurements from lockstep replay traces."""

import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import gzip
import json
import math
from pathlib import Path
import re
from statistics import median
import tomllib

from qualify_gait_handoffs import (
    FIRST_CONTROL_US, PERIOD_US, audit_deferred_wave_steps, booked_transfer_outcome, traces,
)


# Use one forecast per executed release and allow the scheduler's forecast to
# differ from its eventual release tick. A release can be delayed by the gate.
MIN_LEAD_US = 25_000
MAX_LEAD_US = 250_000
MAX_RELEASE_ERROR_US = 50_000
LOAD_THRESHOLD_N = 1.0
OWNED_FLIGHT_CLEARANCE_M = 0.002
MARGIN_EPS_M = 1e-12


def subtract(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y*w - z*v, z*u - x*w, x*v - y*u


def rotate_euler(v, angles):
    roll, pitch, yaw = angles
    x, y, z = v
    y, z = math.cos(roll)*y - math.sin(roll)*z, math.sin(roll)*y + math.cos(roll)*z
    x, z = math.cos(pitch)*x + math.sin(pitch)*z, -math.sin(pitch)*x + math.cos(pitch)*z
    return math.cos(yaw)*x - math.sin(yaw)*y, math.sin(yaw)*x + math.cos(yaw)*y, z


def rotate_body_rate(v, rate, elapsed_s):
    speed = math.hypot(*rate)
    theta = speed * elapsed_s
    if abs(theta) <= 1e-12:
        return v
    axis = tuple(w / speed for w in rate)
    s, c = math.sin(theta), math.cos(theta)
    dot = math.fsum(a * b for a, b in zip(axis, v, strict=True))
    return tuple(c*p + s*q + (1-c)*dot*r for p, q, r in zip(v, cross(axis, v), axis, strict=True))


def margin(point_body, foot):
    x, y, z = subtract(point_body, foot["coxa_body_m"])
    coxa, femur, tibia = foot["leg_lengths_m"]
    distance = math.hypot(math.hypot(x, y) - coxa, z)
    return min(distance - abs(femur-tibia), femur+tibia - distance)


def anchor_margin(anchor, origin, attitude, foot, rate=(0.0, 0.0, 0.0), elapsed_s=0.0):
    delta = subtract(anchor, origin)
    # R = Rz Ry Rx. Apply its transpose in reverse order, then reverse the
    # body-fixed rotation used by the preview to advance the initial pose.
    roll, pitch, yaw = attitude
    x, y, z = rotate_euler(delta, (0.0, 0.0, -yaw))
    x, y, z = rotate_euler((x, y, z), (0.0, -pitch, 0.0))
    body = rotate_euler((x, y, z), (-roll, 0.0, 0.0))
    return margin(rotate_body_rate(body, rate, -elapsed_s), foot)


def predicted_body_origin(pose, elapsed_s):
    return tuple(p + elapsed_s*v for p, v in zip(
        pose["geometry_origin_world_m"], pose["velocity_world_mps"], strict=True))


def predicted_margin(anchor, pose, elapsed_s, foot):
    return anchor_margin(anchor, predicted_body_origin(pose, elapsed_s),
                         pose["attitude_rpy_rad"], foot, pose["angular_rate_body_radps"], elapsed_s)


def inset_horizon(evaluate, duration_s, inset_m):
    # Match stanceInsetHorizon's eight-sample forecast to audit the replay join.
    if evaluate(0.0) < inset_m - MARGIN_EPS_M:
        return 0.0
    inside_s = 0.0
    for tick in range(1, 9):
        outside_s = duration_s * tick / 8
        if evaluate(outside_s) >= inset_m - MARGIN_EPS_M:
            inside_s = outside_s
            continue
        for _ in range(8):
            middle_s = (inside_s + outside_s) / 2
            if evaluate(middle_s) >= inset_m - MARGIN_EPS_M:
                inside_s = middle_s
            else:
                outside_s = middle_s
        return inside_s
    return duration_s


def unique_index(items, key):
    index = {}
    for item in items:
        value = item[key]
        if value in index:
            raise ValueError(f"Duplicate {key} {value}")
        index[value] = item
    return index


def read_case(directory):
    with gzip.open(directory / "server.log.gz") as log:
        poses = unique_index(traces(log, "wave_exchange_pose"), "time_us")
        forecasts = list(traces(log, "wave_exchange_preview"))
        feet_by_leg = defaultdict(dict)
        for row in traces(log, "foothold_reach_trace"):
            if row["time_us"] in poses:
                if row["time_us"] in feet_by_leg[row["leg"]]:
                    raise ValueError("Duplicate foot sample for a measured pose")
                feet_by_leg[row["leg"]][row["time_us"]] = row
    with gzip.open(directory / "sim.log.gz") as log:
        physics = unique_index(traces(log, "foot_physics_trace"), "sequence_id")
    result = json.loads((directory / "result.json").read_text())
    if not poses or not forecasts or not physics:
        raise ValueError("Incomplete pose, forecast or physics traces")
    for time, pose in poses.items():
        sequence = pose["sample_id"]
        if (sequence not in physics or
                time != FIRST_CONTROL_US + (sequence - 1) * PERIOD_US or
                not math.isclose(physics[sequence]["dt_s"], PERIOD_US / 1e6, rel_tol=1e-6)):
            raise ValueError(f"Invalid lockstep pose/physics join at {time}")
    return result, poses, forecasts, feet_by_leg, physics


def loads_near(physics, sequence, leg):
    samples = [physics.get(tick) for tick in range(sequence - 1, sequence + 3)]
    if any(sample is None or sample["solver_status"] not in (0, 1) for sample in samples):
        return None
    return sum(sample["legs"][leg]["normal_impulse_ns"] for sample in samples) / (4 * PERIOD_US / 1e6)


def sphere_drift(physics, start_seq, end_seq, leg):
    a, b = (physics[seq]["legs"][leg]["sphere_center_sim_m"] for seq in (start_seq, end_seq))
    return math.dist((a[0], a[2]), (b[0], b[2]))


def evaluated_stages(anchor, start, later, later_foot, foot, elapsed_s):
    inset = foot["planning_inset_m"]
    p_origin = predicted_body_origin(start, elapsed_s)
    p_attitude = start["attitude_rpy_rad"]
    rate = start["angular_rate_body_radps"]
    actual_origin = later["geometry_origin_world_m"]
    actual_attitude = later["attitude_rpy_rad"]
    # Hold the forecast's height reference offset constant in the pose
    # substitution. A second stage then includes any transported offset.
    start_offset = start["geometry_origin_world_m"][2] - start["measured_origin_world_m"][2]
    measured_origin = (*later["measured_origin_world_m"][:2],
                       later["measured_origin_world_m"][2] + start_offset)
    raw_pose = anchor_margin(anchor, measured_origin, actual_attitude, foot)
    at_actual_pose = anchor_margin(anchor, actual_origin, actual_attitude, foot)
    return {
        "predicted_inset": anchor_margin(anchor, p_origin, p_attitude, foot, rate, elapsed_s) - inset,
        "observed_translation_inset": anchor_margin(
            anchor, measured_origin, p_attitude, foot, rate, elapsed_s) - inset,
        "observed_attitude_inset": anchor_margin(anchor, p_origin, actual_attitude, foot) - inset,
        "observed_pose_fixed_reference_inset": raw_pose - inset,
        "observed_pose_inset": at_actual_pose - inset,
        "observed_pose_physical_annulus": at_actual_pose,
        "moving_measured_foot_physical_annulus": margin(later_foot, foot),
    }


def compare_exchange(forecast, time, poses, feet, physics, *, through_path):
    start_us = forecast["time_us"]
    start = poses[start_us]
    later = poses[time]
    elapsed_s = (time - start_us) / 1e6
    for leg, foot in enumerate(forecast["feet"]):
        if "observed_stance_world_m" not in foot:
            continue
        load = loads_near(physics, later["sample_id"], leg)
        samples = range(start_us, time + PERIOD_US, PERIOD_US) if through_path else (time,)
        # Treat a missing or invalid measurement as unavailable evidence.
        if load is None or any(t not in poses or t not in feet[leg] or
                               feet[leg][t]["measured_foot_body_m"] is None for t in samples):
            continue
        drift = sphere_drift(physics, start["sample_id"], later["sample_id"], leg)
        known_stance = all(feet[leg][t]["stance_kinematics"] for t in samples)
        for reference in ("resolved", "observed"):
            anchor = foot[f"{reference}_stance_world_m"]
            at_release = evaluated_stages(
                anchor, start, later, feet[leg][time]["measured_foot_body_m"], foot, elapsed_s)
            if through_path:
                by_stage = defaultdict(list)
                for t in samples:
                    stages = evaluated_stages(
                        anchor, start, poses[t], feet[leg][t]["measured_foot_body_m"], foot, (t - start_us) / 1e6)
                    for key, value in stages.items():
                        by_stage[key].append(value)
                evaluated = {key: min(values) for key, values in by_stage.items()}
            else:
                evaluated = at_release
            yield {
                "forecast_us": start_us,
                "evaluation_us": time,
                "outgoing": forecast["outgoing"],
                "leg": leg,
                "reference": reference,
                "forecast_lead_s": forecast["lead_s"],
                "elapsed_s": elapsed_s,
                "stance_kinematics_through_window": known_stance,
                "release_normal_load_n": load,
                "loaded": load >= LOAD_THRESHOLD_N,
                "physical_foot_displacement_m": drift,
                "margins_m": evaluated,
                "release_margins_m": at_release,
            }


def audit_booked_load(booking, outcome, receivers, feet, physics):
    """Measure whether the observed loads alone could authorize each release."""
    donor = booking["leg"]
    booked_us = round(booking["at_ms"] * 1000)
    release_us = math.ceil(booking["release_ms"] * 1000 / PERIOD_US) * PERIOD_US
    deadline_us = round(booking["deadline_ms"] * 1000)
    end_us = deadline_us
    if outcome:
        end_us = min(end_us, round(outcome["at_ms"] * 1000) + PERIOD_US)
    min_donor_load = None
    donor_at_release = None
    receivers_at_release = None
    first_jointly_loaded_ms = None
    first_receiver_support_loss_ms = None
    first_preparation_force_ms = None
    first_confirmed_force_ms = None
    first_release_load_rebound = None
    previous_ready_load = None
    confirmed_samples = 0
    jointly_loaded_samples = 0
    longest_loaded_run = 0
    grounded_below_load_samples = 0
    observed_preparation_samples = 0
    observed_samples = 0
    for elapsed_us in range(booked_us + PERIOD_US, end_us, PERIOD_US):
        if elapsed_us == release_us:
            confirmed_samples = 0
            previous_ready_load = None
        time = FIRST_CONTROL_US + elapsed_us
        frame = physics.get(elapsed_us // PERIOD_US + 1)
        contact = [feet[leg].get(time) for leg in receivers]
        if frame is None or frame["solver_status"] not in (0, 1) or any(row is None for row in contact):
            confirmed_samples = 0
            jointly_loaded_samples = 0
            previous_ready_load = None
            continue
        loads = [row["normal_impulse_ns"] * 1e6 / PERIOD_US for row in frame["legs"]]
        load = loads[donor]
        if elapsed_us == release_us:
            donor_at_release = load
            receivers_at_release = {leg: loads[leg] for leg in receivers}
        grounded = all(row["fused_contact"] for row in contact)
        loaded = grounded and all(loads[leg] > LOAD_THRESHOLD_N for leg in receivers)
        confirmed_samples = confirmed_samples + 1 if loaded and 0.0 <= load <= LOAD_THRESHOLD_N else 0
        if elapsed_us < release_us:
            observed_preparation_samples += 1
            if confirmed_samples >= 2 and first_preparation_force_ms is None:
                first_preparation_force_ms = elapsed_us / 1000
            continue
        observed_samples += 1
        if (loaded and load > LOAD_THRESHOLD_N and previous_ready_load is not None
                and first_release_load_rebound is None):
            donor_trace = feet[donor].get(time, {})
            ground_z = donor_trace.get("support_world_z_m")
            issued = donor_trace.get("previous_issued_foot_world_m")
            requested_z = donor_trace.get("emitted_world_z_m")
            first_release_load_rebound = {
                "at_ms": elapsed_us / 1000,
                "previous_load_n": previous_ready_load,
                "load_n": load,
                "receiver_loads_n": {leg: loads[leg] for leg in receivers},
                "donor_manifold_contact": frame["legs"][donor]["manifold_contact"],
                "requested_above_ground_m": (requested_z - ground_z
                                             if requested_z is not None and ground_z is not None else None),
                "issued_above_ground_m": (issued[2] - ground_z
                                          if issued is not None and ground_z is not None else None),
            }
        previous_ready_load = load if loaded and 0.0 <= load <= LOAD_THRESHOLD_N else None
        grounded_below_load_samples += grounded and not loaded
        jointly_loaded_samples = jointly_loaded_samples + 1 if loaded else 0
        longest_loaded_run = max(longest_loaded_run, jointly_loaded_samples)
        min_donor_load = load if min_donor_load is None else min(min_donor_load, load)
        if loaded and first_jointly_loaded_ms is None:
            first_jointly_loaded_ms = elapsed_us / 1000
        if not loaded and first_jointly_loaded_ms is not None and first_receiver_support_loss_ms is None:
            first_receiver_support_loss_ms = elapsed_us / 1000
        if confirmed_samples >= 2 and first_confirmed_force_ms is None:
            first_confirmed_force_ms = elapsed_us / 1000
    return {
        "observed_preparation_samples": observed_preparation_samples,
        "observed_samples": observed_samples,
        "donor_load_at_earliest_release_n": donor_at_release,
        "receiver_loads_at_earliest_release_n": receivers_at_release,
        "min_donor_load_n": min_donor_load,
        "first_jointly_loaded_receivers_ms": first_jointly_loaded_ms,
        "first_receiver_support_loss_after_acquisition_ms": first_receiver_support_loss_ms,
        "longest_joint_receiver_load_run_ms": longest_loaded_run * PERIOD_US / 1000,
        "grounded_receivers_below_load_samples": grounded_below_load_samples,
        "first_consecutive_force_ready_before_release_ms": first_preparation_force_ms,
        "first_consecutive_force_ready_ms": first_confirmed_force_ms,
        "first_release_load_rebound": first_release_load_rebound,
        "first_force_ready_time_to_deadline_ms": (deadline_us / 1000 - first_confirmed_force_ms
                                                  if first_confirmed_force_ms is not None else None),
    }


def audit_owned_joint_tracking(traces_by_time, physical_feet, start, finish):
    start_us = FIRST_CONTROL_US + (start - 1) * PERIOD_US
    rows = []
    for seq in range(start, finish + 1):
        row = traces_by_time.get(FIRST_CONTROL_US + (seq - 1) * PERIOD_US, {})
        if row.get("owned_start_us") == start_us and row.get("previous_issued_foot_world_m") is not None:
            rows.append((seq, row))
    if not rows or rows[0][0] != start:
        return None
    start_row = rows[0][1]
    peak, row = max(rows, key=lambda item: item[1]["previous_issued_foot_world_m"][2])
    joint_errors = [subtract(s["previous_issued_joints_rad"], s["measured_joints_rad"]) for _, s in rows]
    # A controller record contains the previous bus write. Pair it with the
    # target from that tick to distinguish command shaping from plant tracking.
    command_errors = []
    for (before_seq, before), (seq, sample) in zip(rows, rows[1:]):
        if before_seq + 1 == seq and sample.get("previous_issued_foot_body_m") is not None:
            command_errors.append((math.dist(before["emitted_body_m"], sample["previous_issued_foot_body_m"]), seq))
    peak_command_error = max(command_errors, default=None)
    last_seq, last = rows[-1]
    physical_at_end = physical_feet[finish]
    return {
        "observed_samples": len(rows),
        "at_issued_height_peak_ms": (peak - start) * PERIOD_US / 1000,
        "issued_world_rise_m": (row["previous_issued_foot_world_m"][2] -
                                start_row["previous_issued_foot_world_m"][2]),
        "physical_world_rise_m": (physical_feet[peak]["sphere_center_sim_m"][1] -
                                  physical_feet[start]["sphere_center_sim_m"][1]),
        "physical_clearance_m": physical_feet[peak]["plane_clearance_m"],
        "issued_minus_measured_at_peak_rad": subtract(row["previous_issued_joints_rad"], row["measured_joints_rad"]),
        "measured_joint_rates_at_peak_radps": row["measured_joint_rates_radps"],
        "peak_absolute_error_rad": [max(map(abs, errors)) for errors in zip(*joint_errors, strict=True)],
        "peak_fitted_target_to_issued_error_m": (peak_command_error[0] if peak_command_error else None),
        "peak_fitted_target_to_issued_error_after_commit_ms": (
            (peak_command_error[1] - start) * PERIOD_US / 1000 if peak_command_error else None),
        "last_command_sample": {
            "after_commit_ms": (last_seq - start) * PERIOD_US / 1000,
            "ground_reference_m": start_row["support_world_z_m"],
            "fitted_world_z_m": last["emitted_world_z_m"],
            "previous_issued_world_z_m": last["previous_issued_foot_world_m"][2],
        },
        "physical_at_outcome": {
            "clearance_m": physical_at_end["plane_clearance_m"],
            "normal_load_n": physical_at_end["normal_impulse_ns"] * 1e6 / PERIOD_US,
            "contact": physical_at_end["manifold_contact"],
        },
    }


def audit_booked_flight(booking, release, steps, feet, physics):
    """Measure travel and clearance separately for the executor's flight."""
    if not release or release["action"] != "release":
        return None
    donor = booking["leg"]
    commit_ms = release["at_ms"]
    end = next((step for step in steps if step["event"] == "end" and
                step["leg"] == donor and step["commit_ms"] == commit_ms), None)
    if end is None:
        return None
    start = round(commit_ms * 1000) // PERIOD_US + 1
    finish = round(end["at_ms"] * 1000) // PERIOD_US + 1
    booked = round(booking["at_ms"] * 1000) // PERIOD_US + 1
    frames = [physics.get(seq) for seq in range(booked, finish + 1)]
    if not (booked <= start <= finish) or any(
            frame is None or frame["solver_status"] not in (0, 1) for frame in frames):
        return None
    foot = {seq: frame["legs"][donor] for seq, frame in enumerate(frames, booked)}
    peak = max(range(start, finish + 1), key=lambda seq: foot[seq]["plane_clearance_m"])
    chassis_rise_m = (physics[peak]["chassis_position_sim_m"][1] -
                      physics[start]["chassis_position_sim_m"][1])
    foot_rise_m = foot[peak]["sphere_center_sim_m"][1] - foot[start]["sphere_center_sim_m"][1]
    initial_targets = feet[donor].get(FIRST_CONTROL_US + (start - 1) * PERIOD_US, {})
    peak_targets = feet[donor].get(FIRST_CONTROL_US + (peak - 1) * PERIOD_US, {})
    initial_issued = initial_targets.get("previous_issued_foot_world_m")
    peak_issued = peak_targets.get("previous_issued_foot_world_m")
    clear = [seq for seq in range(start, finish + 1)
             if not foot[seq]["manifold_contact"] and foot[seq]["plane_clearance_m"] >= OWNED_FLIGHT_CLEARANCE_M]
    release_contact = next((seq for seq in range(start, finish + 1) if not foot[seq]["manifold_contact"]), None)
    clear_pair = next((b for a, b in zip(clear, clear[1:]) if b == a + 1), None)
    loaded_after_clear = []
    if clear_pair is not None:
        loaded_after_clear = [seq for seq in range(clear_pair + 1, finish + 1)
                              if foot[seq]["manifold_contact"]
                              and foot[seq]["normal_impulse_ns"] * 1e6 / PERIOD_US > LOAD_THRESHOLD_N]
    loaded_pair = next((b for a, b in zip(loaded_after_clear, loaded_after_clear[1:]) if b == a + 1), None)
    plant = next((seq for seq in range(start, booked - 1, -1) if foot[seq]["manifold_contact"]), None)
    landing = None
    if clear and end["outcome"] == "landed":
        landing = next((seq for seq in range(clear[-1] + 1, finish + 1) if foot[seq]["manifold_contact"]), None)
    placement_m = (sphere_drift(physics, plant, landing, donor)
                   if plant is not None and landing is not None else None)
    precommit = None
    if plant is not None:
        precommit = {
            "since_contact_ms": (start - plant) * PERIOD_US / 1000,
            "travel_m": sphere_drift(physics, plant, start, donor),
            "peak_clearance_m": max(foot[seq]["plane_clearance_m"] for seq in range(plant, start + 1)),
        }
    tracking = audit_owned_joint_tracking(feet[donor], foot, start, finish)
    return {
        "outcome": end["outcome"],
        "noncontact_clear_samples": len(clear),
        "first_no_manifold_contact_after_commit_ms": (
            (release_contact - start) * PERIOD_US / 1000 if release_contact is not None else None),
        "first_physical_clearance_pair_after_commit_ms": (
            (clear_pair - start) * PERIOD_US / 1000 if clear_pair is not None else None),
        "first_physical_loaded_contact_pair_after_commit_ms": (
            (loaded_pair - start) * PERIOD_US / 1000 if loaded_pair is not None else None),
        "peak_clearance_m": foot[peak]["plane_clearance_m"],
        "at_peak_clearance": {
            "elapsed_ms": (peak - start) * PERIOD_US / 1000,
            "chassis_rise_m": chassis_rise_m,
            "chassis_relative_foot_rise_m": foot_rise_m - chassis_rise_m,
            "estimated_issued_foot_rise_m": (peak_issued[2] - initial_issued[2]
                                             if peak_issued is not None and initial_issued is not None else None),
        },
        "commit_to_outcome_travel_m": sphere_drift(physics, start, finish, donor),
        "plant_to_landing_travel_m": placement_m,
        "before_commit": precommit,
        **({"joint_tracking": tracking} if tracking else {}),
    }


def reach_geometry(forecasts):
    geometry = {}
    keys = ("coxa_body_m", "leg_lengths_m", "planning_inset_m")
    for preview in forecasts:
        for leg, foot in enumerate(preview["feet"]):
            if all(key in foot for key in keys):
                dimensions = {key: foot[key] for key in keys}
                if leg in geometry and dimensions != geometry[leg]:
                    raise ValueError(f"Changing WAVE reach geometry for leg {leg}")
                geometry[leg] = dimensions
    return geometry


def read_exchange_fit_checks(directory, stage):
    checks = defaultdict(list)
    stage_marker = f"stage={stage}".encode()
    with gzip.open(directory / "server.log.gz") as log:
        for line in log:
            if b"[wave-exchange-fit]" not in line or stage_marker not in line:
                continue
            fields = dict(re.findall(rb"(\w+)=([-\w.]+)", line))
            at_ms = (int(fields[b"time_us"]) - FIRST_CONTROL_US) / 1000
            fitted = fields[b"fit"] == b"1"
            checks[int(fields[b"leg"])].append({
                "at_ms": at_ms,
                "fit": fitted,
                "support_s": float(fields[b"support_s"]),
                "swing_budget_s": float(fields[b"budget_s"]),
                "support_limit": int(fields[b"support_limit"]) if b"support_limit" in fields else None,
                "limiting_leg": int(fields[b"support_leg"]),
                "selected_s": float(fields[b"selected_s"]) if fitted else None,
                "predicted_clearance_m": float(fields[b"predicted_clearance_mm"]) / 1000 if fitted else None,
            })
    return checks


def audit_planted_swing_misses(result, poses, geometry, feet, checks):
    """Trace planted misses to the preparation checks recorded for that foot."""
    records = []
    for miss in result.get("clearance_misses", []):
        if miss["first_swing_command"] is not None:
            continue
        leg, start, end = miss["leg"], miss["start_ms"], miss["end_ms"]
        booking = next((entry for entry in reversed(result.get("wave_exchange_bookings", []))
                        if entry["leg"] == leg and entry["at_ms"] < end and entry["deadline_ms"] >= start), None)
        first_ms = min(start, booking["at_ms"]) if booking else start
        window = [check for check in checks.get(leg, []) if first_ms <= check["at_ms"] < end]
        record = {"leg": leg, "start_ms": start, "end_ms": end, "preparation_checks": len(window),
                  "booking_at_ms": booking["at_ms"] if booking else None,
                  "first_check": window[0] if window else None,
                  "last_check": window[-1] if window else None}
        records.append(record)
        for check in window:
            foot = check["limiting_leg"]
            time_us = FIRST_CONTROL_US + round(check["at_ms"] * 1000)
            toe = feet.get(foot, {}).get(time_us, {}).get("measured_foot_body_m")
            # WaveSupportForecast::Limit::ReachInset corresponds to 2.
            if check["support_limit"] != 2 or foot not in geometry or time_us not in poses or toe is None:
                continue
            pose, dims = poses[time_us], geometry[foot]
            origin, attitude = pose["measured_origin_world_m"], pose["attitude_rpy_rad"]
            velocity, rate = pose["velocity_world_mps"], pose["angular_rate_body_radps"]
            anchor = tuple(a + b for a, b in zip(origin, rotate_euler(toe, attitude), strict=True))
            horizons = {}
            for name, v, w in (
                ("measured_twist", velocity, rate),
                ("without_vertical_motion", (*velocity[:2], 0.0), rate),
                ("without_planar_motion", (0.0, 0.0, velocity[2]), rate),
                ("without_yaw_rate", velocity, (*rate[:2], 0.0)),
                ("without_roll_pitch_rate", velocity, (0.0, 0.0, rate[2])),
            ):
                # Sample only the limiting foot's annulus. The receiving
                # triangle also has joint limits, load and support margin.
                horizon = 0.0
                for tick in range(34):
                    t = 0.020 * tick
                    moved = tuple(x + t * speed for x, speed in zip(origin, v, strict=True))
                    if anchor_margin(anchor, moved, attitude, dims, w, t) < dims["planning_inset_m"]:
                        break
                    horizon = t
                horizons[name] = horizon
            record["limiting_foot_reach"] = {
                "check_at_ms": check["at_ms"], "support_leg": foot,
                "starting_reserve_m": margin(toe, dims) - dims["planning_inset_m"],
                "annulus_horizon_s": horizons,
            }
            break
    return records


def audit_skipped_departure_motion(result, physics):
    """Measure any ordinary flight observed in a deferred window marked as skipped."""
    by_leg = defaultdict(list)
    for swing in result.get("swings", []):
        by_leg[swing["leg"]].append(swing)
    records = []
    tick_ms = PERIOD_US / 1000
    for pending in audit_deferred_wave_steps(result.get("wave_step_events", [])):
        if "skipped_at_ms" not in pending:
            continue
        leg, skip_ms = pending["leg"], pending["skipped_at_ms"]
        swing = next((row for row in by_leg[leg]
                      if row["start_ms"] <= pending["deferred_at_ms"] < row["end_ms"]
                      and row["first_swing_command"] is not None), None)
        if swing is None:
            continue
        release_ms = swing["start_ms"] + swing["first_swing_command"]["elapsed_ms"]
        if not pending["deferred_at_ms"] <= release_ms <= skip_ms:
            continue
        first = round(release_ms / tick_ms) + 1
        stop = next((round(row["start_ms"] / tick_ms) + 1
                     for row in by_leg[leg] if row["start_ms"] >= swing["end_ms"]), max(physics) + 1)
        clear = loaded = 0
        flight_ms = contact_ms = loaded_ms = None
        for seq in range(first, stop):
            frame = physics.get(seq)
            if frame is None or frame["solver_status"] not in (0, 1):
                clear = loaded = 0
                continue
            foot = frame["legs"][leg]
            ms = (seq - 1) * tick_ms
            contact = foot["manifold_contact"]
            clear = clear + 1 if not contact and foot["plane_clearance_m"] > OWNED_FLIGHT_CLEARANCE_M else 0
            if flight_ms is None and clear >= 2:
                flight_ms = ms
            if flight_ms is None:
                continue
            if contact and contact_ms is None:
                contact_ms = ms
            loaded = loaded + 1 if contact and foot["normal_impulse_ns"] * 1e6 / PERIOD_US > LOAD_THRESHOLD_N else 0
            if loaded >= 2:
                loaded_ms = ms
                break
        records.append({**pending, "ordinary_command_at_ms": release_ms,
                        "command_liftoff_safe": swing["first_swing_command"].get("safe_to_lift"),
                        "command_liftoff_clearance_m": swing["first_swing_command"].get("support_margin_m"),
                        "command_normal_load_n": swing["first_swing_command"].get("normal_load_n"),
                        "flight_confirmed_at_ms": flight_ms, "first_touch_at_ms": contact_ms,
                        "loaded_touchdown_confirmed_at_ms": loaded_ms})
    return records


def audit_booked_support(result, poses, forecasts, feet, physics, *, fit_checks=None):
    """Compare the actual reservation triangle at booking and first release check."""
    geometry = reach_geometry(forecasts)
    transfers = result.get("wave_load_transfer_events", [])
    steps = result.get("wave_step_events", [])
    rows = []
    for booking in result.get("wave_exchange_bookings", []):
        leg = booking["leg"]
        wait = next((t for t in transfers if t["leg"] == leg and t["at_ms"] == booking["at_ms"]
                     and t["action"] == "wait"), None)
        if wait is None or len(wait["support_group"]) != 3:
            raise ValueError(f"Missing receiving triangle for booked leg {leg}")
        outcome = booked_transfer_outcome(booking, transfers)
        check_ms = (outcome["at_ms"] if outcome and outcome["action"] == "release"
                    else math.ceil(booking["release_ms"] * 1000 / PERIOD_US) * PERIOD_US / 1000)
        start_us = FIRST_CONTROL_US + round(booking["at_ms"] * 1000)
        check_us = FIRST_CONTROL_US + round(check_ms * 1000)
        initial, later = poses.get(start_us), poses.get(check_us)
        load_window = audit_booked_load(booking, outcome, wait["support_group"], feet, physics)
        force_ready = load_window["first_consecutive_force_ready_ms"]
        force_ready_reach = None
        if force_ready is not None:
            force_us = FIRST_CONTROL_US + round(force_ready * 1000)
            force_ready_reach = {}
            for receiver in wait["support_group"]:
                foot = feet[receiver][force_us]["measured_foot_body_m"]
                dims = geometry.get(receiver)
                if foot is not None and dims is not None:
                    force_ready_reach[receiver] = margin(foot, dims) - dims["planning_inset_m"]
        support = []
        for foot in wait["support_group"]:
            booked = feet[foot].get(start_us)
            if (initial is None or later is None or foot not in geometry or booked is None or
                    not booked["fused_contact"] or booked["measured_foot_body_m"] is None):
                support.append({"leg": foot, "evidence": "unavailable_at_booking_or_check"})
                continue
            dims = geometry[foot]
            inset = dims["planning_inset_m"]
            origin = initial["measured_origin_world_m"]
            attitude = initial["attitude_rpy_rad"]
            actual = feet[foot].get(check_us, {}).get("measured_foot_body_m")
            if actual is None:
                support.append({"leg": foot, "evidence": "unavailable_at_check"})
                continue
            measured = booked["measured_foot_body_m"]
            anchor = tuple(p + x for p, x in zip(origin, rotate_euler(measured, attitude), strict=True))
            elapsed = (check_us - start_us) / 1e6
            projected = tuple(p + v * elapsed for p, v in zip(origin, initial["velocity_world_mps"], strict=True))
            support.append({
                "leg": foot,
                "booking_reserve_m": margin(measured, dims) - inset,
                "constant_twist_reserve_m": anchor_margin(
                    anchor, projected, attitude, dims, initial["angular_rate_body_radps"], elapsed) - inset,
                "observed_pose_fixed_anchor_reserve_m": anchor_margin(
                    anchor, later["measured_origin_world_m"], later["attitude_rpy_rad"], dims) - inset,
                "observed_foot_reserve_m": margin(actual, dims) - inset,
                "foot_slip_m": sphere_drift(physics, initial["sample_id"], later["sample_id"], foot),
                "check_load_n": physics[later["sample_id"]]["legs"][foot]["normal_impulse_ns"] * 1e6 / PERIOD_US,
            })
            if "commanded_velocity_world_mps" in initial:
                command_origin = tuple(p + v * elapsed for p, v in zip(
                    origin, initial["commanded_velocity_world_mps"], strict=True))
                support[-1]["commanded_twist_reserve_m"] = anchor_margin(
                    anchor, command_origin, attitude, dims, initial["commanded_angular_rate_body_radps"],
                    elapsed) - inset
        rows.append({"donor": leg, "booking_ms": booking["at_ms"], "check_ms": check_ms,
                     "outcome": outcome["action"] if outcome else "unobserved",
                     "support": support,
                     "force_ready_reach_m": force_ready_reach,
                     "owned_flight": audit_booked_flight(booking, outcome, steps, feet, physics),
                     "load_window": load_window})
        if outcome and outcome["action"] == "release":
            commit_ms = outcome["at_ms"]
            horizon = next((row for row in result.get("wave_following_support", ())
                            if row["stage"] == "release" and row["leg"] == leg and row["at_ms"] == commit_ms), None)
            finish = next((row for row in steps if row["event"] == "end" and row["leg"] == leg
                           and row["commit_ms"] == commit_ms), None)
            first_deferred = next((row for row in steps if row["event"] == "defer" and row["leg"] != leg
                                  and commit_ms < row["at_ms"] < finish["at_ms"]), None) if finish else None
            if horizon or first_deferred:
                rows[-1]["following_departure"] = {
                    "forecast_leg": horizon["next_donor"] if horizon else None,
                    "first_deferred_leg": first_deferred["leg"] if first_deferred else None,
                    "first_deferred_at_ms": first_deferred["at_ms"] if first_deferred else None,
                }
        if fit_checks is not None:
            last_check_ms = outcome["at_ms"] if outcome else booking["deadline_ms"]
            checks = [check for check in fit_checks.get(leg, ())
                      if booking["release_ms"] <= check["at_ms"] <= last_check_ms]
            fits = [check for check in checks if check["fit"]]
            first_pair = next((b for a, b in zip(fits, fits[1:])
                               if b["at_ms"] - a["at_ms"] == PERIOD_US / 1000), None)
            rows[-1]["live_fit"] = {
                "checks": len(checks),
                "first_check": checks[0] if checks else None,
                "first_fit": fits[0] if fits else None,
                "first_consecutive_fit": first_pair,
                "limiting_legs_on_failed_checks": dict(Counter(
                    check["limiting_leg"] for check in checks if not check["fit"])),
            }
    return rows


def audit_following_paths(directory, result, poses, forecasts, feet, physics):
    """Use a selected forecast's same anchors on the later measured body path."""
    geometry = reach_geometry(forecasts)
    landed = {(FIRST_CONTROL_US + round(step["commit_ms"] * 1000), step["leg"]): step["at_ms"]
              for step in result.get("wave_step_events", ()) if step.get("outcome") == "landed"}
    rows = []
    with gzip.open(directory / "server.log.gz") as log:
        for sample in traces(log, "wave_following_witness"):
            time, donor = sample["time_us"], sample["donor"]
            landing_ms = landed.get((time, donor))
            if landing_ms is None:
                continue
            legs = sample["legs"]
            anchors = dict(zip(legs, sample["anchors_m"], strict=True))
            if len(anchors) != 3 or donor not in anchors or sample["next_donor"] in anchors:
                raise ValueError(f"Invalid following support triangle at {time} us")
            landing_us = FIRST_CONTROL_US + round(landing_ms * 1000)
            release, handoff = poses[time], poses[landing_us]
            predicted_origin = predicted_body_origin(release, (landing_us - time) / 1e6)
            height_error_m = handoff["measured_origin_world_m"][2] - predicted_origin[2]
            losses = {"reach": None, "load": None}
            checked_samples = 0
            ticks = math.floor((sample["horizon_s"] * 1e6 + 0.001) / PERIOD_US)
            for tick in range(ticks + 1):
                stamp = landing_us + tick * PERIOD_US
                pose = poses.get(stamp)
                frame = physics.get(pose["sample_id"]) if pose else None
                if frame is None or frame["solver_status"] not in (0, 1) or any(stamp not in feet[i] for i in legs):
                    break
                checked_samples += 1
                elapsed_ms = tick * PERIOD_US / 1000
                if losses["reach"] is None:
                    failed = [i for i in legs if anchor_margin(anchors[i], pose["measured_origin_world_m"],
                              pose["attitude_rpy_rad"], geometry[i]) < geometry[i]["planning_inset_m"] - MARGIN_EPS_M]
                    if failed:
                        losses["reach"] = {"after_landing_ms": elapsed_ms, "legs": failed}
                if losses["load"] is None:
                    failed = [i for i in legs if not feet[i][stamp]["fused_contact"] or
                              frame["legs"][i]["normal_impulse_ns"] * 1e6 / PERIOD_US <= LOAD_THRESHOLD_N]
                    if failed:
                        losses["load"] = {"after_landing_ms": elapsed_ms, "legs": failed}
            rows.append(sample | {
                "observed_landing_ms": landing_ms,
                "observed_minus_predicted_height_at_landing_m": height_error_m,
                "first_fixed_anchor_reach_loss": losses["reach"],
                "first_observed_load_loss": losses["load"],
                "observed_samples": checked_samples,
            })
    return rows


def confirmed_touchdowns(physics):
    """Index physical plants confirmed after two clear and two contact samples."""
    starts = {}
    clear = [0] * 6
    contact = [0] * 6
    airborne = [False] * 6
    previous = 0
    for sequence, frame in sorted(physics.items()):
        if sequence != previous + 1 or frame["solver_status"] not in (0, 1):
            clear[:] = [0] * 6
            contact[:] = [0] * 6
            airborne[:] = [False] * 6
            starts[sequence] = {}
            previous = sequence
            continue
        plants = starts.get(previous, {}).copy()
        for leg, foot in enumerate(frame["legs"]):
            grounded = foot["manifold_contact"]
            clear[leg] = clear[leg] + 1 if not grounded and foot["plane_clearance_m"] >= OWNED_FLIGHT_CLEARANCE_M else 0
            contact[leg] = contact[leg] + 1 if grounded else 0
            if clear[leg] >= 2:
                plants.pop(leg, None)
                airborne[leg] = True
            if airborne[leg] and contact[leg] >= 2:
                plants[leg] = sequence - 1
                airborne[leg] = False
        starts[sequence] = plants
        previous = sequence
    return starts


def audit_proposal_reach(directory, poses, forecasts, feet, physics):
    """Compare the first and longest support proposals in each WAVE bout."""
    candidates = {}
    scenario = tomllib.loads((directory / "scenario.toml").read_text())
    events = scenario["events"]
    wave_starts = [event["at_ms"] for before, event in zip(events, events[1:])
                   if event["mode"] == "WALK" and event["gait"] == "WAVE"
                   and (before["mode"] != "WALK" or before["gait"] != "WAVE")]
    with gzip.open(directory / "server.log.gz") as log:
        for line in log:
            if b"[wave-exchange-fit]" not in line:
                continue
            values = dict(re.findall(rb"(\w+)=([-\w.]+)", line))
            if values.get(b"stage") != b"prepare" or b"support_mask" not in values:
                continue
            time = int(values[b"time_us"])
            donor = int(values[b"leg"])
            mask = int(values[b"support_mask"])
            group = [leg for leg in range(6) if mask & (1 << leg)]
            at_ms = (time - FIRST_CONTROL_US) / 1000
            bout = bisect_right(wave_starts, at_ms) - 1
            if bout < 0 or donor not in range(6) or donor in group or len(group) != 3 or time not in poses:
                raise ValueError(f"Invalid WAVE support proposal at {time}")
            row = {
                "time_us": time, "at_ms": at_ms, "donor": donor, "receiving_legs": group,
                "support_horizon_s": float(values[b"support_s"]), "swing_budget_s": float(values[b"budget_s"]),
                "limiting_leg": int(values[b"support_leg"]), "fit": values[b"fit"] == b"1",
            }
            first, best = candidates.get((bout, donor), (row, row))
            if row["support_horizon_s"] > best["support_horizon_s"]:
                best = row
            candidates[bout, donor] = first, best
    if not candidates:
        return []
    geometry = reach_geometry(forecasts)
    touchdowns = confirmed_touchdowns(physics)
    for first, best in candidates.values():
        for row in (first,) if first is best else (first, best):
            time = row["time_us"]
            pose = poses[time]
            seq = pose["sample_id"]
            row["receiving_feet"] = []
            for leg in row["receiving_legs"]:
                observed = feet[leg][time]
                physical = physics[seq]["legs"][leg]
                dims = geometry.get(leg)
                foot = observed["measured_foot_body_m"]
                sample = {"leg": leg, "fused_contact_at_proposal": observed["fused_contact"],
                          "normal_load_at_proposal_n": physical["normal_impulse_ns"] * 1e6 / PERIOD_US}
                plant = touchdowns[seq].get(leg)
                if dims is not None and foot is not None:
                    inset = dims["planning_inset_m"]
                    sample["reach_at_proposal_m"] = margin(foot, dims) - inset
                    if plant is not None:
                        plant_time = FIRST_CONTROL_US + (plant - 1) * PERIOD_US
                        sample["touchdown_ms"] = (plant_time - FIRST_CONTROL_US) / 1000
                        sample["travel_since_touchdown_m"] = sphere_drift(physics, plant, seq, leg)
                        old_foot = feet[leg].get(plant_time, {}).get("measured_foot_body_m")
                        if old_foot is not None:
                            touchdown_pose = poses[plant_time]
                            toe_offset = rotate_euler(old_foot, touchdown_pose["attitude_rpy_rad"])
                            anchor = tuple(a+b for a, b in zip(
                                touchdown_pose["measured_origin_world_m"], toe_offset, strict=True))
                            sample["reach_at_touchdown_m"] = margin(old_foot, dims) - inset
                            sample["reach_if_touchdown_fixed_m"] = anchor_margin(
                                anchor, pose["measured_origin_world_m"], pose["attitude_rpy_rad"], dims) - inset
                row["receiving_feet"].append(sample)
    return [{"wave_start_ms": wave_starts[bout], "first": first, "longest_support": best}
            for (bout, _), (first, best) in sorted(candidates.items())]


def summarize(rows):
    summary = {}
    for reference in ("resolved", "observed"):
        selected = [row for row in rows if row["reference"] == reference]
        if not selected:
            continue
        loaded = [row for row in selected if row["loaded"] and row["stance_kinematics_through_window"]]
        categories = Counter()
        negative_by_stage = Counter()
        persistent = []
        for row in loaded:
            m = row["margins_m"]
            for stage, value in m.items():
                negative_by_stage[stage] += value < -MARGIN_EPS_M
            if m["predicted_inset"] >= -MARGIN_EPS_M:
                continue
            if m["observed_pose_fixed_reference_inset"] >= -MARGIN_EPS_M:
                categories["restored_by_body_pose"] += 1
            elif m["observed_pose_inset"] >= -MARGIN_EPS_M:
                categories["restored_by_height_reference"] += 1
            elif m["observed_pose_physical_annulus"] >= -MARGIN_EPS_M:
                categories["within_physical_annulus_after_pose"] += 1
            elif m["moving_measured_foot_physical_annulus"] >= -MARGIN_EPS_M:
                categories["fixed_anchor_still_outside"] += 1
                persistent.append(row["physical_foot_displacement_m"])
            else:
                categories["observed_fk_outside_physical_annulus"] += 1
        summary[reference] = {
            "compared": len(selected),
            "loaded_with_stance_kinematics": len(loaded),
            "negative_among_loaded": dict(negative_by_stage),
            "predicted_inset_miss_decomposition": dict(categories),
            "fixed_anchor_still_outside_median_physical_displacement_m":
                median(persistent) if persistent else None,
        }
    return summary


def audit_motion_shadow(directory, poses, forecasts, feet, physics, *, save_rows):
    geometry = reach_geometry(forecasts)
    counts = Counter()
    predictions = defaultdict(Counter)
    rows = []
    with gzip.open(directory / "server.log.gz") as log:
        for sample in traces(log, "wave_motion_shadow"):
            counts["samples"] += 1
            sequence, time = sample["sample_id"], sample["time_us"]
            receivers = sample["receivers"]
            if receivers == [-1, -1, -1]:
                counts["no_loaded_triangle"] += 1
                continue
            if (len(set(receivers)) != 3 or any(leg not in range(6) for leg in receivers)
                    or sample["donor"] in receivers or time != FIRST_CONTROL_US + (sequence - 1) * PERIOD_US):
                raise ValueError(f"Invalid upstream WAVE preview at {time}")
            required_s = sample["minimum_support_s"]
            measured_fits = sample["measured_horizon_s"] + 1e-8 >= required_s
            settling_fits = sample["settling_horizon_s"] + 1e-8 >= required_s
            half_fits = sample["half_planar_horizon_s"] + 1e-8 >= required_s
            if half_fits and not settling_fits:
                counts["half_planar_only_geometric_fit"] += 1
                if sample["scheduled_support_s"] + 1e-8 < required_s:
                    counts["half_planar_fit_needs_schedule_change"] += 1
            nominal_s = sample["nominal_support_s"]
            half_nominal_fit = (not measured_fits and
                                sample["settling_horizon_s"] + 1e-8 < nominal_s <=
                                sample["half_planar_horizon_s"] + 1e-8)
            if half_nominal_fit:
                counts["half_planar_nominal_fit"] += 1
                if sample["scheduled_support_s"] + 1e-8 < nominal_s:
                    counts["half_planar_nominal_fit_needs_schedule_change"] += 1
            initial = poses.get(time)
            anchors = {}
            for leg in receivers:
                foot = feet[leg].get(time, {}).get("measured_foot_body_m")
                if initial is not None and foot is not None and leg in geometry:
                    offset = rotate_euler(foot, initial["attitude_rpy_rad"])
                    anchors[leg] = tuple(a + b for a, b in zip(initial["measured_origin_world_m"], offset, strict=True))
            if len(anchors) != 3:
                counts["missing_start_pose_or_geometry"] += 1
                continue

            # Replay the observed body pose over the minimum actuator window
            # with the original anchors held fixed. Score load independently.
            reach_failure = load_failure = None
            complete = False
            ticks = math.ceil(required_s * 1e6 / PERIOD_US)
            for tick in range(ticks + 1):
                step = sequence + tick
                pose = poses.get(time + tick * PERIOD_US)
                frame = physics.get(step)
                contacts = [feet[leg].get(time + tick * PERIOD_US) for leg in receivers]
                if (pose is None or frame is None or frame["solver_status"] not in (0, 1)
                        or any(row is None for row in contacts)):
                    break
                if reach_failure is None and any(
                        anchor_margin(anchors[leg], pose["measured_origin_world_m"], pose["attitude_rpy_rad"],
                                      geometry[leg]) < geometry[leg]["planning_inset_m"] - MARGIN_EPS_M
                        for leg in receivers):
                    reach_failure = tick * PERIOD_US / 1e6
                if load_failure is None and any(
                        frame["legs"][leg]["normal_impulse_ns"] * 1e6 / PERIOD_US <= LOAD_THRESHOLD_N
                        or not row["fused_contact"] for leg, row in zip(receivers, contacts, strict=True)):
                    load_failure = tick * PERIOD_US / 1e6
            else:
                complete = True
                counts["complete_load_windows"] += 1
                counts["loaded_through_minimum"] += load_failure is None
            reach_observed = reach_failure is None if complete or reach_failure is not None else None
            if reach_observed is not None:
                counts["scored_geometric_windows"] += 1
                for name, fits in (("measured_twist", measured_fits), ("settling_to_request", settling_fits)):
                    outcome = ("agrees" if fits == reach_observed else
                               "optimistic" if fits else "conservative")
                    predictions[name][outcome] += 1
            if save_rows:
                rows.append(sample | {"observed_fixed_anchor_fits": reach_observed,
                                      "first_fixed_anchor_failure_s": reach_failure,
                                      "first_observed_load_loss_s": load_failure,
                                      "half_planar_nominal_fit": half_nominal_fit})
    summary = {"counts": dict(counts), "forecast_vs_observed_fixed_anchor": predictions}
    if save_rows:
        summary["rows"] = rows
    return summary


def analyze(directory, *, save_rows):
    result, poses, forecasts, feet, physics = read_case(directory)
    booked = (audit_booked_support(result, poses, forecasts, feet, physics,
                                  fit_checks=read_exchange_fit_checks(directory, "release"))
              if result.get("wave_exchange_bookings") else [])
    proposals = audit_proposal_reach(directory, poses, forecasts, feet, physics)
    shadow = (audit_motion_shadow(directory, poses, forecasts, feet, physics, save_rows=save_rows)
              if result.get("settings", {}).get("HEXAPOD_NATIVE_WAVE_MOTION_SHADOW") == "1" else None)
    following_paths = (audit_following_paths(directory, result, poses, forecasts, feet, physics)
                       if result.get("settings", {}).get("HEXAPOD_NATIVE_WAVE_SCHEDULED_FOLLOWING") == "1" else [])
    if booked and "swings" not in result:
        return {
            "case": result["case"],
            "physics_sha256": result["physics_sha256"],
            "qualification_failures": result["failures"],
            "booked_support_at_release_check": booked,
            "receiving_reach_proposals": proposals,
            "wave_motion_shadow": shadow,
            **({"following_support_paths": following_paths} if following_paths else {}),
        }
    # Select only the next announced exchange. Validating every reported stance
    # horizon catches errors in frames, geometry and the reconstructed pose.
    forecasts = [row for row in forecasts if row["event"] == 1]
    candidates = defaultdict(list)
    horizon_matches = 0
    worst_margin_error = 0.0
    predicted = []
    for forecast in forecasts:
        lead = forecast["lead_s"]
        pose = poses[forecast["time_us"]]
        for foot in forecast["feet"]:
            if "observed_stance_world_m" not in foot:
                continue
            observed = foot["observed_stance_world_m"]
            error = abs(predicted_margin(observed, pose, lead, foot) - foot["reach_margin_m"])
            worst_margin_error = max(worst_margin_error, error)
            for ref in ("resolved", "observed"):
                anchor = foot[f"{ref}_stance_world_m"]
                horizon = inset_horizon(lambda s: predicted_margin(anchor, pose, s, foot),
                                        lead, foot["planning_inset_m"])
                if not math.isclose(horizon, foot[f"{ref}_stance_inset_horizon_s"], abs_tol=2e-7):
                    raise ValueError(f"Stance horizon reconstruction failed at {forecast['time_us']}: {ref}")
                horizon_matches += 1
        if not MIN_LEAD_US <= lead * 1e6 <= MAX_LEAD_US:
            continue
        candidates[forecast["outgoing"]].append(forecast)
        nearest = forecast["time_us"] + round(lead * 1e6 / PERIOD_US) * PERIOD_US
        if nearest in poses:
            predicted.extend(compare_exchange(forecast, nearest, poses, feet, physics, through_path=False))
    if not horizon_matches or worst_margin_error > 2e-7:
        raise ValueError(f"Forecast frame mismatch or no stance forecasts: {worst_margin_error:g} m")

    observed = []
    timing = []
    release_totals = Counter()
    for swing in result["swings"]:
        release = swing["first_swing_command"]
        if release is None:
            continue
        time = FIRST_CONTROL_US + round(1000 * (swing["start_ms"] + release["elapsed_ms"]))
        if time not in poses:
            continue
        release_totals["wave_releases"] += 1
        matches = [forecast for forecast in candidates[swing["leg"]]
                   if MIN_LEAD_US <= time - forecast["time_us"] <= MAX_LEAD_US and
                   abs(time - forecast["time_us"] - 1e6*forecast["lead_s"]) <= MAX_RELEASE_ERROR_US]
        if not matches:
            continue
        latest = max(matches, key=lambda row: row["time_us"])
        rows = list(compare_exchange(latest, time, poses, feet, physics, through_path=True))
        if rows:
            release_totals["matched_releases"] += 1
            observed.extend(rows)
            timing.append(time - latest["time_us"] - 1e6*latest["lead_s"])
    if not timing:
        raise ValueError("No observed releases matched")
    for group, rows in (("scheduled_time", predicted), ("observed_release", observed)):
        if not rows:
            raise ValueError(f"No rows in {group}")
    output = {
        "case": result["case"],
        "physics_sha256": result["physics_sha256"],
        "reconstructed_horizons": horizon_matches,
        "worst_reconstructed_margin_error_m": worst_margin_error,
        "release_counts": dict(release_totals),
        "release_timing_error_ms": {"median": median(timing)/1000, "max_abs": max(map(abs, timing))/1000},
        "scheduled_endpoint": summarize(predicted),
        "observed_release_path": summarize(observed),
    }
    if booked:
        output["booked_support_at_release_check"] = booked
    if any(miss["first_swing_command"] is None for miss in result.get("clearance_misses", [])):
        output["planted_swing_misses"] = audit_planted_swing_misses(
            result, poses, reach_geometry(forecasts), feet,
            read_exchange_fit_checks(directory, "prepare"))
    skipped_motion = audit_skipped_departure_motion(result, physics)
    if skipped_motion:
        output["ordinary_motion_during_skipped_departures"] = skipped_motion
    if proposals:
        output["receiving_reach_proposals"] = proposals
    if shadow is not None:
        output["wave_motion_shadow"] = shadow
    if following_paths:
        output["following_support_paths"] = following_paths
    if save_rows:
        output["observed_release_rows"] = observed
    return output


def audit_tripod_receiver(exchange, start, stop, feet, physics, holds, failed_slots):
    """Capture the support at selection and the actual wait before receiver motion."""
    receiver = exchange["receiver_leg"]
    selected_ms = exchange["receiver_selected_ms"]
    evidence = {
        "anchor_leg": exchange["anchor_leg"],
        "receiver_leg": receiver,
        "receiver_selected_ms": selected_ms,
        "support_holds": [row for row in holds if start <= row["sample_id"] < stop],
        "failed_slot_checks": [row for row in failed_slots if start <= row["sample_id"] < stop],
        "confirmed_returns": exchange["confirmed"],
    }
    if selected_ms is None:
        return evidence
    selected = round(selected_ms * 1000 / PERIOD_US) + 1
    if not start <= selected < stop or receiver not in range(6):
        raise ValueError(f"Invalid TRIPOD receiver selection at {selected_ms:g} ms")
    if selected not in physics or any((selected, leg) not in feet for leg in range(6)):
        raise ValueError(f"Incomplete TRIPOD receiver selection at {selected_ms:g} ms")

    def elapsed_ms(sample):
        return (sample - selected) * PERIOD_US / 1000

    def first_observation(predicate):
        for sample in range(selected, stop):
            row = feet.get((sample, receiver))
            if row is None or row["planned_stance"]:
                break
            if predicate(row):
                return elapsed_ms(sample)
        return None

    initial = feet[selected, receiver]
    initial_feet = []
    for leg, physical in enumerate(physics[selected]["legs"]):
        row = feet[selected, leg]
        phase = row["phase"]
        duty = row["duty"]
        # Keep this estimate separate from the actual hold marker. The
        # blended schedule can change rate between here and the departure.
        departure_ms = ((duty - phase) / (1 - duty) * row["nominal_swing_duration_s"] * 1000
                        if row["planned_stance"] and 0 < duty < 1 else None)
        initial_feet.append({
            "leg": leg,
            "measured_foot_body_m": row["measured_foot_body_m"],
            "phase": phase,
            "planned_stance": row["planned_stance"],
            "stance_kinematics": row["stance_kinematics"],
            "fused_contact": row["fused_contact"],
            "manifold_contact": physical["manifold_contact"],
            "normal_load_n": physical["normal_impulse_ns"] * 1e6 / PERIOD_US,
            "nominal_time_to_departure_ms": departure_ms,
        })
    authorization_ms = first_observation(lambda row: row["liftoff_safe"])
    command_ms = first_observation(lambda row: not row["stance_kinematics"])
    receiver_clearance_ms = None
    if command_ms is not None:
        commanded_sample = selected + round(command_ms * 1000 / PERIOD_US)
        clear_ticks = 0
        for sample in range(commanded_sample + 1, stop):
            row = feet.get((sample, receiver))
            frame = physics.get(sample)
            if row is None or frame is None or row["planned_stance"] or frame["solver_status"] not in (0, 1):
                break
            physical = frame["legs"][receiver]
            if not physical["manifold_contact"] and physical["plane_clearance_m"] >= OWNED_FLIGHT_CLEARANCE_M:
                clear_ticks += 1
                if clear_ticks >= 2:
                    receiver_clearance_ms = elapsed_ms(sample)
                    break
            else:
                clear_ticks = 0

    first_support_departures = []
    for foot in initial_feet:
        if not foot["planned_stance"]:
            continue
        leg = foot["leg"]
        first_hold = next((row["sample_id"] for row in evidence["support_holds"]
                           if row["leg"] == leg and row["sample_id"] >= selected), None)
        for sample in range(selected + 1, stop):
            row = feet.get((sample, leg))
            if row is None:
                break
            held_at_departure = sample == first_hold
            if held_at_departure or not row["planned_stance"]:
                first_support_departures.append({
                    "leg": leg,
                    "elapsed_ms": elapsed_ms(sample),
                    "held_at_departure": held_at_departure,
                    "stance_kinematics_at_departure": row["stance_kinematics"],
                    "liftoff_safe_at_departure": row["liftoff_safe"],
                })
                break
    first_support_departures.sort(key=lambda departure: (departure["elapsed_ms"], departure["leg"]))

    contact_changes = None
    if authorization_ms is not None:
        authorized_sample = selected + round(authorization_ms * 1000 / PERIOD_US)
        if all((authorized_sample, leg) in feet for leg in range(6)):
            contact_changes = [
                {"leg": leg, "contact_at_selection": feet[selected, leg]["fused_contact"],
                 "contact_at_authorization": feet[authorized_sample, leg]["fused_contact"]}
                for leg in range(6)
                if feet[selected, leg]["fused_contact"] != feet[authorized_sample, leg]["fused_contact"]
            ]
    evidence.update({
        "initial_liftoff_safe": initial["liftoff_safe"],
        "initial_liftoff_clearance_m": initial["liftoff_clearance_m"],
        "body_velocity_sim_mps": physics[selected]["chassis_velocity_sim_mps"],
        "measured_height_m": initial.get("measured_height_m"),
        "measured_pitch_rad": initial.get("measured_pitch_rad"),
        "measured_yaw_rad": initial.get("measured_yaw_rad"),
        "time_to_first_authorization_ms": authorization_ms,
        "fused_contact_changes_at_authorization": contact_changes,
        "time_to_first_swing_command_ms": command_ms,
        "receiver_clearance_confirmed_ms": receiver_clearance_ms,
        "first_support_departures": first_support_departures,
        "feet_at_selection": initial_feet,
    })
    return evidence


def audit_tripod_departure_loads(swings, start, stop, feet, physics):
    """Compare measured support, unloading and flight after each swing command."""
    departures = []
    for swing in swings:
        command = swing["first_swing_command"]
        if command is None:
            continue
        at_ms = swing["start_ms"] + command["elapsed_ms"]
        first = round(at_ms * 1000 / PERIOD_US) + 1
        leg = swing["leg"]
        if not (start <= first < stop and first in physics and (first, leg) in feet):
            continue
        last = min(stop - 1, round(swing["end_ms"] * 1000 / PERIOD_US))
        paired = []
        for sample in range(first, last + 1):
            if (sample not in physics or physics[sample]["solver_status"] not in (0, 1)
                    or any((sample, foot) not in feet for foot in range(6))):
                break
            frame = physics[sample]["legs"]
            loads = [foot["normal_impulse_ns"] * 1e6 / PERIOD_US for foot in frame]
            contacts = [foot["manifold_contact"] for foot in frame]
            supporters = [foot for foot in range(6) if foot != leg and contacts[foot] and
                          loads[foot] > LOAD_THRESHOLD_N and feet[sample, foot]["stance_kinematics"]]
            paired.append((sample, loads, contacts, supporters, frame[leg]["plane_clearance_m"]))
        if not paired:
            continue

        def first_confirmed(predicate):
            for a, b in zip(paired, paired[1:]):
                if predicate(a, b):
                    return (b[0] - first) * PERIOD_US / 1000
            return None

        def same_three_loaded_stance_feet(a, b):
            return len(set(a[3]).intersection(b[3])) >= 3

        def donor_unloaded(a, b):
            return max(a[1][leg], b[1][leg]) <= LOAD_THRESHOLD_N

        # The next trace reports what was issued for this sample's planned target.
        tracking = []
        for prev, now in zip(paired, paired[1:]):
            issued = feet[now[0], leg]["previous_issued_foot_body_m"]
            if issued is not None:
                tracking.append(math.dist(feet[prev[0], leg]["emitted_body_m"], issued))

        def time_to_scheduled_release(foot):
            trace = feet[first, foot]
            duty = trace["duty"]
            phase = trace["phase"]
            if trace["planned_stance"] and 0.0 < duty < 1.0 and 0.0 <= phase < duty:
                return 1000.0 * (duty - phase) * trace["nominal_swing_duration_s"] / (1.0 - duty)
            return None

        departures.append({
            "leg": leg,
            "first_command_ms": at_ms,
            "safe_to_lift": command["safe_to_lift"],
            "samples": len(paired),
            "initial_leg_loads_n": paired[0][1],
            "initial_loaded_stance_legs": paired[0][3],
            "initial_support_ms_to_scheduled_release": {
                foot: time_to_scheduled_release(foot) for foot in paired[0][3]
            },
            "first_three_loaded_stance_legs_ms": first_confirmed(same_three_loaded_stance_feet),
            "first_donor_unload_ms": first_confirmed(donor_unloaded),
            "first_loaded_transfer_ms": first_confirmed(
                lambda a, b: same_three_loaded_stance_feet(a, b) and donor_unloaded(a, b)),
            "first_confirmed_clearance_ms": first_confirmed(
                lambda a, b: not a[2][leg] and not b[2][leg] and
                min(a[4], b[4]) >= OWNED_FLIGHT_CLEARANCE_M),
            "peak_planned_to_issued_foot_error_m": max(tracking, default=None),
            "scored_middle_clearance_m": swing["peak_middle_m"],
        })
    return departures


def audit_synchronized_tripod_departures(swings, windows, physics):
    """Score support and physical clearance for feet commanded on the same tick."""
    starts = {}
    for swing in swings:
        command = swing["first_swing_command"]
        if command is None:
            continue
        at_ms = swing["start_ms"] + command["elapsed_ms"]
        sample = round(at_ms * 1000 / PERIOD_US) + 1
        if any(start <= sample < stop for start, stop in windows):
            starts.setdefault(sample, []).append(swing)

    def first_pair(rows, test):
        for a, b in zip(rows, rows[1:]):
            if test(a) and test(b):
                return b[0] * PERIOD_US / 1000
        return None

    reports = []
    for first, cohort in sorted(starts.items()):
        outgoing = {swing["leg"] for swing in cohort}
        if len(cohort) != 3 or len(outgoing) != 3:
            continue
        receiving = sorted(set(range(6)) - outgoing)
        stop = min(round(swing["end_ms"] * 1000 / PERIOD_US) + 1 for swing in cohort)
        samples = []
        for seq in range(first, stop):
            frame = physics.get(seq)
            if frame is None or frame["solver_status"] not in (0, 1):
                break
            feet = frame["legs"]
            loads = [foot["normal_impulse_ns"] * 1e6 / PERIOD_US for foot in feet]
            supported = all(feet[leg]["manifold_contact"] and loads[leg] > LOAD_THRESHOLD_N
                            for leg in receiving)
            donor_unloaded = all(0.0 <= loads[leg] <= LOAD_THRESHOLD_N for leg in outgoing)
            clear = all(not feet[leg]["manifold_contact"] and
                        feet[leg]["plane_clearance_m"] >= OWNED_FLIGHT_CLEARANCE_M for leg in outgoing)
            total = sum(loads)
            load_share = sum(loads[leg] for leg in receiving) / total if total > 0 else None
            samples.append((seq - first, loads, supported, donor_unloaded, clear, load_share))
        if not samples:
            continue
        reports.append({
            "first_command_ms": (first - 1) * PERIOD_US / 1000,
            "outgoing": sorted(outgoing),
            "receiving": receiving,
            "initial_leg_loads_n": samples[0][1],
            "initial_receiving_load_share": samples[0][5],
            "minimum_receiving_load_share": min((s[5] for s in samples if s[5] is not None), default=None),
            "confirmed_receiver_loss_ms": first_pair(samples, lambda s: not s[2]),
            "confirmed_load_transfer_ms": first_pair(samples, lambda s: s[2] and s[3]),
            "confirmed_shared_flight_ms": first_pair(samples, lambda s: s[4]),
            "receiving_load_loss_samples": sum(not s[2] for s in samples),
            "samples": len(samples),
        })
    return reports


def audit_tripod_returns(directory):
    with (directory / "scenario.toml").open("rb") as scenario:
        events = tomllib.load(scenario)["events"]
    bouts = [((new["at_ms"] * 1000) // PERIOD_US + 1,
              (following["at_ms"] * 1000) // PERIOD_US + 1)
               for old, new, following in zip(events, events[1:], events[2:])
               if old["mode"] == new["mode"] == "WALK" and old["gait"] == "WAVE" and new["gait"] == "TRIPOD"]
    if not bouts:
        raise ValueError("No WAVE-to-TRIPOD returns in the scenario")
    # Keep the existing reception audit within its 1.9 s window.
    windows = [(start, min(stop, start + 1_900_000 // PERIOD_US)) for start, stop in bouts]
    score_path = directory / "result.json"
    replay_result = json.loads(score_path.read_text()) if score_path.is_file() else {}
    exchanges = {row["at_ms"]: row for row in replay_result.get("extended_returns", [])}
    holds, failed_slots = [], []
    marker = re.compile(
        rb"\[tripod-exchange\] (hold|no_slot)_us=(\d+) leg=(\d+)"
        rb"(?: required_ms=([-\d.]+) limit_ms=([\d.]+))?")
    with gzip.open(directory / "sim.log.gz") as log:
        physics = unique_index(traces(log, "foot_physics_trace"), "sequence_id")
    with gzip.open(directory / "server.log.gz") as log:
        feet = unique_index(
            (row | {"sample_leg": (row["sample_id"], row["leg"])}
             for row in traces(log, "foothold_reach_trace")
             if any(start - 1 <= row["sample_id"] < stop for start, stop in windows)),
            "sample_leg")
        if exchanges:
            log.seek(0)
            for line in log:
                if (match := marker.search(line)) is None:
                    continue
                kind, stamp, leg_index, required, limit = match.groups()
                time_us, leg = int(stamp), int(leg_index)
                ticks, remainder = divmod(time_us - FIRST_CONTROL_US, PERIOD_US)
                if remainder or ticks < 0 or leg not in range(6):
                    raise ValueError("Invalid TRIPOD hold or slot check")
                event = {"sample_id": ticks + 1, "at_ms": ticks * PERIOD_US / 1000, "leg": leg}
                if kind == b"hold":
                    holds.append(event)
                else:
                    if required is None or limit is None:
                        raise ValueError("TRIPOD slot rejection missing its budget")
                    required_ms = float(required)
                    failed_slots.append(event | {"required_ms": required_ms if required_ms >= 0 else None,
                                                 "limit_ms": float(limit)})

    def planar_velocity(sample):
        velocity = physics[sample]["chassis_velocity_sim_mps"]
        return velocity[0], velocity[2]

    scores = []
    for start, stop in windows:
        return_at_ms = (start - 1) * PERIOD_US / 1000
        physics_samples = [i for i in range(start, stop) if i in physics]
        samples = [i for i in physics_samples if (i, 0) in feet]
        if not samples:
            if return_at_ms in exchanges:
                scores.append({"return_at_ms": return_at_ms, "walk_samples": 0,
                               "receiver_reception": audit_tripod_receiver(
                                   exchanges[return_at_ms], start, stop, feet, physics, holds, failed_slots)})
            continue
        peak = max(samples, key=lambda i: math.hypot(*planar_velocity(i)))
        early = max(start, peak - 100_000 // PERIOD_US)
        impulse_samples = range(early + 1, peak + 1)
        end_v = planar_velocity(peak)
        gain = subtract(end_v, planar_velocity(early))
        gain_norm = math.hypot(*gain)
        direction = [v / gain_norm for v in gain] if gain_norm > 0 else (0.0, 0.0)
        legs = []
        for leg in range(6):
            before, after = feet.get((start - 1, leg)), feet.get((start, leg))
            result = {
                "leg": leg,
                "friction_along_velocity_gain_ns": math.fsum(
                    math.fsum(a * b for a, b in zip(direction, physics[i]["legs"][leg]["friction_impulse_sim_xz_ns"],
                                                    strict=True)) for i in impulse_samples),
            }
            if before and after:
                result["boundary_target_jump_m"] = math.dist(before["emitted_body_m"], after["emitted_body_m"])
            if len(impulse_samples):
                result["contact_fraction"] = sum(
                    physics[i]["legs"][leg]["manifold_contact"] for i in impulse_samples) / len(impulse_samples)
            legs.append(result)
        scores.append({
            "return_at_ms": return_at_ms,
            "walk_samples": len(samples),
            "peak_at_ms": (peak - 1) * PERIOD_US / 1000,
            "peak_speed_mps": math.hypot(*end_v),
            "physics_peak_speed_mps": max(math.hypot(*planar_velocity(i)) for i in physics_samples),
            "impulse_window_ms": (peak - early) * PERIOD_US / 1000,
            "speed_gain_mps": math.hypot(*end_v) - math.hypot(*planar_velocity(early)),
            "shaped_speed_at_peak_mps": math.hypot(feet[peak, 0]["shaped_vx_mps"],
                                                  feet[peak, 0]["shaped_vy_mps"]),
            "planning_speed_at_peak_mps": math.hypot(feet[peak, 0]["kinematic_body_demand_x_mps"],
                                                    feet[peak, 0]["kinematic_body_demand_y_mps"]),
            "feet": legs,
            "departure_loads": audit_tripod_departure_loads(
                replay_result.get("swings", []), start, stop, feet, physics),
        })
        if return_at_ms in exchanges:
            scores[-1]["receiver_reception"] = audit_tripod_receiver(
                exchanges[return_at_ms], start, stop, feet, physics, holds, failed_slots)
    synchronized = audit_synchronized_tripod_departures(replay_result.get("swings", []), bouts, physics)
    return {"case": directory.name, "return_window_limit_ms": 1900, "tripod_returns": scores,
            "synchronized_departures": synchronized}


def audit_wave_entries(directory):
    with (directory / "scenario.toml").open("rb") as scenario:
        events = tomllib.load(scenario)["events"]
    result, poses, _, feet, physics = read_case(directory)
    window_ms = 300
    scores = []
    for previous, event in zip(events, events[1:]):
        if (previous["mode"], previous["gait"], event["mode"], event["gait"]) != (
                "WALK", "TRIPOD", "WALK", "WAVE"):
            continue
        start = FIRST_CONTROL_US + event["at_ms"] * 1000
        times = list(range(start, start + window_ms * 1000 + 1, PERIOD_US))
        frames = {}
        for time in times:
            pose = poses.get(time)
            frame = physics.get(pose["sample_id"]) if pose else None
            if (frame is None or frame["solver_status"] not in (0, 1) or
                    any(feet[leg].get(time, {}).get("sample_id") != frame["sequence_id"] for leg in range(6))):
                raise ValueError(f"Incomplete WAVE entry window at {time} us")
            frames[time] = frame
        speeds = {time: math.hypot(frame["chassis_velocity_sim_mps"][0],
                                   frame["chassis_velocity_sim_mps"][2]) for time, frame in frames.items()}
        peak = max(times, key=speeds.__getitem__)
        gain = subtract(frames[peak]["chassis_velocity_sim_mps"], frames[start]["chassis_velocity_sim_mps"])
        gain_norm = math.hypot(gain[0], gain[2])
        legs = []
        for leg in range(6):
            foot = feet[leg]
            loaded = [time for time in times if foot[time]["fused_contact"] and
                      frames[time]["legs"][leg]["normal_impulse_ns"] * 1e6 / PERIOD_US > LOAD_THRESHOLD_N]
            stance_error = [math.dist(foot[time]["previous_issued_foot_body_m"][:2],
                                      foot[time]["measured_foot_body_m"][:2])
                            for time in loaded if foot[time]["stance_kinematics"]
                            and foot[time]["previous_issued_foot_body_m"] is not None
                            and foot[time]["measured_foot_body_m"] is not None]
            impulse_xz = [frames[time]["legs"][leg]["friction_impulse_sim_xz_ns"]
                          for time in times if start < time <= peak]
            legs.append({
                "leg": leg,
                "stance_kinematics_at_request": foot[start]["stance_kinematics"],
                "first_loaded_ms": (loaded[0] - start) / 1000 if loaded else None,
                "peak_loaded_stance_issued_xy_error_m": max(stance_error, default=None),
                "friction_along_velocity_change_ns": math.fsum(
                    (fx * gain[0] + fz * gain[2]) / gain_norm for fx, fz in impulse_xz) if gain_norm else None,
            })
        scores.append({
            "request_at_ms": event["at_ms"],
            "peak_after_request_ms": (peak - start) / 1000,
            "initial_planar_speed_mps": speeds[start],
            "peak_planar_speed_mps": speeds[peak],
            "peak_shaped_planar_mps": max(math.hypot(feet[0][time]["shaped_vx_mps"],
                                                    feet[0][time]["shaped_vy_mps"]) for time in times),
            "peak_kinematic_demand_mps": max(math.hypot(feet[0][time]["kinematic_body_demand_x_mps"],
                                                      feet[0][time]["kinematic_body_demand_y_mps"]) for time in times),
            "feet": legs,
        })
    if not scores:
        raise ValueError("No TRIPOD-to-WAVE entries in the scenario")
    return {"case": result["case"], "physics_sha256": result["physics_sha256"],
            "entry_window_ms": window_ms, "wave_entries": scores}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case_dirs", metavar="CASE_DIR", type=Path, nargs="+",
                        help="Case directories retained by qualify_gait_handoffs.py --keep-traces.")
    parser.add_argument("--rows", action="store_true", help="Include individual observed-release comparisons.")
    audits = parser.add_mutually_exclusive_group()
    audits.add_argument("--tripod-returns", action="store_true",
                        help="Compare TRIPOD return speed and ground impulse using the full foothold trace.")
    audits.add_argument("--wave-entries", action="store_true",
                        help="Compare speed, load acquisition and stance tracking during TRIPOD-to-WAVE entry.")
    args = parser.parse_args()
    if args.tripod_returns:
        audit = audit_tripod_returns
    elif args.wave_entries:
        audit = audit_wave_entries
    else:
        def audit(path):
            return analyze(path, save_rows=args.rows)
    try:
        output = {
            "schema_version": 1,
            "comparison": {
                "control_period_us": PERIOD_US,
                "minimum_forecast_lead_us": MIN_LEAD_US,
                "maximum_forecast_lead_us": MAX_LEAD_US,
                "maximum_release_timing_error_us": MAX_RELEASE_ERROR_US,
                "normal_load_threshold_n": LOAD_THRESHOLD_N,
            },
            "cases": [audit(path) for path in args.case_dirs],
        }
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f"Wave reach audit failed: {exc}\n")
    print(json.dumps(output, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()
