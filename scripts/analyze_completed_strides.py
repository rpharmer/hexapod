#!/usr/bin/env python3
"""Build a completed-stride table from walk_capacity_trace JSON lines on stdin.

Observation-only. Default boundary is planned_stance (scheduled liftoff →
scheduled touchdown). `--boundary actual_contact` instead pairs debounced
raw-contact (or fused-load) liftoff → touchdown runs so short contact chatter
does not invent extra strides. Emits commanded vs useful stroke, lateral waste,
unload/hold/settle times, slip tracking, workspace hits, and peak joint rate.

When the same stream also carries opt-in `proximal_servo_capacity` records
inside a `walk_capacity_window`, each stride is joined to that leg's torque /
rate envelope samples by integrated window time (matching walk_capacity_trace
`time_s`). The join reports per-stride torque utilization and a torque-based
limiting joint without changing defaults.

Does not enable flags or change defaults. Pair with:
  HEXAPOD_WALK_CAPACITY_TRACE=1 HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1 \\
    HEXAPOD_WALK_TEST_CHILD_STDIO=1 \\
    ...test_physics_sim_walk_distance... 2>trace.jsonl
  python3 scripts/analyze_completed_strides.py < trace.jsonl
  python3 scripts/analyze_completed_strides.py --boundary actual_contact < trace.jsonl
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from collections import defaultdict
from typing import Any

LEG_NAMES = ("R3", "L3", "R2", "L2", "R1", "L1")
JOINT_NAMES = ("coxa", "femur", "tibia")

BOUNDARY_PLANNED = "planned"
BOUNDARY_ACTUAL_CONTACT = "actual_contact"
CONTACT_RAW = "raw_contact"
CONTACT_FUSED = "fused_load"
DEFAULT_MIN_AIRBORNE_SAMPLES = 3
DEFAULT_MIN_CONTACT_SAMPLES = 2


def mean(values: list[float]) -> float | None:
    return statistics.fmean(values) if values else None


def hypot2(dx: float, dy: float) -> float:
    return math.hypot(dx, dy)


def project(dx: float, dy: float, ux: float, uy: float) -> tuple[float, float]:
    along = dx * ux + dy * uy
    lat = -dx * uy + dy * ux
    return along, lat


def parse_stream(lines) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """Parse walk_capacity_trace rows and time-stamped servo-capacity samples."""
    walk_rows: list[dict[str, Any]] = []
    servo_samples: list[dict[str, Any]] = []
    active_case: str | None = None
    window_time_s = 0.0
    last_dt_s: float | None = None
    for raw in lines:
        line = raw.strip()
        if not line.startswith("{"):
            continue
        try:
            record = json.loads(line)
        except json.JSONDecodeError:
            continue
        kind = record.get("kind")
        if kind == "walk_capacity_window":
            phase = record.get("phase")
            if phase == "begin":
                active_case = record.get("case")
                window_time_s = 0.0
                last_dt_s = None
            elif phase == "end":
                active_case = None
            continue
        if kind == "walk_capacity_trace":
            if record.get("schema_version") != 1:
                raise SystemExit("unsupported walk_capacity_trace schema")
            if record.get("leg") not in range(6):
                continue
            walk_rows.append(record)
            continue
        if kind == "proximal_servo_capacity_skip":
            # Skips omit dt_s in the emitter; reuse the last healthy dt so the
            # integrated window clock stays aligned with walk_capacity_trace time.
            if active_case is None:
                continue
            dt = record.get("dt_s")
            dt = float(dt) if dt is not None else (last_dt_s or 0.0)
            if dt > 0.0 and math.isfinite(dt):
                window_time_s += dt
            continue
        if kind != "proximal_servo_capacity":
            continue
        if active_case is None:
            continue
        if record.get("schema_version") != 1:
            raise SystemExit("unsupported proximal_servo_capacity schema")
        joints = record.get("joints")
        if not isinstance(joints, list) or len(joints) != 18:
            raise SystemExit("servo-capacity trace must contain 18 joints")
        if sorted(int(j["wire"]) for j in joints) != list(range(18)):
            raise SystemExit("servo-capacity trace must contain each wire once")
        dt = float(record["dt_s"])
        if not (math.isfinite(dt) and dt > 0.0):
            raise SystemExit("invalid servo-capacity dt_s")
        last_dt_s = dt
        stall = float(record["stall_torque_nm"])
        sample_time = window_time_s
        window_time_s += dt
        for joint in joints:
            requested = float(joint["requested_torque_nm"])
            available = float(joint["available_torque_nm"])
            applied = float(joint["applied_torque_nm"])
            rate = float(joint["rate_radps"])
            if not all(math.isfinite(v) for v in (requested, available, applied, rate)):
                raise SystemExit("non-finite servo-capacity value")
            utilization = (
                abs(requested) / available if available > 1e-9 else None
            )
            servo_samples.append(
                {
                    "case": active_case,
                    "time_s": sample_time,
                    "dt_s": dt,
                    "step": record.get("step"),
                    "leg": int(joint["leg"]),
                    "joint": int(joint["joint"]),
                    "wire": int(joint["wire"]),
                    "load_bearing": bool(joint["load_bearing"]),
                    "saturated": bool(joint["saturated"]),
                    "requested_torque_nm": requested,
                    "available_torque_nm": available,
                    "applied_torque_nm": applied,
                    "rate_radps": rate,
                    "stall_torque_nm": stall,
                    "requested_over_available": utilization,
                    "applied_over_stall": (
                        abs(applied) / stall if stall > 1e-9 else None
                    ),
                }
            )
    return walk_rows, servo_samples


def parse_records(lines) -> list[dict[str, Any]]:
    """Backward-compatible walk-only parse used by older callers/tests."""
    walk_rows, _ = parse_stream(lines)
    return walk_rows


def _contact_value(row: dict[str, Any], signal: str) -> bool:
    if signal == CONTACT_FUSED:
        return bool(row.get("fused_load"))
    return bool(row.get("raw_contact"))


def _run_length_encode(records: list[dict[str, Any]], signal: str) -> list[tuple[bool, int, int]]:
    """Return [(value, start_idx, end_idx_inclusive), ...] for a contact signal."""
    runs: list[tuple[bool, int, int]] = []
    n = len(records)
    i = 0
    while i < n:
        value = _contact_value(records[i], signal)
        j = i + 1
        while j < n and _contact_value(records[j], signal) == value:
            j += 1
        runs.append((value, i, j - 1))
        i = j
    return runs


def segment_strides_planned(records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Completed strides from planned_stance liftoff → next planned stance."""
    if not records:
        return []
    strides: list[dict[str, Any]] = []
    i = 0
    n = len(records)
    while i < n:
        while i < n and not records[i]["planned_stance"]:
            i += 1
        if i >= n:
            break
        stance_start = i
        while i < n and records[i]["planned_stance"]:
            i += 1
        stance_end = i - 1
        if stance_end < stance_start:
            break
        swing_start = i
        while i < n and not records[i]["planned_stance"]:
            i += 1
        if i >= n:
            break
        swing_end = i - 1
        touchdown = i
        strides.append(
            {
                "boundary": BOUNDARY_PLANNED,
                "contact_signal": None,
                "stance": records[stance_start : stance_end + 1],
                "swing": records[swing_start : swing_end + 1],
                "touchdown": records[touchdown],
                "follow_on": records[touchdown + 1 : touchdown + 8],
            }
        )
    return strides


def segment_strides_actual_contact(
    records: list[dict[str, Any]],
    *,
    contact_signal: str = CONTACT_RAW,
    min_airborne_samples: int = DEFAULT_MIN_AIRBORNE_SAMPLES,
    min_contact_samples: int = DEFAULT_MIN_CONTACT_SAMPLES,
) -> list[dict[str, Any]]:
    """Completed strides from debounced contact liftoff → confirmed touchdown.

    Short opposite-phase runs below the thresholds are treated as chatter:
    brief airborne blips stay inside stance; brief contact blips do not confirm
    touchdown. Observation-only; does not change controller behavior.
    """
    if not records:
        return []
    if min_airborne_samples < 1 or min_contact_samples < 1:
        raise SystemExit("contact debounce thresholds must be >= 1")
    runs = _run_length_encode(records, contact_signal)
    strides: list[dict[str, Any]] = []
    idx = 0
    while idx < len(runs):
        # Seek a confirmed contact run.
        while idx < len(runs) and (
            not runs[idx][0] or (runs[idx][2] - runs[idx][1] + 1) < min_contact_samples
        ):
            idx += 1
        if idx >= len(runs):
            break
        stance_start = runs[idx][1]
        stance_end = runs[idx][2]
        chatter_absorbed = 0
        idx += 1
        completed = False
        while idx < len(runs):
            value, start, end = runs[idx]
            length = end - start + 1
            if (not value) and length >= min_airborne_samples:
                swing_start, swing_end = start, end
                idx += 1
                # Absorb short contact blips and trailing short airborne into swing
                # until a confirmed contact run appears.
                while idx < len(runs) and (
                    not runs[idx][0]
                    or (runs[idx][2] - runs[idx][1] + 1) < min_contact_samples
                ):
                    swing_end = runs[idx][2]
                    if runs[idx][0]:
                        chatter_absorbed += runs[idx][2] - runs[idx][1] + 1
                    idx += 1
                if idx >= len(runs):
                    break
                touchdown = runs[idx][1]
                strides.append(
                    {
                        "boundary": BOUNDARY_ACTUAL_CONTACT,
                        "contact_signal": contact_signal,
                        "stance": records[stance_start : stance_end + 1],
                        "swing": records[swing_start : swing_end + 1],
                        "touchdown": records[touchdown],
                        "follow_on": records[touchdown + 1 : touchdown + 8],
                        "chatter_absorbed_samples": chatter_absorbed,
                        "min_airborne_samples": min_airborne_samples,
                        "min_contact_samples": min_contact_samples,
                    }
                )
                completed = True
                # Next loop reuses this confirmed contact run as the next stance.
                break
            if (not value) and length < min_airborne_samples:
                # Brief airborne flicker: keep stance continuous across it.
                chatter_absorbed += length
                idx += 1
                if idx < len(runs) and runs[idx][0]:
                    stance_end = runs[idx][2]
                    idx += 1
                continue
            # Additional contact: extend stance.
            stance_end = end
            idx += 1
        if not completed:
            break
    return strides


def segment_strides(
    records: list[dict[str, Any]],
    boundary: str = BOUNDARY_PLANNED,
    **kwargs: Any,
) -> list[dict[str, Any]]:
    if boundary == BOUNDARY_PLANNED:
        return segment_strides_planned(records)
    if boundary == BOUNDARY_ACTUAL_CONTACT:
        return segment_strides_actual_contact(records, **kwargs)
    raise SystemExit(f"unsupported boundary mode: {boundary}")


def empty_servo_join() -> dict[str, Any]:
    return {
        "servo_capacity_joined": False,
        "servo_samples": 0,
        "peak_requested_over_available": None,
        "torque_saturation_fraction": None,
        "torque_limiting_joint": None,
        "torque_limiting_joint_name": None,
        "torque_limiting_metric": None,
        "peak_requested_over_available_by_joint": None,
        "peak_abs_rate_radps_by_joint_servo": None,
        "saturated_samples_by_joint": None,
        "servo_load_bearing_fraction": None,
    }


def join_servo_capacity(
    leg: int,
    t0: float,
    t1: float,
    servo_samples: list[dict[str, Any]],
) -> dict[str, Any]:
    """Join servo-capacity samples onto one stride time window for one leg."""
    # Half-open [t0, t1) so consecutive strides do not double-count the shared
    # touchdown / next-stance boundary sample.
    rows = [
        row
        for row in servo_samples
        if row["leg"] == leg and t0 - 1e-12 <= row["time_s"] < t1 - 1e-12
    ]
    if not rows:
        return empty_servo_join()

    peak_util = [0.0, 0.0, 0.0]
    peak_rate = [0.0, 0.0, 0.0]
    sat_counts = [0, 0, 0]
    sample_counts = [0, 0, 0]
    load_bearing = 0
    for row in rows:
        j = row["joint"]
        if j not in (0, 1, 2):
            continue
        sample_counts[j] += 1
        if row["saturated"]:
            sat_counts[j] += 1
        if row["load_bearing"]:
            load_bearing += 1
        util = row["requested_over_available"]
        if util is not None and util > peak_util[j]:
            peak_util[j] = util
        ar = abs(row["rate_radps"])
        if ar > peak_rate[j]:
            peak_rate[j] = ar

    total = sum(sample_counts)
    if total == 0:
        return empty_servo_join()

    if any(sat_counts):
        # Prefer the joint that spent the most samples saturated; tie-break on util.
        limiting = max(range(3), key=lambda j: (sat_counts[j], peak_util[j], j))
        metric = "saturation"
    else:
        limiting = max(range(3), key=lambda j: (peak_util[j], j))
        metric = "requested_over_available"

    return {
        "servo_capacity_joined": True,
        "servo_samples": total,
        "peak_requested_over_available": max(peak_util),
        "torque_saturation_fraction": sum(sat_counts) / total,
        "torque_limiting_joint": limiting,
        "torque_limiting_joint_name": JOINT_NAMES[limiting],
        "torque_limiting_metric": metric,
        "peak_requested_over_available_by_joint": peak_util,
        "peak_abs_rate_radps_by_joint_servo": peak_rate,
        "saturated_samples_by_joint": sat_counts,
        "servo_load_bearing_fraction": load_bearing / total,
    }


def summarize_stride(
    leg: int,
    case: str,
    parts: dict[str, Any],
    servo_samples: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    stance: list[dict[str, Any]] = parts["stance"]
    swing: list[dict[str, Any]] = parts["swing"]
    touchdown: dict[str, Any] = parts["touchdown"]
    follow_on: list[dict[str, Any]] = parts.get("follow_on") or []
    boundary = parts.get("boundary", BOUNDARY_PLANNED)
    s0, s1 = stance[0], stance[-1]
    dt_stance = max(s1["time_s"] - s0["time_s"], 0.0)
    if swing:
        dt_swing = max(swing[-1]["time_s"] - swing[0]["time_s"], 0.0)
    else:
        dt_swing = 0.0

    cmd_dx = s1["commanded_body_m"][0] - s0["commanded_body_m"][0]
    cmd_dy = s1["commanded_body_m"][1] - s0["commanded_body_m"][1]
    meas_dx = s1["measured_body_m"][0] - s0["measured_body_m"][0]
    meas_dy = s1["measured_body_m"][1] - s0["measured_body_m"][1]
    commanded_stroke_xy_m = hypot2(cmd_dx, cmd_dy)
    measured_stroke_xy_m = hypot2(meas_dx, meas_dy)

    if commanded_stroke_xy_m > 1e-9:
        ux, uy = cmd_dx / commanded_stroke_xy_m, cmd_dy / commanded_stroke_xy_m
    else:
        ux, uy = 1.0, 0.0
    propulsion_stroke_m, lateral_stroke_m = project(meas_dx, meas_dy, ux, uy)
    lateral_stroke_m = abs(lateral_stroke_m)

    # Path integrals (sample-to-sample) for richer stroke use accounting.
    cmd_path = 0.0
    meas_path = 0.0
    tracking = []
    workspace_hits = 0
    hold_samples = 0
    peak_rate = 0.0
    peak_joint = 0
    for a, b in zip(stance, stance[1:]):
        cmd_path += hypot2(
            b["commanded_body_m"][0] - a["commanded_body_m"][0],
            b["commanded_body_m"][1] - a["commanded_body_m"][1],
        )
        meas_path += hypot2(
            b["measured_body_m"][0] - a["measured_body_m"][0],
            b["measured_body_m"][1] - a["measured_body_m"][1],
        )
    for row in stance:
        tracking.append(
            hypot2(
                row["measured_body_m"][0] - row["commanded_body_m"][0],
                row["measured_body_m"][1] - row["commanded_body_m"][1],
            )
        )
        if row.get("workspace_xy_hit"):
            workspace_hits += 1
        if row.get("hold_stance"):
            hold_samples += 1
        rates = row.get("joint_measured_rate_radps") or [0.0, 0.0, 0.0]
        for j, rate in enumerate(rates):
            ar = abs(rate)
            if ar > peak_rate:
                peak_rate = ar
                peak_joint = j

    # Unload / settle depend on boundary definition.
    unload_time_s = None
    settle_time_s = None
    if boundary == BOUNDARY_ACTUAL_CONTACT:
        # Liftoff *is* confirmed loss of contact, so unload delay is zero.
        if swing and not swing[0].get("raw_contact"):
            unload_time_s = 0.0
        contacted = touchdown if touchdown.get("raw_contact") else None
        if contacted is not None:
            settled = None
            for r in [touchdown, *follow_on]:
                if r.get("fused_load"):
                    settled = r
                    break
            if settled is not None:
                settle_time_s = max(settled["time_s"] - contacted["time_s"], 0.0)
    elif swing:
        # Planned: scheduled liftoff → first swing sample without raw contact.
        t_lift = swing[0]["time_s"]
        unloaded = next((r for r in swing if not r.get("raw_contact")), None)
        if unloaded is not None:
            unload_time_s = max(unloaded["time_s"] - t_lift, 0.0)
        elif not swing[0].get("raw_contact"):
            unload_time_s = 0.0

        unloaded_idx = next(
            (idx for idx, r in enumerate(swing) if not r.get("raw_contact")),
            None,
        )
        search = list(swing if unloaded_idx is None else swing[unloaded_idx:])
        search.extend([touchdown, *follow_on])
        contacted = next((r for r in search if r.get("raw_contact")), None)
        if contacted is not None:
            settled = None
            for r in search:
                if r["time_s"] + 1e-12 < contacted["time_s"]:
                    continue
                if r.get("fused_load"):
                    settled = r
                    break
            if settled is not None:
                settle_time_s = max(settled["time_s"] - contacted["time_s"], 0.0)

    # Hold wait across stance + swing.
    for row in swing:
        if row.get("hold_stance"):
            hold_samples += 1
    sample_dt = None
    if len(stance) >= 2:
        sample_dt = (stance[-1]["time_s"] - stance[0]["time_s"]) / (len(stance) - 1)
    elif swing and len(swing) >= 2:
        sample_dt = (swing[-1]["time_s"] - swing[0]["time_s"]) / (len(swing) - 1)
    wait_hold_time_s = (hold_samples * sample_dt) if sample_dt is not None else None

    planned_fraction = (
        sum(1 for row in stance if row.get("planned_stance")) / len(stance)
        if stance
        else None
    )

    # Rate-based limiter from walk_capacity_trace; torque join is separate.
    result = {
        "case": case,
        "leg": leg,
        "leg_name": LEG_NAMES[leg],
        "boundary": boundary,
        "contact_signal": parts.get("contact_signal"),
        "stance_start_step": s0["step"],
        "stance_end_step": s1["step"],
        "touchdown_step": touchdown["step"],
        "stance_start_time_s": s0["time_s"],
        "touchdown_time_s": touchdown["time_s"],
        "stance_duration_s": dt_stance,
        "swing_duration_s": dt_swing,
        "commanded_stroke_xy_m": commanded_stroke_xy_m,
        "measured_stroke_xy_m": measured_stroke_xy_m,
        "commanded_path_xy_m": cmd_path,
        "measured_path_xy_m": meas_path,
        "propulsion_stroke_m": propulsion_stroke_m,
        "lateral_stroke_m": lateral_stroke_m,
        "useful_over_commanded": (
            (propulsion_stroke_m / commanded_stroke_xy_m)
            if commanded_stroke_xy_m > 1e-9
            else None
        ),
        "mean_tracking_error_xy_m": mean(tracking),
        "workspace_hit_fraction": workspace_hits / len(stance) if stance else None,
        "planned_stance_fraction": planned_fraction,
        "chatter_absorbed_samples": parts.get("chatter_absorbed_samples", 0),
        "unload_time_s": unload_time_s,
        "wait_hold_time_s": wait_hold_time_s,
        "settle_time_s": settle_time_s,
        "peak_joint_measured_rate_radps": peak_rate,
        "limiting_joint": peak_joint,
        "limiting_joint_name": JOINT_NAMES[peak_joint],
        "stance_samples": len(stance),
        "swing_samples": len(swing),
    }
    if servo_samples is None:
        result.update(empty_servo_join())
    else:
        result.update(
            join_servo_capacity(leg, s0["time_s"], touchdown["time_s"], servo_samples)
        )
    return result


def summarize_table(strides: list[dict[str, Any]]) -> dict[str, Any]:
    if not strides:
        return {"stride_count": 0}
    keys = [
        "commanded_stroke_xy_m",
        "measured_stroke_xy_m",
        "propulsion_stroke_m",
        "lateral_stroke_m",
        "useful_over_commanded",
        "mean_tracking_error_xy_m",
        "workspace_hit_fraction",
        "planned_stance_fraction",
        "unload_time_s",
        "wait_hold_time_s",
        "settle_time_s",
        "stance_duration_s",
        "swing_duration_s",
        "peak_joint_measured_rate_radps",
        "peak_requested_over_available",
        "torque_saturation_fraction",
    ]
    summary = {"stride_count": len(strides)}
    for key in keys:
        values = [row[key] for row in strides if row.get(key) is not None]
        summary[f"mean_{key}"] = mean(values)
    joined = [row for row in strides if row.get("servo_capacity_joined")]
    summary["servo_joined_stride_count"] = len(joined)
    if joined:
        names = [row["torque_limiting_joint_name"] for row in joined]
        summary["torque_limiting_joint_name_mode"] = max(
            set(names), key=names.count
        )
    else:
        summary["torque_limiting_joint_name_mode"] = None
    summary["chatter_absorbed_samples_total"] = sum(
        int(row.get("chatter_absorbed_samples") or 0) for row in strides
    )
    return summary


def analyze(
    records: list[dict[str, Any]],
    servo_samples: list[dict[str, Any]] | None = None,
    *,
    boundary: str = BOUNDARY_PLANNED,
    contact_signal: str = CONTACT_RAW,
    min_airborne_samples: int = DEFAULT_MIN_AIRBORNE_SAMPLES,
    min_contact_samples: int = DEFAULT_MIN_CONTACT_SAMPLES,
) -> dict[str, Any]:
    by_leg: dict[int, list[dict[str, Any]]] = defaultdict(list)
    case = None
    for row in records:
        by_leg[row["leg"]].append(row)
        case = case or row.get("case")
    for leg in by_leg:
        by_leg[leg].sort(key=lambda r: (r["step"], r["time_s"]))

    segment_kwargs: dict[str, Any] = {}
    if boundary == BOUNDARY_ACTUAL_CONTACT:
        segment_kwargs = {
            "contact_signal": contact_signal,
            "min_airborne_samples": min_airborne_samples,
            "min_contact_samples": min_contact_samples,
        }

    strides: list[dict[str, Any]] = []
    incomplete_trailing_swings = 0
    for leg, rows in sorted(by_leg.items()):
        parts_list = segment_strides(rows, boundary=boundary, **segment_kwargs)
        if boundary == BOUNDARY_PLANNED:
            if rows and not rows[-1]["planned_stance"]:
                incomplete_trailing_swings += 1
        elif rows and not _contact_value(rows[-1], contact_signal):
            incomplete_trailing_swings += 1
        for parts in parts_list:
            strides.append(
                summarize_stride(leg, case or "unknown", parts, servo_samples)
            )

    by_leg_summary = {}
    for leg in range(6):
        leg_rows = [row for row in strides if row["leg"] == leg]
        by_leg_summary[str(leg)] = {
            "leg_name": LEG_NAMES[leg],
            **summarize_table(leg_rows),
        }

    return {
        "schema_version": 1,
        "kind": "completed_stride_table",
        "defaults": "off",
        "case": case,
        "boundary": boundary,
        "contact_signal": (
            contact_signal if boundary == BOUNDARY_ACTUAL_CONTACT else None
        ),
        "min_airborne_samples": (
            min_airborne_samples if boundary == BOUNDARY_ACTUAL_CONTACT else None
        ),
        "min_contact_samples": (
            min_contact_samples if boundary == BOUNDARY_ACTUAL_CONTACT else None
        ),
        "trace_samples": len(records),
        "servo_capacity_samples": len(servo_samples or []),
        "completed_strides": len(strides),
        "incomplete_trailing_swings": incomplete_trailing_swings,
        "leg_names": list(LEG_NAMES),
        "summary": summarize_table(strides),
        "by_leg": by_leg_summary,
        "strides": strides,
    }


def compare_boundaries(
    planned: dict[str, Any], actual: dict[str, Any]
) -> dict[str, Any]:
    """Observation delta between planned and actual-contact summaries."""
    keys = [
        "stride_count",
        "mean_commanded_stroke_xy_m",
        "mean_measured_stroke_xy_m",
        "mean_propulsion_stroke_m",
        "mean_useful_over_commanded",
        "mean_unload_time_s",
        "mean_settle_time_s",
        "mean_stance_duration_s",
        "mean_swing_duration_s",
        "mean_planned_stance_fraction",
    ]
    delta = {}
    for key in keys:
        left = planned["summary"].get(key)
        right = actual["summary"].get(key)
        if left is None or right is None:
            delta[key] = None
        else:
            delta[key] = right - left
    return {
        "schema_version": 1,
        "kind": "completed_stride_boundary_compare",
        "defaults": "off",
        "case": planned.get("case") or actual.get("case"),
        "planned": {
            k: planned[k]
            for k in (
                "boundary",
                "completed_strides",
                "summary",
                "by_leg",
            )
            if k in planned
        },
        "actual_contact": {
            k: actual[k]
            for k in (
                "boundary",
                "contact_signal",
                "min_airborne_samples",
                "min_contact_samples",
                "completed_strides",
                "summary",
                "by_leg",
            )
            if k in actual
        },
        "delta_actual_minus_planned": delta,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--summary-only",
        action="store_true",
        help="Omit per-stride rows (keep summary + by_leg).",
    )
    parser.add_argument(
        "--boundary",
        choices=(BOUNDARY_PLANNED, BOUNDARY_ACTUAL_CONTACT, "compare"),
        default=BOUNDARY_PLANNED,
        help="Stride boundary definition (default: planned).",
    )
    parser.add_argument(
        "--contact-signal",
        choices=(CONTACT_RAW, CONTACT_FUSED),
        default=CONTACT_RAW,
        help="Contact signal for actual_contact boundary (default: raw_contact).",
    )
    parser.add_argument(
        "--min-airborne-samples",
        type=int,
        default=DEFAULT_MIN_AIRBORNE_SAMPLES,
        help="Debounce: minimum airborne samples to accept liftoff.",
    )
    parser.add_argument(
        "--min-contact-samples",
        type=int,
        default=DEFAULT_MIN_CONTACT_SAMPLES,
        help="Debounce: minimum contact samples to confirm stance/touchdown.",
    )
    args = parser.parse_args()
    walk_rows, servo_samples = parse_stream(sys.stdin)
    if not walk_rows:
        raise SystemExit("no walk_capacity_trace records on stdin")

    if args.boundary == "compare":
        planned = analyze(walk_rows, servo_samples, boundary=BOUNDARY_PLANNED)
        actual = analyze(
            walk_rows,
            servo_samples,
            boundary=BOUNDARY_ACTUAL_CONTACT,
            contact_signal=args.contact_signal,
            min_airborne_samples=args.min_airborne_samples,
            min_contact_samples=args.min_contact_samples,
        )
        if args.summary_only:
            planned = {k: v for k, v in planned.items() if k != "strides"}
            actual = {k: v for k, v in actual.items() if k != "strides"}
        payload = compare_boundaries(planned, actual)
        if not args.summary_only:
            payload["planned"]["strides"] = planned.get("strides")
            payload["actual_contact"]["strides"] = actual.get("strides")
    else:
        payload = analyze(
            walk_rows,
            servo_samples,
            boundary=args.boundary,
            contact_signal=args.contact_signal,
            min_airborne_samples=args.min_airborne_samples,
            min_contact_samples=args.min_contact_samples,
        )
        if args.summary_only:
            payload = {k: v for k, v in payload.items() if k != "strides"}
    print(json.dumps(payload, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
