#!/usr/bin/env python3
"""Build a completed-stride table from walk_capacity_trace JSON lines on stdin.

Observation-only. Pairs planned-stance intervals with the following swing up to
the next planned stance (scheduled liftoff → scheduled touchdown). Emits
commanded vs useful stroke, lateral waste, unload/hold/settle times, slip
tracking, workspace hits, and peak joint rate per completed stride.

Does not enable flags or change defaults. Pair with:
  HEXAPOD_WALK_CAPACITY_TRACE=1 ...test_physics_sim_walk_distance... 2>trace.jsonl
  python3 scripts/analyze_completed_strides.py < trace.jsonl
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


def mean(values: list[float]) -> float | None:
    return statistics.fmean(values) if values else None


def hypot2(dx: float, dy: float) -> float:
    return math.hypot(dx, dy)


def project(dx: float, dy: float, ux: float, uy: float) -> tuple[float, float]:
    along = dx * ux + dy * uy
    lat = -dx * uy + dy * ux
    return along, lat


def parse_records(lines) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for line in lines:
        line = line.strip()
        if not line.startswith("{"):
            continue
        try:
            record = json.loads(line)
        except json.JSONDecodeError:
            continue
        if record.get("kind") != "walk_capacity_trace":
            continue
        if record.get("schema_version") != 1:
            raise SystemExit("unsupported walk_capacity_trace schema")
        if record.get("leg") not in range(6):
            continue
        rows.append(record)
    return rows


def segment_strides(records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Return completed strides for one leg (records already filtered/sorted)."""
    if not records:
        return []
    strides: list[dict[str, Any]] = []
    i = 0
    n = len(records)
    while i < n:
        # Seek next planned stance sample.
        while i < n and not records[i]["planned_stance"]:
            i += 1
        if i >= n:
            break
        stance_start = i
        while i < n and records[i]["planned_stance"]:
            i += 1
        stance_end = i - 1  # last stance sample
        if stance_end < stance_start:
            break
        # Swing until next planned stance (exclusive).
        swing_start = i
        while i < n and not records[i]["planned_stance"]:
            i += 1
        if i >= n:
            # Incomplete: no scheduled touchdown in the captured window.
            break
        swing_end = i - 1
        touchdown = i  # first next-stance sample
        strides.append(
            {
                "stance": records[stance_start : stance_end + 1],
                "swing": records[swing_start : swing_end + 1],
                "touchdown": records[touchdown],
            }
        )
        # Next loop resumes at touchdown stance sample so consecutive strides share
        # the boundary stance start.
    return strides


def summarize_stride(leg: int, case: str, parts: dict[str, Any]) -> dict[str, Any]:
    stance: list[dict[str, Any]] = parts["stance"]
    swing: list[dict[str, Any]] = parts["swing"]
    touchdown: dict[str, Any] = parts["touchdown"]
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

    # Unload: scheduled liftoff → first swing sample without raw contact.
    unload_time_s = None
    if swing:
        t_lift = swing[0]["time_s"]
        unloaded = next((r for r in swing if not r.get("raw_contact")), None)
        if unloaded is not None:
            unload_time_s = max(unloaded["time_s"] - t_lift, 0.0)
        elif not swing[0].get("raw_contact"):
            unload_time_s = 0.0

    # Settle: first re-contact after unload → first fused_load true.
    settle_time_s = None
    if swing:
        unloaded_idx = next(
            (idx for idx, r in enumerate(swing) if not r.get("raw_contact")),
            None,
        )
        search = swing if unloaded_idx is None else swing[unloaded_idx:]
        contacted = next((r for r in search if r.get("raw_contact")), None)
        if contacted is None and touchdown.get("raw_contact"):
            contacted = touchdown
        if contacted is not None:
            settled = None
            for r in search:
                if r["time_s"] + 1e-12 < contacted["time_s"]:
                    continue
                if r.get("fused_load"):
                    settled = r
                    break
            if settled is None and touchdown.get("fused_load"):
                settled = touchdown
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

    return {
        "case": case,
        "leg": leg,
        "leg_name": LEG_NAMES[leg],
        "stance_start_step": s0["step"],
        "stance_end_step": s1["step"],
        "touchdown_step": touchdown["step"],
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
        "unload_time_s": unload_time_s,
        "wait_hold_time_s": wait_hold_time_s,
        "settle_time_s": settle_time_s,
        "peak_joint_measured_rate_radps": peak_rate,
        "limiting_joint": peak_joint,
        "limiting_joint_name": JOINT_NAMES[peak_joint],
        "stance_samples": len(stance),
        "swing_samples": len(swing),
    }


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
        "unload_time_s",
        "wait_hold_time_s",
        "settle_time_s",
        "stance_duration_s",
        "swing_duration_s",
        "peak_joint_measured_rate_radps",
    ]
    summary = {"stride_count": len(strides)}
    for key in keys:
        values = [row[key] for row in strides if row.get(key) is not None]
        summary[f"mean_{key}"] = mean(values)
    return summary


def analyze(records: list[dict[str, Any]]) -> dict[str, Any]:
    by_leg: dict[int, list[dict[str, Any]]] = defaultdict(list)
    case = None
    for row in records:
        by_leg[row["leg"]].append(row)
        case = case or row.get("case")
    for leg in by_leg:
        by_leg[leg].sort(key=lambda r: (r["step"], r["time_s"]))

    strides: list[dict[str, Any]] = []
    incomplete_trailing_swings = 0
    for leg, rows in sorted(by_leg.items()):
        parts_list = segment_strides(rows)
        if rows and not rows[-1]["planned_stance"]:
            incomplete_trailing_swings += 1
        for parts in parts_list:
            strides.append(summarize_stride(leg, case or "unknown", parts))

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
        "trace_samples": len(records),
        "completed_strides": len(strides),
        "incomplete_trailing_swings": incomplete_trailing_swings,
        "leg_names": list(LEG_NAMES),
        "summary": summarize_table(strides),
        "by_leg": by_leg_summary,
        "strides": strides,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--summary-only",
        action="store_true",
        help="Omit per-stride rows (keep summary + by_leg).",
    )
    args = parser.parse_args()
    records = parse_records(sys.stdin)
    if not records:
        raise SystemExit("no walk_capacity_trace records on stdin")
    payload = analyze(records)
    if args.summary_only:
        payload = {k: v for k, v in payload.items() if k != "strides"}
    print(json.dumps(payload, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
