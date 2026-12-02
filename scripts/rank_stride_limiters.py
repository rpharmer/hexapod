#!/usr/bin/env python3
"""Rank lost-stroke / limit-time signals from §5 observation artifacts.

Observation-only. Consumes either:
  - completed-stride table JSON from scripts/analyze_completed_strides.py
  - walk_distance --emit-metrics-json object / suite line
  - stdin JSON of either form

Does not enable flags, promote defaults, or change the plant. Physical supply
is deferred and excluded from ranking.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

LEG_NAMES = ("R3", "L3", "R2", "L2", "R1", "L1")

# First sim-only intervention candidate derived from the ranking policy.
# Uses an existing default-off screen; does not promote it.
INTERVENTION_CANDIDATE_V0 = {
    "name": "tripod_forward_workspace_stance_shift_v0",
    "status": "observation_candidate",
    "defaults_promoted": False,
    "release_ready": False,
    "physical": "deferred",
    "primary_limiter": "workspace_reach",
    "rationale": (
        "Completed-stride and walk_distance evidence show workspace-hit time "
        "dominating the limit budget (~half of stance samples; L1 argmax), "
        "while torque saturation is absent and unload/settle are smaller. "
        "Roadmap §5.2 starts with recovering useful stroke when reach runs out."
    ),
    "opt_in_flag": "HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN=1",
    "opt_in_scope": [
        "TRIPOD forward_walk / reverse_walk short and sustained (step_limit 1800)",
        "TRIPOD slow_fwd_walk_foot_clearance retain",
        "Score with rank_stride_limiters.py + analyze_completed_strides.py",
    ],
    "known_risks": [
        "Prior WAVE A19 placement on this screen aborted mid-route; do not enable on WAVE screens.",
        "Still default-off; not a production lever.",
        "Clearance tip soft −0.62 mm under opt-in on slow_fwd (gate still passed).",
    ],
    "rollback": "unset HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN",
    "success_metrics": [
        "lower mean_workspace_hit_fraction / workspace_limited sample share",
        "higher mean_useful_over_commanded or mean_propulsion_stroke_m",
        "hold / fault counts not worse on the short forward_walk gate",
        "sustained ±X and slow-forward clearance retain under opt-in",
    ],
    "retain_gates": [
        "solver_held_steps == 0 on short forward_walk",
        "walk_distance forward_walk passed",
        "sustained step_limit 1800 ±X passed with 0 held",
        "slow_fwd_walk_foot_clearance passed under opt-in",
    ],
}

# Broader scoring of next-ranked limit-time boards after workspace_reach.
# Each entry uses an existing opt-in / test-only lever or records that none is safe.
NEXT_LIMITER_CANDIDATES = [
    {
        "limiter": "hold_wait",
        "rank_after_workspace": 1,
        "name": "tripod_hold_wait_stability_holds_diagnostic_v0",
        "status": "diagnostic_only",
        "defaults_promoted": False,
        "release_ready": False,
        "opt_in_flag": "HEXAPOD_DISABLE_STABILITY_HOLDS=1",
        "opt_in_scope": [
            "TRIPOD forward_walk / reverse_walk short step-limit A/B only",
            "Test-only diagnostic; not a production config key",
        ],
        "known_risks": [
            "Disables liftoff/tilt stability holds; not an intervention candidate.",
        ],
        "rollback": "unset HEXAPOD_DISABLE_STABILITY_HOLDS",
        "verdict": "diagnostic_only_not_intervention",
        "verdict_reason": (
            "Short ±X A/B zeros hold_share as expected but barely moves propulsion "
            "(~0 mm forward, slight reverse regression). Useful to size hold cost; "
            "do not treat as a stride intervention."
        ),
    },
    {
        "limiter": "stroke_clamp",
        "rank_after_workspace": 2,
        "name": "tripod_stroke_clamp_no_dedicated_lever_v0",
        "status": "no_safe_dedicated_opt_in",
        "defaults_promoted": False,
        "release_ready": False,
        "opt_in_flag": None,
        "opt_in_scope": [
            "Observe stroke_limited shares under workspace / hold / unload A/Bs",
        ],
        "known_risks": [
            "No dedicated default-off screen only removes the planar stroke clamp.",
        ],
        "rollback": None,
        "verdict": "no_dedicated_lever_observe_under_workspace_candidate",
        "verdict_reason": (
            "Stroke-clamp share co-moves with workspace_reach (stance-shift forward "
            "cut stroke_share ~0.061→0.032). Keep observing under the workspace "
            "candidate; do not invent a stroke-clamp-only production lever here."
        ),
    },
    {
        "limiter": "unload_delay",
        "rank_after_workspace": 3,
        "name": "tripod_unload_delay_swing_unload_hold_v0",
        "status": "rejected_for_unload_limiter",
        "defaults_promoted": False,
        "release_ready": False,
        "opt_in_flag": "HEXAPOD_SWING_UNLOAD_HOLD_SCREEN=1",
        "opt_in_scope": [
            "TRIPOD forward_walk / reverse_walk short step-limit A/B only",
        ],
        "known_risks": [
            "Prior WAVE A19 clearance failure; increases planned-swing contact.",
            "Holds stance kinematics until unload, so unload_time_s can rise.",
        ],
        "rollback": "unset HEXAPOD_SWING_UNLOAD_HOLD_SCREEN",
        "verdict": "reject_for_unload_keep_default_off",
        "verdict_reason": (
            "Short ±X A/B raises path length but also raises mean_unload_time_s and "
            "planned_swing_contact_share (~+8 pp). Not a clean unload-delay fix; "
            "keep default-off."
        ),
    },
]

# Workspace candidate broader ±X retain (still opt-in only).
WORKSPACE_CANDIDATE_BROADER_SCORE = {
    "candidate": "tripod_forward_workspace_stance_shift_v0",
    "opt_in_flag": "HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN=1",
    "cases_scored": ["forward_walk", "reverse_walk"],
    "verdict": "keep_opt_in_only_tripod_pm_x",
    "verdict_reason": (
        "Reverse_walk mirrors forward workspace-share reduction (~0.55→0.48) with "
        "propulsion gain and zero held. WAVE risk unchanged; defaults stay off."
    ),
}

# Sustained-route + clearance retain for the workspace candidate (still opt-in only).
WORKSPACE_CANDIDATE_SUSTAINED_CLEARANCE_SCORE = {
    "candidate": "tripod_forward_workspace_stance_shift_v0",
    "opt_in_flag": "HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN=1",
    "clearance_case": "slow_fwd_walk_foot_clearance",
    "sustained_cases": ["forward_walk", "reverse_walk"],
    "sustained_step_limit": 1800,
    "fixture": (
        "docs/contact-snapshots/stride-sustained-clearance-ab-stance-shift-20261202.json"
    ),
    "verdict": "keep_opt_in_only_after_sustained_clearance",
    "verdict_reason": (
        "Clearance gates pass (tip soft −0.62 mm). Sustained ±X step_limit 1800: "
        "ws_share ~0.59→0.52, workspace-hit fraction cut, 0 held, propulsion flat/"
        "up. WAVE risk unchanged; defaults stay off."
    ),
}


def _mean(values: list[float]) -> float | None:
    return sum(values) / len(values) if values else None


def _as_list(value: Any) -> list[Any]:
    if value is None:
        return []
    if isinstance(value, list):
        return value
    return [value]


def load_payload(path: Path | None) -> dict[str, Any]:
    raw = path.read_text(encoding="utf-8") if path else sys.stdin.read()
    raw = raw.strip()
    if not raw:
        raise SystemExit("empty input")
    # Suite logs may embed the metrics object after prose; prefer the last JSON object.
    if raw[0] != "{":
        last = None
        for line in raw.splitlines():
            line = line.strip()
            if line.startswith("{") and ("completed_stride" in line or "metrics" in line or "suite" in line):
                try:
                    last = json.loads(line)
                except json.JSONDecodeError:
                    continue
        if last is None:
            raise SystemExit("no JSON object found in input")
        return last
    payload = json.loads(raw)
    if isinstance(payload, dict) and "result" in payload and isinstance(payload["result"], dict):
        # Snapshot wrappers from docs/contact-snapshots.
        return payload["result"]
    return payload


def extract_stride_summary(payload: dict[str, Any]) -> dict[str, Any] | None:
    if payload.get("kind") == "completed_stride_table":
        return payload.get("summary") or {}
    if payload.get("kind") == "completed_stride_boundary_compare":
        return (payload.get("planned") or {}).get("summary")
    if "summary" in payload and "stride_count" in (payload.get("summary") or {}):
        return payload["summary"]
    return None


def extract_walk_metrics(payload: dict[str, Any]) -> dict[str, Any] | None:
    if "metrics" in payload and isinstance(payload["metrics"], dict):
        return payload["metrics"]
    if "loaded_stance_workspace_limited_samples" in payload:
        return payload
    return None


def rank_from_strides(summary: dict[str, Any]) -> list[dict[str, Any]]:
    stride_count = float(summary.get("stride_count") or 0.0)
    if stride_count <= 0:
        return []
    stance = float(summary.get("mean_stance_duration_s") or 0.0) * stride_count
    swing = float(summary.get("mean_swing_duration_s") or 0.0) * stride_count
    cycle = stance + swing
    if cycle <= 1e-12:
        return []

    unload = float(summary.get("mean_unload_time_s") or 0.0) * stride_count
    hold = float(summary.get("mean_wait_hold_time_s") or 0.0) * stride_count
    settle = float(summary.get("mean_settle_time_s") or 0.0) * stride_count
    ws_frac = float(summary.get("mean_workspace_hit_fraction") or 0.0)
    ws_time = ws_frac * stance

    cmd = float(summary.get("mean_commanded_stroke_xy_m") or 0.0)
    prop = float(summary.get("mean_propulsion_stroke_m") or 0.0)
    lat = float(summary.get("mean_lateral_stroke_m") or 0.0)
    lost_along = max(cmd - prop, 0.0)

    sat = summary.get("mean_torque_saturation_fraction")
    util = summary.get("mean_peak_requested_over_available")

    rows = [
        {
            "id": "workspace_reach",
            "family": "limit_time",
            "metric": "workspace_hit_time_proxy_s",
            "value_s": ws_time,
            "share_of_cycle": ws_time / cycle,
            "detail": (
                f"mean_workspace_hit_fraction={ws_frac:.4f} over stance; "
                f"{100.0 * ws_frac:.1f}% of stance samples"
            ),
        },
        {
            "id": "hold_wait",
            "family": "limit_time",
            "metric": "wait_hold_time_s",
            "value_s": hold,
            "share_of_cycle": hold / cycle,
            "detail": f"mean_wait_hold_time_s={summary.get('mean_wait_hold_time_s')}",
        },
        {
            "id": "unload_delay",
            "family": "limit_time",
            "metric": "unload_time_s",
            "value_s": unload,
            "share_of_cycle": unload / cycle,
            "detail": f"mean_unload_time_s={summary.get('mean_unload_time_s')}",
        },
        {
            "id": "settle_delay",
            "family": "limit_time",
            "metric": "settle_time_s",
            "value_s": settle,
            "share_of_cycle": settle / cycle,
            "detail": f"mean_settle_time_s={summary.get('mean_settle_time_s')}",
        },
        {
            "id": "lost_along_track_stroke",
            "family": "lost_stroke",
            "metric": "commanded_minus_propulsion_m",
            "value_m": lost_along,
            "share_of_commanded": (lost_along / cmd) if cmd > 1e-9 else None,
            "detail": (
                f"mean_commanded={cmd:.4f} m, mean_propulsion={prop:.4f} m, "
                f"useful_over_commanded={summary.get('mean_useful_over_commanded')}"
            ),
        },
        {
            "id": "lateral_stroke_waste",
            "family": "lost_stroke",
            "metric": "lateral_stroke_m",
            "value_m": lat,
            "share_of_commanded": (lat / cmd) if cmd > 1e-9 else None,
            "detail": f"mean_lateral_stroke_m={lat:.4f}",
        },
    ]
    if sat is not None or util is not None:
        rows.append(
            {
                "id": "torque_envelope",
                "family": "actuator",
                "metric": "torque_saturation_fraction",
                "value": sat,
                "peak_requested_over_available": util,
                "detail": (
                    "Sim torque headroom only; physical supply deferred. "
                    f"mean_sat={sat}, mean_peak_util={util}"
                ),
                "share_of_cycle": float(sat or 0.0),
            }
        )
    return rows


def rank_from_walk_metrics(metrics: dict[str, Any]) -> list[dict[str, Any]]:
    ws = [int(v) for v in _as_list(metrics.get("loaded_stance_workspace_limited_samples"))]
    slew = [int(v) for v in _as_list(metrics.get("loaded_stance_slew_limited_samples"))]
    stroke = [int(v) for v in _as_list(metrics.get("loaded_stance_stroke_limited_samples"))]
    hold = [int(v) for v in _as_list(metrics.get("loaded_stance_hold_samples"))]
    samples = [int(v) for v in _as_list(metrics.get("loaded_stance_samples"))]
    total_samples = float(sum(samples)) if samples else 0.0
    if total_samples <= 0:
        return []

    def share(counts: list[int]) -> float:
        return sum(counts) / total_samples

    lim_leg = metrics.get("limiting_leg_by_workspace_hits")
    lim_name = metrics.get("limiting_leg_name_by_workspace_hits")
    if lim_name is None and isinstance(lim_leg, int) and 0 <= lim_leg < 6:
        lim_name = LEG_NAMES[lim_leg]

    rows = [
        {
            "id": "workspace_reach",
            "family": "limit_time",
            "metric": "loaded_stance_workspace_limited_share",
            "value": share(ws),
            "share_of_loaded_stance_samples": share(ws),
            "by_leg": ws,
            "limiting_leg": lim_leg,
            "limiting_leg_name": lim_name,
            "detail": f"workspace_limited={ws}, argmax={lim_name}",
        },
        {
            "id": "hold_wait",
            "family": "limit_time",
            "metric": "loaded_stance_hold_share",
            "value": share(hold),
            "share_of_loaded_stance_samples": share(hold),
            "by_leg": hold,
            "detail": f"hold_samples={hold}",
        },
        {
            "id": "slew_limit",
            "family": "limit_time",
            "metric": "loaded_stance_slew_limited_share",
            "value": share(slew),
            "share_of_loaded_stance_samples": share(slew),
            "by_leg": slew,
            "detail": f"slew_limited={slew}",
        },
        {
            "id": "stroke_clamp",
            "family": "limit_time",
            "metric": "loaded_stance_stroke_limited_share",
            "value": share(stroke),
            "share_of_loaded_stance_samples": share(stroke),
            "by_leg": stroke,
            "detail": f"stroke_limited={stroke}",
        },
    ]
    latched = _as_list(metrics.get("mean_loaded_stance_latched_length_m"))
    used = _as_list(metrics.get("mean_loaded_stance_used_length_m"))
    if latched and used and len(latched) == len(used):
        lost = [max(float(a) - float(b), 0.0) for a, b in zip(latched, used)]
        rows.append(
            {
                "id": "lost_along_track_stroke",
                "family": "lost_stroke",
                "metric": "latched_minus_used_length_m",
                "value_m": _mean(lost),
                "by_leg_m": lost,
                "detail": f"latched={latched}, used={used}",
            }
        )
    peak_util = metrics.get("peak_solver_servo_torque_utilization")
    if peak_util is not None:
        rows.append(
            {
                "id": "torque_envelope",
                "family": "actuator",
                "metric": "peak_solver_servo_torque_utilization",
                "value": float(peak_util),
                "detail": "Sim peak utilization only; physical supply deferred.",
            }
        )
    return rows


def _limit_share(row: dict[str, Any]) -> float:
    for key in (
        "share_of_cycle",
        "share_of_loaded_stance_samples",
        "value",
    ):
        if row.get(key) is not None:
            return float(row[key])
    return 0.0


def _stroke_share(row: dict[str, Any]) -> float:
    if row.get("share_of_commanded") is not None:
        return float(row["share_of_commanded"])
    if row.get("value_m") is not None:
        return float(row["value_m"])
    return 0.0


def sort_family(
    rows: list[dict[str, Any]], *, share_fn
) -> list[dict[str, Any]]:
    ordered = sorted(rows, key=share_fn, reverse=True)
    for index, row in enumerate(ordered, start=1):
        row["rank"] = index
    return ordered


def choose_candidate(primary_limiter: str | None) -> dict[str, Any]:
    candidate = dict(INTERVENTION_CANDIDATE_V0)
    if primary_limiter == "workspace_reach":
        candidate["selection"] = "selected"
        candidate["selection_reason"] = (
            "Top limit-time limiter is workspace_reach; candidate matches "
            "§5.2 foothold / placement recovery under opt-in only."
        )
    else:
        candidate["selection"] = "not_selected_for_this_input"
        candidate["selection_reason"] = (
            f"Top limit-time limiter is {primary_limiter}; keep catalogued "
            "candidate as the workspace-reach playbook when that limiter leads."
        )
    return candidate


def analyze(payload: dict[str, Any]) -> dict[str, Any]:
    stride_summary = extract_stride_summary(payload)
    walk_metrics = extract_walk_metrics(payload)

    sources = []
    rows: list[dict[str, Any]] = []
    if stride_summary is not None:
        sources.append("completed_stride_table")
        rows.extend(rank_from_strides(stride_summary))
    if walk_metrics is not None:
        sources.append("walk_distance_metrics")
        by_id = {row["id"]: row for row in rows}
        for row in rank_from_walk_metrics(walk_metrics):
            prior = by_id.get(row["id"])
            if prior is None:
                by_id[row["id"]] = row
                continue
            prior["walk_metrics"] = row
            # Prefer loaded-stance sample shares from walk metrics when present.
            if row.get("share_of_loaded_stance_samples") is not None:
                prior["share_of_loaded_stance_samples"] = row[
                    "share_of_loaded_stance_samples"
                ]
                # Re-express limit-time ranking on the richer sample share.
                prior["share_of_cycle"] = row["share_of_loaded_stance_samples"]
            if row.get("limiting_leg_name"):
                prior["limiting_leg_name"] = row["limiting_leg_name"]
                prior["limiting_leg"] = row.get("limiting_leg")
            if row.get("by_leg") is not None:
                prior["by_leg"] = row["by_leg"]
        rows = list(by_id.values())

    if not rows:
        raise SystemExit(
            "input did not contain a completed-stride summary or walk_distance metrics"
        )

    # Roadmap ranks limitations by time spent at the limit. Lost-stroke and
    # actuator headroom are reported separately and do not outrank limit-time.
    limit_time = sort_family(
        [row for row in rows if row.get("family") == "limit_time"],
        share_fn=_limit_share,
    )
    lost_stroke = sort_family(
        [row for row in rows if row.get("family") == "lost_stroke"],
        share_fn=_stroke_share,
    )
    actuator = sort_family(
        [row for row in rows if row.get("family") == "actuator"],
        share_fn=_limit_share,
    )
    primary = limit_time[0]["id"] if limit_time else None
    candidate = choose_candidate(primary)
    return {
        "schema_version": 1,
        "kind": "stride_limiter_ranking",
        "defaults": "off",
        "physical": "deferred",
        "sources": sources,
        "case": payload.get("case")
        or payload.get("name")
        or (payload.get("planned") or {}).get("case"),
        "ranked_limit_time": limit_time,
        "ranked_lost_stroke": lost_stroke,
        "ranked_actuator": actuator,
        "primary_limiter": primary,
        "intervention_candidate": candidate,
        "next_limiter_candidates": list(NEXT_LIMITER_CANDIDATES),
        "workspace_candidate_broader_score": dict(WORKSPACE_CANDIDATE_BROADER_SCORE),
        "workspace_candidate_sustained_clearance_score": dict(
            WORKSPACE_CANDIDATE_SUSTAINED_CLEARANCE_SCORE
        ),
        "notes": [
            "Primary ranking is limit-time (§5.1 'time spent at the limit').",
            "Lost-stroke is a secondary board (along-track / lateral waste).",
            "Physical supply / current / thermal are deferred and not ranked.",
            "Torque rows are simulated headroom only.",
            "Workspace-hit time is a stance-sample proxy, not a stopwatch of saturated IK.",
            "Next-limiter A/B verdicts are observation-only; defaults stay off.",
            "Sustained/clearance retains scored; workspace candidate stays opt-in only.",
        ],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "path",
        nargs="?",
        type=Path,
        help="Optional JSON path (completed-stride table, snapshot, or metrics). Stdin if omitted.",
    )
    parser.add_argument(
        "--candidate-only",
        action="store_true",
        help="Print only the intervention candidate object.",
    )
    args = parser.parse_args()
    payload = load_payload(args.path)
    result = analyze(payload)
    if args.candidate_only:
        print(json.dumps(result["intervention_candidate"], indent=2, allow_nan=False))
    else:
        print(json.dumps(result, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
