#!/usr/bin/env python3
"""Classify full swing spells for Batch C swing-transfer census.

Reads a walk-distance --emit-metrics-json file (stdout) plus the combined
stderr JSONL (capacity / reach / physics traces). Emits per-leg and pair
rates for late liftoff, early touchdown, recontact, gait hold, and
command-apex gap.

Usage:
  python3 scripts/analyze_swing_transfer.py \\
    --metrics path/to/case.metrics.json \\
    --traces path/to/case.traces.jsonl \\
    [--case forward_walk]
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path


PAIRS = {
    "rear": (0, 1),
    "middle": (2, 3),
    "front": (4, 5),
}


def mean(values):
    return statistics.fmean(values) if values else None


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    position = fraction * (len(ordered) - 1)
    below = int(position)
    above = min(below + 1, len(ordered) - 1)
    return ordered[below] + (ordered[above] - ordered[below]) * (position - below)


def load_metrics(path: Path) -> dict:
    text = path.read_text()
    # Walk-distance stdout mixes human solver lines with a final metrics JSON object.
    decoder = json.JSONDecoder()
    last = None
    idx = 0
    while idx < len(text):
        while idx < len(text) and text[idx].isspace():
            idx += 1
        if idx >= len(text):
            break
        if text[idx] != "{":
            nl = text.find("\n", idx)
            if nl < 0:
                break
            idx = nl + 1
            continue
        try:
            obj, end = decoder.raw_decode(text, idx)
        except json.JSONDecodeError:
            idx += 1
            continue
        last = obj
        idx = end
    if last is None:
        raise SystemExit(f"no JSON metrics object in {path}")
    return last


def extract_swing_events(metrics: dict) -> list:
    if "swing_events" in metrics:
        return metrics["swing_events"]
    # Nested under named case wrappers used by some reporters.
    for key, value in metrics.items():
        if isinstance(value, dict) and "swing_events" in value:
            return value["swing_events"]
        if isinstance(value, dict) and "metrics" in value and isinstance(value["metrics"], dict):
            if "swing_events" in value["metrics"]:
                return value["metrics"]["swing_events"]
    raise SystemExit("metrics JSON missing swing_events")


def swing_tau(phase: float, duty: float) -> float:
    span = max(1.0 - duty, 1e-9)
    return (phase - duty) / span


def summarize_events(events: list) -> dict:
    known = [e for e in events if not e.get("left_censored")]
    complete = [e for e in known if e.get("complete")]
    lifted = [e["liftoff_ms"] for e in known if e.get("liftoff_ms", -1) >= 0]
    unloaded_complete = [e for e in complete if e.get("liftoff_ms", -1) >= 0]
    p75 = percentile([e["liftoff_ms"] for e in unloaded_complete], 0.75)
    late_by_p75 = 0
    if p75 is not None:
        late_by_p75 = sum(1 for e in unloaded_complete if e["liftoff_ms"] > p75)
    never_lift = sum(1 for e in complete if e.get("liftoff_ms", -1) < 0)
    with_recontact = sum(1 for e in complete if e.get("recontacts", 0) > 0)
    apex_gaps = [
        e["command_peak_m"] - e["measured_peak_m"]
        for e in complete
        if math.isfinite(e.get("command_peak_m", float("nan")))
        and math.isfinite(e.get("measured_peak_m", float("nan")))
    ]
    return {
        "observed_events": len(events),
        "known_entry": len(known),
        "complete": len(complete),
        "completed_without_contact_loss": never_lift,
        "completed_without_contact_loss_fraction": (
            never_lift / len(complete) if complete else None
        ),
        "complete_with_recontact": with_recontact,
        "complete_with_recontact_fraction": (
            with_recontact / len(complete) if complete else None
        ),
        "first_contact_loss_ms_median": statistics.median(lifted) if lifted else None,
        "liftoff_ms_p75_among_unloaded": p75,
        "late_liftoff_above_p75_count": late_by_p75,
        "late_liftoff_fraction": (
            (never_lift + late_by_p75) / len(complete) if complete else None
        ),
        "command_apex_gap_m_median": statistics.median(apex_gaps) if apex_gaps else None,
        "command_apex_gap_m_mean": mean(apex_gaps),
        "complete_measured_peak_m_median": (
            statistics.median([e["measured_peak_m"] for e in complete]) if complete else None
        ),
    }


def capacity_spell_overlays(traces_path: Path) -> dict:
    """Build per-leg spell overlays from walk_capacity_trace samples."""
    # Group contiguous planned-swing samples per leg into spells aligned by time.
    active = {}
    spells = defaultdict(list)
    early_hold_samples = defaultdict(int)
    early_swing_samples = defaultdict(int)
    early_touchdowns = defaultdict(int)  # contact return with tau < 0.75 after unload
    for line in traces_path.open():
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            continue
        if row.get("kind") != "walk_capacity_trace" or row.get("schema_version") != 1:
            continue
        leg = row["leg"]
        planned = bool(row["planned_stance"])
        if planned:
            if leg in active:
                spells[leg].append(active.pop(leg))
            continue
        duty = float(row["duty"])
        phase = float(row["phase"])
        tau = swing_tau(phase, duty)
        if leg not in active:
            active[leg] = {
                "start_s": row["time_s"],
                "samples": 0,
                "hold_samples": 0,
                "early_hold_samples": 0,
                "early_samples": 0,
                "unloaded": False,
                "early_touchdown": False,
            }
        spell = active[leg]
        spell["samples"] += 1
        if row.get("hold_stance"):
            spell["hold_samples"] += 1
            if tau < 0.25:
                spell["early_hold_samples"] += 1
        if tau < 0.25:
            spell["early_samples"] += 1
            early_swing_samples[leg] += 1
            if row.get("hold_stance"):
                early_hold_samples[leg] += 1
        raw = bool(row.get("raw_contact"))
        if not raw and not spell["unloaded"]:
            spell["unloaded"] = True
        elif spell["unloaded"] and raw and tau < 0.75 and not spell["early_touchdown"]:
            spell["early_touchdown"] = True
            early_touchdowns[leg] += 1
    for leg, spell in active.items():
        spells[leg].append(spell)

    out = {}
    for leg in range(6):
        leg_spells = spells.get(leg, [])
        n = len(leg_spells) or 1
        hold_spells = sum(1 for s in leg_spells if s["hold_samples"] > 0)
        early_n = early_swing_samples[leg]
        out[leg] = {
            "capacity_spells": len(leg_spells),
            "gait_hold_spell_fraction": hold_spells / n if leg_spells else None,
            "early_swing_hold_fraction": (
                early_hold_samples[leg] / early_n if early_n else None
            ),
            "early_touchdown_spell_count": early_touchdowns[leg],
            "early_touchdown_spell_fraction": (
                early_touchdowns[leg] / len(leg_spells) if leg_spells else None
            ),
        }
    return out


def physics_mid_spell(traces_path: Path) -> dict:
    """Pair reach+physics like analyze_foot_physics; summarize mid-swing."""
    active = False
    pending = {}
    by_leg = defaultdict(list)
    for line in traces_path.open():
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            continue
        kind = row.get("kind")
        if kind == "walk_capacity_window":
            active = row.get("phase") == "begin"
            pending.clear()
            continue
        if not active:
            continue
        if kind == "foothold_reach_trace":
            pending[row["leg"]] = row
            continue
        if kind != "foot_physics_trace":
            continue
        for foot in row.get("legs", []):
            leg = foot["leg"]
            controller = pending.get(leg)
            if controller is None or controller.get("planned_stance"):
                continue
            tau = controller.get("swing_tau_raw")
            if tau is None or not (0.25 <= tau < 0.75):
                continue
            clearance = foot.get("plane_clearance_m")
            impulse = foot.get("normal_impulse_ns")
            if clearance is None or impulse is None:
                continue
            by_leg[leg].append(
                {
                    "clearance": clearance,
                    "impulse": impulse,
                    "contact": bool(foot.get("manifold_contact")),
                }
            )
        pending.clear()
    out = {}
    for leg in range(6):
        rows = by_leg.get(leg, [])
        out[leg] = {
            "mid_swing_samples": len(rows),
            "mid_manifold_contact_fraction": mean([float(r["contact"]) for r in rows]),
            "mid_clearance_mean_m": mean([r["clearance"] for r in rows]),
            "mid_impulse_mean_ns": mean([r["impulse"] for r in rows]),
        }
    return out


def pair_summary(leg_stats: dict, legs: tuple[int, int]) -> dict:
    merged_events = []
    for leg in legs:
        merged_events.extend(leg_stats[leg]["events_raw"])
    base = summarize_events(merged_events)
    early_hold = []
    early_td = []
    gait_hold = []
    for leg in legs:
        overlay = leg_stats[leg]["capacity_overlay"]
        if overlay["early_swing_hold_fraction"] is not None:
            early_hold.append(overlay["early_swing_hold_fraction"])
        if overlay["early_touchdown_spell_fraction"] is not None:
            early_td.append(overlay["early_touchdown_spell_fraction"])
        if overlay["gait_hold_spell_fraction"] is not None:
            gait_hold.append(overlay["gait_hold_spell_fraction"])
    base["early_swing_hold_fraction_mean"] = mean(early_hold)
    base["early_touchdown_spell_fraction_mean"] = mean(early_td)
    base["gait_hold_spell_fraction_mean"] = mean(gait_hold)
    return base


def warrant_for_pair(summary: dict) -> dict:
    never = summary.get("completed_without_contact_loss_fraction")
    recontact = summary.get("complete_with_recontact_fraction")
    hold = summary.get("early_swing_hold_fraction_mean")
    reasons = []
    if never is not None and never >= 0.20:
        reasons.append("completed_without_contact_loss>=20%")
    if recontact is not None and recontact >= 0.25:
        reasons.append("complete_with_recontact>=25%")
    if hold is not None and hold >= 0.15:
        reasons.append("early_swing_hold_fraction>=15%")
    return {"fired": bool(reasons), "reasons": reasons}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--metrics", type=Path, required=True)
    parser.add_argument("--traces", type=Path, required=True)
    parser.add_argument("--case", default=None)
    args = parser.parse_args()

    metrics = load_metrics(args.metrics)
    events = extract_swing_events(metrics)
    overlays = capacity_spell_overlays(args.traces)
    physics = physics_mid_spell(args.traces)
    metrics_body = metrics.get("metrics") if isinstance(metrics.get("metrics"), dict) else metrics

    case = args.case or metrics.get("case") or metrics.get("name") or args.metrics.stem
    leg_stats = {}
    for leg in range(6):
        leg_events = [e for e in events if e["leg"] == leg]
        leg_stats[leg] = {
            "events_raw": leg_events,
            "events": summarize_events(leg_events),
            "capacity_overlay": overlays[leg],
            "physics_mid": physics[leg],
        }

    pairs = {}
    warrants = {}
    for name, legs in PAIRS.items():
        pairs[name] = pair_summary(leg_stats, legs)
        # Drop raw event lists from published pair view (already in summarize).
        warrants[name] = warrant_for_pair(pairs[name])

    # Limiting pairs by case direction.
    limiting = []
    if "forward" in str(case):
        limiting.append(("rear", warrants["rear"]))
        limiting.append(("middle", warrants["middle"]))
    if "reverse" in str(case):
        limiting.append(("front", warrants["front"]))
        limiting.append(("middle", warrants["middle"]))
    if not limiting:
        limiting = [(n, warrants[n]) for n in PAIRS]

    report = {
        "schema_version": 1,
        "kind": "swing_transfer_census",
        "case": case,
        "metrics_path": str(args.metrics),
        "traces_path": str(args.traces),
        "passed": metrics.get("passed"),
        "net_horizontal_distance_m": metrics_body.get("net_horizontal_distance_m"),
        "solver_held_steps": metrics_body.get("solver_held_steps"),
        "overall_events": summarize_events(events),
        "legs": {
            str(leg): {
                "events": leg_stats[leg]["events"],
                "capacity_overlay": leg_stats[leg]["capacity_overlay"],
                "physics_mid": leg_stats[leg]["physics_mid"],
            }
            for leg in range(6)
        },
        "pairs": pairs,
        "warrants": warrants,
        "limiting_pair_warrants": [
            {"pair": name, **payload} for name, payload in limiting
        ],
        "any_limiting_warrant": any(payload["fired"] for _, payload in limiting),
    }
    json.dump(report, sys.stdout, indent=2, allow_nan=False)
    sys.stdout.write("\n")


if __name__ == "__main__":
    main()
