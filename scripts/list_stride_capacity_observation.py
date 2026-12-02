#!/usr/bin/env python3
"""Print the §5 stride / capacity observation catalogue (observation-only).

Maps LOCOMOTION_ROADMAP §5 accounting categories to in-tree harness fields,
opt-in traces, and analyzers. Does not run simulations, enable flags, or
promote defaults.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]

# Protocol LegID order used by walk_distance arrays.
LEG_NAMES = ("R3", "L3", "R2", "L2", "R1", "L1")

# Aggregate fields now emitted by test_physics_sim_walk_distance --emit-metrics-json.
WALK_DISTANCE_STROKE_FIELDS = (
    "mean_loaded_stance_latched_length_m",
    "mean_loaded_stance_used_length_m",
    "mean_loaded_stance_commanded_sweep_mps",
    "mean_loaded_stance_pre_slew_sweep_mps",
    "mean_loaded_stance_measured_sweep_mps",
    "mean_loaded_stance_world_slip_mps",
    "mean_loaded_stance_tracking_error_m",
    "mean_loaded_stance_post_clamp_distortion_m",
    "loaded_stance_samples",
    "loaded_stance_slew_limited_samples",
    "loaded_stance_workspace_limited_samples",
    "loaded_stance_stroke_limited_samples",
    "loaded_stance_hold_samples",
    "limiting_leg_by_workspace_hits",
    "limiting_leg_name_by_workspace_hits",
    "max_liftoff_delay_samples",
    "maximum_servo_target_rate_radps",
    "maximum_servo_target_rate_by_joint_radps",
    "mean_gait_frequency_hz",
    "mean_governor_cadence_scale",
    "mean_body_forward_speed_mps",
)

# §5.1 accounting categories → existing observation surfaces.
ACCOUNTING_CATEGORIES: list[dict[str, Any]] = [
    {
        "id": "commanded_stroke",
        "detail": "Stroke latch / commanded loaded-stance sweep before plant use.",
        "fields": [
            "mean_loaded_stance_latched_length_m",
            "mean_loaded_stance_commanded_sweep_mps",
            "mean_loaded_stance_pre_slew_sweep_mps",
        ],
        "source": "walk_distance_metrics_json",
        "status": "available",
    },
    {
        "id": "useful_stroke",
        "detail": "Loaded-stance stroke actually used while planted (per-sample mean).",
        "fields": [
            "mean_loaded_stance_used_length_m",
            "mean_loaded_stance_measured_sweep_mps",
        ],
        "source": "walk_distance_metrics_json",
        "status": "available",
        "caveat": (
            "Per-sample mean, not completed-stride displacement; see capacity campaign "
            "Batch A1 interpretation."
        ),
    },
    {
        "id": "slip",
        "detail": "World-frame loaded-stance slip and tracking error.",
        "fields": [
            "mean_loaded_stance_world_slip_mps",
            "mean_loaded_stance_tracking_error_m",
            "mean_loaded_stance_post_clamp_distortion_m",
        ],
        "source": "walk_distance_metrics_json",
        "status": "available",
    },
    {
        "id": "unload_wait_settle",
        "detail": (
            "Time lost to delayed liftoff, hold-stance, and planned-swing contact."
        ),
        "fields": [
            "max_liftoff_delay_samples",
            "loaded_stance_hold_samples",
            "planned_swing_contact_samples",
            "planned_swing_samples",
        ],
        "source": "walk_distance_metrics_json",
        "status": "partial",
        "caveat": (
            "Sample counts / delays exist; a single unload+wait+settle time budget "
            "per completed stride is not yet fused."
        ),
    },
    {
        "id": "limiting_leg_mechanism",
        "detail": "Per-leg workspace / slew / stroke limit hits and workspace argmax leg.",
        "fields": [
            "loaded_stance_workspace_limited_samples",
            "loaded_stance_slew_limited_samples",
            "loaded_stance_stroke_limited_samples",
            "limiting_leg_by_workspace_hits",
            "limiting_leg_name_by_workspace_hits",
        ],
        "source": "walk_distance_metrics_json",
        "status": "available",
    },
    {
        "id": "limiting_joint_rate",
        "detail": "Controller target-rate peaks vs no-load cap (joint-type, not per-leg).",
        "fields": [
            "maximum_servo_target_rate_radps",
            "maximum_servo_target_rate_by_joint_radps",
            "servo_target_rate_above_no_load_samples",
        ],
        "source": "walk_distance_metrics_json",
        "status": "partial",
        "caveat": (
            "Target-rate saturation ≠ measured joint speed. Per-stride measured "
            "rate / torque limiting joints come from the completed-stride join when "
            "HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1 is also set."
        ),
    },
    {
        "id": "torque_headroom",
        "detail": "Simulated requested vs available torque (model provenance).",
        "fields": [
            "requested_torque_nm",
            "available_torque_nm",
            "applied_torque_nm",
            "saturated",
            "peak_requested_over_available",
            "torque_limiting_joint_name",
        ],
        "source": "opt_in_proximal_servo_capacity_trace",
        "status": "opt_in_available",
        "analyzer": "scripts/analyze_completed_strides.py",
        "flag": "HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1",
        "caveat": (
            "Whole-run envelope summary remains scripts/analyze_locomotion_capacity.py; "
            "per-stride torque limiting joint is joined inside analyze_completed_strides.py."
        ),
    },
    {
        "id": "completed_stride_events",
        "detail": (
            "Completed-stride table from planned-stance or debounced actual-contact "
            "liftoff→touchdown pairs: commanded vs useful/lateral stroke, unload/"
            "hold/settle times, slip tracking, workspace hits, peak joint rate, and "
            "optional servo-capacity torque limiting joint."
        ),
        "fields": [
            "commanded_stroke_xy_m",
            "measured_stroke_xy_m",
            "propulsion_stroke_m",
            "lateral_stroke_m",
            "useful_over_commanded",
            "unload_time_s",
            "wait_hold_time_s",
            "settle_time_s",
            "mean_tracking_error_xy_m",
            "workspace_hit_fraction",
            "planned_stance_fraction",
            "peak_joint_measured_rate_radps",
            "limiting_joint_name",
            "peak_requested_over_available",
            "torque_limiting_joint_name",
            "torque_saturation_fraction",
        ],
        "source": "opt_in_walk_capacity_trace",
        "status": "opt_in_available",
        "analyzer": "scripts/analyze_completed_strides.py",
        "flag": "HEXAPOD_WALK_CAPACITY_TRACE=1",
        "fixture": (
            "hexapod-server/tests/fixtures/walk_capacity_trace_completed_strides.jsonl"
        ),
        "caveat": (
            "Default boundary is planned_stance; --boundary actual_contact uses "
            "debounced raw_contact (or fused_load). Torque join needs "
            "HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1 in the same stream. "
            "Early-swing liftoff census remains scripts/analyze_swing_liftoff.py."
        ),
    },
    {
        "id": "limiter_ranking",
        "detail": (
            "Rank limit-time (workspace / hold / unload / settle / slew / stroke) "
            "and secondary lost-stroke boards from completed-stride and/or "
            "walk_distance metrics; propose one opt-in sim intervention candidate."
        ),
        "fields": [
            "ranked_limit_time",
            "ranked_lost_stroke",
            "primary_limiter",
            "intervention_candidate",
        ],
        "source": "stride_limiter_ranking",
        "status": "opt_in_available",
        "analyzer": "scripts/rank_stride_limiters.py",
        "caveat": (
            "Physical supply deferred and excluded. Candidate uses existing "
            "HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN under opt-in only; defaults stay off."
        ),
    },
]

SCREENS: list[dict[str, Any]] = [
    {
        "id": "walk_distance_forward_metrics",
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "forward_walk",
        "profile_point": "tripod-forward-walk-distance",
        "command": (
            "cd hexapod-server && cmake --build --preset tests -j2 "
            "--target test_physics_sim_walk_distance && "
            "HEXAPOD_WALK_TEST_CASE=forward_walk "
            "./build-tests/test_physics_sim_walk_distance "
            "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
            "--emit-metrics-json"
        ),
        "covers": [
            "commanded_stroke",
            "useful_stroke",
            "slip",
            "unload_wait_settle",
            "limiting_leg_mechanism",
            "limiting_joint_rate",
        ],
    },
    {
        "id": "walk_distance_reverse_metrics",
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "reverse_walk",
        "profile_point": "tripod-reverse-walk-distance",
        "command": (
            "HEXAPOD_WALK_TEST_CASE=reverse_walk "
            "./build-tests/test_physics_sim_walk_distance "
            "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
            "--emit-metrics-json"
        ),
        "covers": [
            "commanded_stroke",
            "useful_stroke",
            "slip",
            "limiting_leg_mechanism",
            "limiting_joint_rate",
        ],
    },
    {
        "id": "opt_in_capacity_trace",
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "forward_walk",
        "flag": "HEXAPOD_WALK_CAPACITY_TRACE=1",
        "analyzer": "scripts/analyze_swing_liftoff.py",
        "covers": ["unload_wait_settle"],
        "notes": "Early-swing first-quarter census; not the completed-stride table.",
    },
    {
        "id": "opt_in_completed_stride_table",
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "forward_walk",
        "flag": "HEXAPOD_WALK_CAPACITY_TRACE=1",
        "analyzer": "scripts/analyze_completed_strides.py",
        "fixture": (
            "hexapod-server/tests/fixtures/walk_capacity_trace_completed_strides.jsonl"
        ),
        "command": (
            "cd hexapod-server && cmake --build --preset tests -j2 "
            "--target test_physics_sim_walk_distance && "
            "HEXAPOD_WALK_CAPACITY_TRACE=1 HEXAPOD_WALK_TEST_CASE=forward_walk "
            "./build-tests/test_physics_sim_walk_distance "
            "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
            "--emit-metrics-json 2>/tmp/walk_capacity_trace.jsonl ; "
            "python3 ../scripts/analyze_completed_strides.py --summary-only "
            "</tmp/walk_capacity_trace.jsonl"
        ),
        "covers": [
            "completed_stride_events",
            "commanded_stroke",
            "useful_stroke",
            "slip",
            "unload_wait_settle",
            "limiting_joint_rate",
        ],
    },
    {
        "id": "opt_in_stride_servo_capacity_join",
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "forward_walk",
        "flag": (
            "HEXAPOD_WALK_CAPACITY_TRACE=1 "
            "HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1"
        ),
        "analyzer": "scripts/analyze_completed_strides.py",
        "fixture": (
            "hexapod-server/tests/fixtures/walk_capacity_trace_completed_strides.jsonl"
        ),
        "command": (
            "cd hexapod-server && cmake --build --preset tests -j2 "
            "--target test_physics_sim_walk_distance && "
            "HEXAPOD_WALK_CAPACITY_TRACE=1 HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1 "
            "HEXAPOD_WALK_TEST_CHILD_STDIO=1 HEXAPOD_WALK_TEST_CASE=forward_walk "
            "./build-tests/test_physics_sim_walk_distance "
            "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
            "--emit-metrics-json 2>/tmp/walk_stride_servo_join.jsonl ; "
            "python3 ../scripts/analyze_completed_strides.py --summary-only "
            "</tmp/walk_stride_servo_join.jsonl"
        ),
        "covers": [
            "completed_stride_events",
            "torque_headroom",
            "limiting_joint_rate",
        ],
        "notes": (
            "Joins servo-capacity samples onto completed strides by integrated "
            "walk_capacity_window time; rate limiter and torque limiter are separate fields."
        ),
    },
    {
        "id": "opt_in_actual_contact_boundary_strides",
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "forward_walk",
        "flag": "HEXAPOD_WALK_CAPACITY_TRACE=1",
        "analyzer": "scripts/analyze_completed_strides.py",
        "fixture": (
            "hexapod-server/tests/fixtures/walk_capacity_trace_completed_strides.jsonl"
        ),
        "command": (
            "cd hexapod-server && cmake --build --preset tests -j2 "
            "--target test_physics_sim_walk_distance && "
            "HEXAPOD_WALK_CAPACITY_TRACE=1 HEXAPOD_WALK_TEST_CASE=forward_walk "
            "./build-tests/test_physics_sim_walk_distance "
            "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
            "--emit-metrics-json 2>/tmp/walk_capacity_trace.jsonl ; "
            "python3 ../scripts/analyze_completed_strides.py "
            "--boundary compare --summary-only </tmp/walk_capacity_trace.jsonl"
        ),
        "covers": [
            "completed_stride_events",
            "commanded_stroke",
            "useful_stroke",
            "unload_wait_settle",
        ],
        "notes": (
            "Compares planned_stance vs debounced raw_contact boundaries "
            "(default min_airborne=3, min_contact=2)."
        ),
    },
    {
        "id": "opt_in_servo_capacity",
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "forward_walk",
        "flag": "HEXAPOD_PROXIMAL_TRACE_SERVO_CAPACITY=1",
        "analyzer": "scripts/analyze_locomotion_capacity.py",
        "covers": ["torque_headroom", "limiting_joint_rate"],
        "notes": "Whole-run torque envelope; per-stride join is opt_in_stride_servo_capacity_join.",
    },
    {
        "id": "opt_in_stride_limiter_ranking",
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "forward_walk",
        "analyzer": "scripts/rank_stride_limiters.py",
        "command": (
            "python3 scripts/rank_stride_limiters.py "
            "docs/contact-snapshots/completed-stride-table-forward-walk-20261202.json"
        ),
        "covers": ["limiter_ranking", "limiting_leg_mechanism", "useful_stroke"],
        "notes": (
            "Primary board is limit-time. First candidate "
            "tripod_forward_workspace_stance_shift_v0 uses "
            "HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN=1 on TRIPOD ±X (opt-in only)."
        ),
    },
    {
        "id": "opt_in_next_limiter_ab",
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "forward_walk+reverse_walk",
        "analyzer": "scripts/rank_stride_limiters.py",
        "fixture": (
            "docs/contact-snapshots/stride-next-limiter-ab-forward-reverse-20261202.json"
        ),
        "covers": ["limiter_ranking", "unload_wait_settle"],
        "notes": (
            "hold_wait→DISABLE_STABILITY_HOLDS diagnostic-only; "
            "unload_delay→SWING_UNLOAD_HOLD_SCREEN rejected; "
            "stroke_clamp has no dedicated lever."
        ),
    },
    {
        "id": "opt_in_sustained_clearance_ab",
        "harness": (
            "hexapod-server/tests/test_physics_sim_slow_fwd_walk_foot_clearance.cpp"
            "+test_physics_sim_walk_distance.cpp"
        ),
        "case": "slow_fwd_walk_foot_clearance+forward_walk+reverse_walk@1800",
        "flag": "HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN=1",
        "analyzer": "scripts/rank_stride_limiters.py",
        "fixture": (
            "docs/contact-snapshots/"
            "stride-sustained-clearance-ab-stance-shift-20261202.json"
        ),
        "covers": ["useful_stroke", "limiter_ranking"],
        "notes": (
            "Workspace stance-shift sustained/clearance retain: keep opt-in only; "
            "tip soft −0.62 mm; WAVE screens still forbidden."
        ),
    },
]

GAPS = [
    {
        "id": "physical_supply",
        "detail": "Physical supply sag / current / thermal remain deferred with physical work.",
    },
    {
        "id": "stance_shift_wave_risk",
        "detail": (
            "HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN remains default-off; prior WAVE A19 "
            "abort means the candidate must not be enabled on WAVE screens or promoted."
        ),
    },
]


def catalogue() -> dict[str, Any]:
    # Import lazily so the catalogue module stays importable without the ranker path hacks.
    import rank_stride_limiters as ranker  # noqa: WPS433

    return {
        "schema_version": 1,
        "doc": "docs/STRIDE_CAPACITY_OBSERVATION.md",
        "roadmap": "docs/LOCOMOTION_ROADMAP.md#5-improve-stride-speed-and-endurance-within-the-envelope",
        "campaign": "docs/LOCOMOTION_PROGRESS_CAPACITY_CAMPAIGN.md",
        "defaults": "off",
        "physical": "deferred",
        "leg_names": list(LEG_NAMES),
        "walk_distance_stroke_fields": list(WALK_DISTANCE_STROKE_FIELDS),
        "accounting_categories": ACCOUNTING_CATEGORIES,
        "screens": SCREENS,
        "gaps": GAPS,
        "intervention_candidate_v0": ranker.INTERVENTION_CANDIDATE_V0,
        "next_limiter_candidates": list(ranker.NEXT_LIMITER_CANDIDATES),
        "workspace_candidate_broader_score": dict(
            ranker.WORKSPACE_CANDIDATE_BROADER_SCORE
        ),
        "workspace_candidate_sustained_clearance_score": dict(
            ranker.WORKSPACE_CANDIDATE_SUSTAINED_CLEARANCE_SCORE
        ),
        "next_slice_recommendation": (
            "physical-supply-deferred-keep-workspace-stance-shift-opt-in-frozen"
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="Emit full catalogue JSON.")
    parser.add_argument(
        "--category",
        choices=[row["id"] for row in ACCOUNTING_CATEGORIES],
        help="Print one accounting category.",
    )
    parser.add_argument(
        "--screen",
        choices=[row["id"] for row in SCREENS],
        help="Print one observation screen.",
    )
    args = parser.parse_args()
    payload = catalogue()
    if args.category:
        row = next(item for item in ACCOUNTING_CATEGORIES if item["id"] == args.category)
        if args.json:
            print(json.dumps(row, indent=2, allow_nan=False))
        else:
            print(f"# category {row['id']} [{row['status']}]")
            print(row["detail"])
            print("fields:", ", ".join(row["fields"]))
            print("source:", row["source"])
            if row.get("caveat"):
                print("caveat:", row["caveat"])
            if row.get("flag"):
                print("flag:", row["flag"])
            if row.get("analyzer"):
                print("analyzer:", row["analyzer"])
        return 0
    if args.screen:
        row = next(item for item in SCREENS if item["id"] == args.screen)
        if args.json:
            print(json.dumps(row, indent=2, allow_nan=False))
        else:
            print(f"# screen {row['id']}")
            for key in ("harness", "case", "flag", "analyzer", "command"):
                if key in row:
                    print(f"{key}:", row[key])
            print("covers:", ", ".join(row["covers"]))
        return 0
    if args.json:
        print(json.dumps(payload, indent=2, allow_nan=False))
        return 0

    print("# stride capacity observation (§5)")
    print("defaults:", payload["defaults"])
    print("physical:", payload["physical"])
    print("walk_distance_stroke_fields:", len(WALK_DISTANCE_STROKE_FIELDS))
    print("\n## accounting categories")
    for row in ACCOUNTING_CATEGORIES:
        print(f"- {row['id']} [{row['status']}]: {row['detail']}")
    print("\n## screens")
    for row in SCREENS:
        print(f"- {row['id']}: covers={','.join(row['covers'])}")
    print("\n## gaps")
    for row in GAPS:
        print(f"- {row['id']}: {row['detail']}")
    print(f"\nnext_slice_recommendation: {payload['next_slice_recommendation']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
