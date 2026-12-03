#!/usr/bin/env python3
"""Print the staged simulation qualification catalogue (observation-only).

Maps LOCOMOTION_ROADMAP §2 screens to in-tree cases and harnesses. Does not
run simulations, enable flags, or promote defaults.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from list_gait_operating_envelopes import (  # noqa: E402
    CADENCE_ENVELOPE_MATRIX,
    DEFAULT_PROFILE_STUB,
    GOVERNOR_REFUSAL_ENVELOPE_MATRIX,
    INDEPENDENT_CADENCE_HOST_SWEEP,
    INDEPENDENT_CADENCE_SWEEP_BLOCKER,
    LIMITING_LEG_EVIDENCE,
    RIPPLE_BREADTH_ENVELOPE_MATRIX,
    RIPPLE_DIAGONAL_ENVELOPE_MATRIX,
    RIPPLE_SLOW_ENVELOPE_MATRIX,
    RIPPLE_YAW_ENVELOPE_MATRIX,
    ROLLBACK_PROFILE_STUB,
    WAVE_STRAFE_ENVELOPE_MATRIX,
    TRIPOD_DIAGONAL_ENVELOPE_MATRIX,
    TRIPOD_JOINT_RATE_ENVELOPE_MATRIX,
    TRIPOD_REVERSE_DIAGONAL_ENVELOPE_MATRIX,
    TRIPOD_STRAFE_ENVELOPE_MATRIX,
)
from qualify_gait_handoffs import (  # noqa: E402
    BATCH5_ROUTE_MATRIX,
    CASES,
    NEIGHBORING_CASES,
    SCREEN_CASES,
    TRIPOD_CONTENTION_CASES,
    TRIPOD_INTERRUPTION_CASES,
    TRIPOD_MIXED_CASES,
    WAVE_HEIGHT_CASES,
    WAVE_HEIGHT_ENVELOPE_MATRIX,
    WAVE_OPENING_INTERRUPTION_CASES,
)

# Static rows for harnesses outside qualify_gait_handoffs. Keep names aligned
# with test_locomotion_regression_suite.cpp buildCaseCatalog() and the unit
# fixtures cited in docs/QUALIFICATION_CATALOGUE.md.
REGRESSION_LEVEL_FLOOR = (
    "steady_forward_walk",
    "turn_in_place",
    "turn_in_place_negative",
    "gait_transition_stability",
    "aggressive_governor",
    "command_timeout_fallback",
    "low_support_walk",
)
REGRESSION_RELEASE = (
    "long_walk_contact_health",
    "long_walk_observability",
)
REGRESSION_SAFETY = (
    "tilt_safety_trip",
    "tilt_safety_immediate",
    "long_walk_injected_tilt_safety",
)
FAST_INVARIANT_FIXTURES = (
    "test_measured_handoff_coordinator",
    "test_qualify_handoff_verdicts",
    "test_tripod_support_exchange",
    "test_locomotion_feasibility",
    "test_native_bounded_lag_observation",
)

# Roadmap §2 disturbance-matrix depth — host fixture labels (development vs
# withheld stay distinct). Align with disturbance_matrix::FixtureId.
DISTURBANCE_DEVELOPMENT_CASES = (
    "FrictionLowDevelopment",
    "FrictionHighDevelopment",
    "ContactOrderSwapDevelopment",
    "MissingContactSamplesDevelopment",
    "DelayedObservationDevelopment",
    "ClockInterruptionDevelopment",
    "LinkInterruptionDevelopment",
    "SolverHoldDevelopment",
    "TouchdownTimingEarlyDevelopment",
    "HeightPerturbDevelopment",
)
DISTURBANCE_WITHHELD_CASES = (
    "FrictionExtremeWithheld",
    "ContactOrderChaosWithheld",
    "MissingSamplesBurstWithheld",
    "DelayedObservationLongWithheld",
    "ClockSkewCompoundWithheld",
    "LinkInterruptDuringExchangeWithheld",
)
DISTURBANCE_EXISTING_NEIGHBORS = sorted({
    name for name, meta in BATCH5_ROUTE_MATRIX.items() if meta.get("neighbor_ms")
} | {
    name for name in WAVE_HEIGHT_CASES if "fall" in name or "raised" in name
})

STAGES = (
    {
        "stage": "fast-invariants",
        "roadmap": "Fast invariants",
        "coverage": "partial",
        "question": "Do ownership, retain, path, verdict and feasibility fixtures execute the path under test?",
        "harness": "hexapod-server/tests (CTest / host Python)",
        "cases": list(FAST_INVARIANT_FIXTURES),
        "telemetry_notes": "Unit fixtures only; not lockstep UDP telemetry.",
        "gaps": [
            "No single catalogue for stale observation, failed commit, competing release and fault priority.",
        ],
    },
    {
        "stage": "controlled-replays",
        "roadmap": "Controlled replays",
        "coverage": "strong-handoff",
        "question": "Do focused WAVE↔TRIPOD routes keep digests, settings and interruption expectations?",
        "harness": "scripts/qualify_gait_handoffs.py",
        "cases": sorted({
            *BATCH5_ROUTE_MATRIX,
            *TRIPOD_MIXED_CASES,
            *TRIPOD_INTERRUPTION_CASES,
            *WAVE_OPENING_INTERRUPTION_CASES,
        }),
        "telemetry_notes": (
            "summary.json binaries_sha256 + settings + physics_sha256; "
            "foot_physics_trace; optional travel audit / motion shadow."
        ),
        "gaps": [
            "Short restored controller+estimator+plant suffixes remain rare.",
            "Model/solver revision and sensor timestamp rules are not explicit summary fields.",
        ],
    },
    {
        "stage": "level-floor-matrix",
        "roadmap": "Level-floor matrix",
        "coverage": "partial",
        "question": "Do stand/start/stop/travel/yaw/gait-change routes meet floor gates on the shared plant?",
        "harness": "test_locomotion_regression_suite + qualify height/contention",
        "cases": [
            *REGRESSION_LEVEL_FLOOR,
            *sorted(WAVE_HEIGHT_CASES),
            *TRIPOD_CONTENTION_CASES,
            *sorted(CASES),
            *sorted(SCREEN_CASES),
            *sorted(NEIGHBORING_CASES),
        ],
        "telemetry_notes": (
            "Regression: fault/holds/strides/tilt. Qualify: clearance, penetration, "
            "solver status, command_progress ≥70%."
        ),
        "gaps": [
            "Dedicated very-slow / idle-only rows remain thin; both-strafes, "
            "both-yaw and intentional refusal boundaries are catalogued under §3.",
            "Lateral drift and yaw error are not first-class qualify failures.",
        ],
    },
    {
        "stage": "disturbance-matrix",
        "roadmap": "Disturbance matrix",
        "coverage": "partial",
        "question": "Can timing, support and observation disturbances be attributed separately?",
        "harness": (
            "test_disturbance_matrix (host) + qualify timing neighbors / "
            "raised-support / height-fall"
        ),
        "cases": sorted({
            *DISTURBANCE_DEVELOPMENT_CASES,
            *DISTURBANCE_WITHHELD_CASES,
            *DISTURBANCE_EXISTING_NEIGHBORS,
        }),
        "development_cases": list(DISTURBANCE_DEVELOPMENT_CASES),
        "withheld_cases": list(DISTURBANCE_WITHHELD_CASES),
        "telemetry_notes": (
            "Host fixtures attribute friction / contact-order / missing samples / "
            "delayed observations / clock+link interrupts / solver holds. Qualify "
            "neighbors keep parent-route scoring. Development vs withheld stay "
            "distinct; withheld rows are not development gates."
        ),
        "gaps": [
            "Host fixtures are observation-only; lockstep UDP friction / contact-order "
            "plants are not yet wired as qualify --case rows.",
            "Compound multi-axis physical campaigns remain withheld.",
        ],
    },
    {
        "stage": "release-checks",
        "roadmap": "Release checks",
        "coverage": "partial",
        "question": "Do longer mixed routes and safety positives support a named profile decision?",
        "harness": "regression long-walk + qualify double-exchange / BATCH5",
        "cases": [
            *REGRESSION_RELEASE,
            *REGRESSION_SAFETY,
            "double-exchange",
            "wave-tripod-repeated-diagonal",
        ],
        "telemetry_notes": "Digests and swing scores; safety trip cases are fault-positive.",
        "gaps": [
            "No packaged repeated-host receipt or rollback profile artifact.",
            "Qualification tracing is not isolated as a release retain.",
        ],
    },
)


def catalogue():
    return {
        "schema_version": 1,
        "doc": "docs/QUALIFICATION_CATALOGUE.md",
        "roadmap": "docs/LOCOMOTION_ROADMAP.md#2-make-simulation-qualification-routine",
        "defaults": "off",
        "physical": "deferred",
        "stages": STAGES,
        "batch5_route_matrix": BATCH5_ROUTE_MATRIX,
        "wave_height_envelope_matrix": WAVE_HEIGHT_ENVELOPE_MATRIX,
        "tripod_joint_rate_envelope_matrix": TRIPOD_JOINT_RATE_ENVELOPE_MATRIX,
        "tripod_strafe_envelope_matrix": TRIPOD_STRAFE_ENVELOPE_MATRIX,
        "tripod_diagonal_envelope_matrix": TRIPOD_DIAGONAL_ENVELOPE_MATRIX,
        "tripod_reverse_diagonal_envelope_matrix": TRIPOD_REVERSE_DIAGONAL_ENVELOPE_MATRIX,
        "ripple_slow_envelope_matrix": RIPPLE_SLOW_ENVELOPE_MATRIX,
        "ripple_breadth_envelope_matrix": RIPPLE_BREADTH_ENVELOPE_MATRIX,
        "ripple_diagonal_envelope_matrix": RIPPLE_DIAGONAL_ENVELOPE_MATRIX,
        "ripple_yaw_envelope_matrix": RIPPLE_YAW_ENVELOPE_MATRIX,
        "wave_strafe_envelope_matrix": WAVE_STRAFE_ENVELOPE_MATRIX,
        "governor_refusal_envelope_matrix": GOVERNOR_REFUSAL_ENVELOPE_MATRIX,
        "limiting_leg_evidence": LIMITING_LEG_EVIDENCE,
        "cadence_envelope_matrix": CADENCE_ENVELOPE_MATRIX,
        "independent_cadence_sweep_blocker": INDEPENDENT_CADENCE_SWEEP_BLOCKER,
        "independent_cadence_host_sweep": INDEPENDENT_CADENCE_HOST_SWEEP,
        "default_profile_stub": DEFAULT_PROFILE_STUB,
        "rollback_profile_stub": ROLLBACK_PROFILE_STUB,
        "disturbance_development_cases": list(DISTURBANCE_DEVELOPMENT_CASES),
        "disturbance_withheld_cases": list(DISTURBANCE_WITHHELD_CASES),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="Emit the full catalogue as JSON.")
    parser.add_argument("--stage", choices=[row["stage"] for row in STAGES],
                        help="Print one staged screen only.")
    args = parser.parse_args()
    payload = catalogue()
    stages = payload["stages"]
    if args.stage:
        stages = [row for row in stages if row["stage"] == args.stage]
        payload = {**payload, "stages": stages}
    if args.json:
        print(json.dumps(payload, indent=2, allow_nan=False))
        return 0
    for row in stages:
        print(f"## {row['stage']} ({row['coverage']})")
        print(f"Roadmap: {row['roadmap']}")
        print(f"Question: {row['question']}")
        print(f"Harness: {row['harness']}")
        print(f"Cases ({len(row['cases'])}): {', '.join(row['cases'])}")
        print(f"Telemetry: {row['telemetry_notes']}")
        if row["gaps"]:
            print("Gaps:")
            for gap in row["gaps"]:
                print(f"  - {gap}")
        print()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
