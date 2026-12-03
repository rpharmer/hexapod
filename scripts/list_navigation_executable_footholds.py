#!/usr/bin/env python3
"""Catalogue for roadmap §6.1 navigation ↔ executable body-motion fixtures.

Observation / host-fixture only. Defaults stay off. Physical and sensor/ToF
authority remain deferred.
"""

from __future__ import annotations

import argparse
import json
from typing import Any

DOC = "docs/NAVIGATION_EXECUTABLE_FOOTHOLDS.md"
TERRAIN_DOC = "docs/NAVIGATION_TERRAIN_OBSERVATIONS.md"
FOOTHOLD_ADMIT_DOC = "docs/NAVIGATION_TERRAIN_FOOTHOLD_ADMISSION.md"
RECOVERY_DOC = "docs/NAVIGATION_GAIT_OBSTACLE_RECOVERY.md"
LIVE_DOC = "docs/NAVIGATION_EXECUTABLE_LIVE_ADAPTER.md"
LIVE_TERRAIN_DOC = "docs/NAVIGATION_TERRAIN_LIVE_ADAPTER.md"
LIVE_OBSTACLE_DOC = "docs/NAVIGATION_OBSTACLE_LIVE_ADAPTER.md"
ROADMAP = "docs/LOCOMOTION_ROADMAP.md#6-coordinate-navigation-with-executable-footholds"
NAV_CAMPAIGN = "docs/NAVIGATION_INTERACTION_CAMPAIGN.md"
TOF_PLAN = "docs/MATRIX_TOF_TERRAIN_FUSION_PLAN.md"

ENVELOPE_SEED = {
    "name": "tripod_level_floor_seed_from_section3",
    "gait": "TRIPOD",
    "nominal_forward_mps": 0.08,
    "max_forward_mps": 0.20,
    "max_reverse_mps": 0.20,
    "max_strafe_mps": 0.05,
    "nominal_strafe_mps": 0.05,
    "max_yaw_radps": 0.45,
    "nominal_yaw_radps": 0.30,
    "goal_tolerance_m": 0.05,
    "cross_track_tolerance_m": 0.02,
    "yaw_tolerance_rad": 0.05,
    "long_goal_min_range_m": 0.25,
    "max_lateral_correction_m": 0.15,
    "defaults_promoted": False,
    "release_ready": False,
    "source": "scripts/list_gait_operating_envelopes.py DEFAULT_PROFILE_STUB",
}

STRAIGHT_FIXTURES = [
    {
        "id": "StraightApproachProgress",
        "mode": "straight",
        "expected": "progress",
        "notes": "Nominal +vx straight approach inside envelope",
    },
    {
        "id": "SpeedClampAdjust",
        "mode": "straight",
        "expected": "adjust:speed_clamped_to_envelope",
        "notes": "Requested 0.50 m/s clamped to max_forward 0.20 m/s",
    },
    {
        "id": "GoalReachedStop",
        "mode": "straight",
        "expected": "stop:goal_reached",
        "notes": "Planar error inside goal tolerance",
    },
    {
        "id": "CancelStop",
        "mode": "straight",
        "expected": "stop:cancelled",
        "notes": "Cancel flag returns stop without motion",
    },
    {
        "id": "ReverseApproachProgress",
        "mode": "straight",
        "expected": "progress",
        "notes": "Nominal −vx straight reverse approach",
    },
    {
        "id": "OffAxisRejectStop",
        "mode": "straight",
        "expected": "stop:off_axis_goal",
        "notes": "Dominant cross-track rejected (no lateral correction yet)",
    },
    {
        "id": "OvershootStop",
        "mode": "straight",
        "expected": "stop:overshoot",
        "notes": "Along-track settled; cross-track remains",
    },
]

TURN_AND_WALK_FIXTURES = [
    {
        "id": "TurnAndWalkTurnPhaseProgress",
        "mode": "turn_and_walk",
        "expected": "progress:turning",
        "notes": "Long diagonal goal; yaw-only toward path bearing",
    },
    {
        "id": "TurnAndWalkWalkPhaseProgress",
        "mode": "turn_and_walk",
        "expected": "progress:walking",
        "notes": "Heading pre-aligned; +vx along path",
    },
    {
        "id": "TurnAndWalkYawClampAdjust",
        "mode": "turn_and_walk",
        "expected": "adjust:yaw_rate_clamped_to_envelope",
        "notes": "Requested yaw 1.0 rad/s clamped to max 0.45",
    },
    {
        "id": "TurnAndWalkFinalYawSettle",
        "mode": "turn_and_walk",
        "expected": "progress:settling_yaw",
        "notes": "XY arrived; settle to goal.yaw",
    },
    {
        "id": "TurnAndWalkGoalReachedStop",
        "mode": "turn_and_walk",
        "expected": "stop:goal_reached",
        "notes": "XY and yaw within tolerance",
    },
    {
        "id": "TurnAndWalkYawUnavailableStop",
        "mode": "turn_and_walk",
        "expected": "stop:yaw_not_in_envelope",
        "notes": "max_yaw_radps=0 cannot turn to path",
    },
]

LATERAL_FIXTURES = [
    {
        "id": "LateralLeftProgress",
        "mode": "lateral_correction",
        "expected": "progress:strafing",
        "notes": "Short +Y at nominal strafe 0.05 m/s",
    },
    {
        "id": "LateralRightProgress",
        "mode": "lateral_correction",
        "expected": "progress:strafing",
        "notes": "Short −Y at nominal strafe",
    },
    {
        "id": "LateralSpeedClampAdjust",
        "mode": "lateral_correction",
        "expected": "adjust:speed_clamped_to_envelope",
        "notes": "Requested 0.20 m/s clamped to max_strafe 0.05",
    },
    {
        "id": "LateralGoalReachedStop",
        "mode": "lateral_correction",
        "expected": "stop:goal_reached",
        "notes": "Planar error inside goal tolerance",
    },
    {
        "id": "LateralRangeTooLongStop",
        "mode": "lateral_correction",
        "expected": "stop:lateral_out_of_scope",
        "notes": "0.30 m exceeds short-correction 0.15 m",
    },
    {
        "id": "LateralAlongTrackRejectStop",
        "mode": "lateral_correction",
        "expected": "stop:lateral_out_of_scope",
        "notes": "Dominant along-track rejected in lateral mode",
    },
    {
        "id": "LateralStrafeUnavailableStop",
        "mode": "lateral_correction",
        "expected": "stop:strafe_not_in_envelope",
        "notes": "max_strafe_mps=0",
    },
]

LIFECYCLE_FIXTURES = [
    {
        "id": "CancelStop",
        "mode": "straight",
        "expected": "stop:cancelled",
        "notes": "Straight cancel",
    },
    {
        "id": "LifecycleCancelTurnAndWalk",
        "mode": "turn_and_walk",
        "expected": "stop:cancelled",
        "notes": "Cancel mid turn-and-walk",
    },
    {
        "id": "LifecycleCancelLateral",
        "mode": "lateral_correction",
        "expected": "stop:cancelled",
        "notes": "Cancel mid lateral",
    },
    {
        "id": "LifecycleGoalReplacement",
        "mode": "lifecycle",
        "expected": "supersede:goal_replaced+progress:strafing",
        "notes": "evaluateLifecycle replaces active straight goal with lateral",
    },
    {
        "id": "LifecycleBlockedPlan",
        "mode": "lifecycle",
        "expected": "stop:plan_blocked",
        "notes": "plan_blocked refuses motion",
    },
    {
        "id": "LifecycleOvershootStraight",
        "mode": "straight",
        "expected": "stop:overshoot",
        "notes": "Along-track settled; cross-track remains",
    },
    {
        "id": "TurnAndWalkFinalYawSettle",
        "mode": "turn_and_walk",
        "expected": "progress:settling_yaw",
        "notes": "Final yaw settle after XY",
    },
    {
        "id": "LifecycleFinalSettlingComplete",
        "mode": "turn_and_walk",
        "expected": "stop:goal_reached",
        "notes": "XY+yaw inside tolerance after settle",
    },
]

TERRAIN_FIXTURES = [
    {
        "id": "PlaneKnown",
        "kind": "plane",
        "expected": "plane+fresh+match",
        "notes": "Flat floor ground estimate; sensor_authority false",
    },
    {
        "id": "SlopeChange",
        "kind": "slope",
        "expected": "slope+fresh+match",
        "notes": "z rises with +x",
    },
    {
        "id": "EdgeDrop",
        "kind": "edge",
        "expected": "edge+fresh+match",
        "notes": "Drop past edge_x_m",
    },
    {
        "id": "LowObstacle",
        "kind": "low_obstacle",
        "expected": "low_obstacle+fresh+match",
        "notes": "Local height bump on plane",
    },
    {
        "id": "MissingReturns",
        "kind": "missing_returns",
        "expected": "missing_returns+fresh+match",
        "notes": "Majority invalid samples → unknown space",
    },
    {
        "id": "StaleObservation",
        "kind": "plane",
        "expected": "stale+no_match",
        "notes": "Age beyond timeout; still no sensor authority",
    },
    {
        "id": "UnknownSpaceDominant",
        "kind": "missing_returns",
        "expected": "missing_returns+disagree_plane_ref",
        "notes": "High missing_fraction vs plane reference",
    },
]

FOOTHOLD_ADMISSION_FIXTURES = [
    {
        "id": "ModestHeightAdmit",
        "expected": "admit",
        "notes": "Modest Δz; reach/clearance/backup/contact ok; owner retains release",
    },
    {
        "id": "StopFallbackAdmit",
        "expected": "stop_fallback",
        "notes": "No backup but stop available",
    },
    {
        "id": "HeightTooLargeRefuse",
        "expected": "refuse:height_change_too_large",
        "notes": "Δz > 0.030 m modest limit",
    },
    {
        "id": "OutOfReachRefuse",
        "expected": "refuse:out_of_reach",
        "notes": "Negative reach margin",
    },
    {
        "id": "DescentClearanceRefuse",
        "expected": "refuse:descent_clearance_insufficient",
        "notes": "Clearance below minimum",
    },
    {
        "id": "NoBackupOrStopRefuse",
        "expected": "refuse:no_backup_or_stop",
        "notes": "Neither backup nor stop",
    },
    {
        "id": "ContactNotFreshRefuse",
        "expected": "refuse:contact_not_fresh",
        "notes": "Fresh contact confirmation required",
    },
    {
        "id": "MappedTouchdownDisagreeRefuse",
        "expected": "refuse:mapped_touchdown_disagree",
        "notes": "Map vs measured touchdown before sensor authority",
    },
    {
        "id": "TerrainUnknownRefuse",
        "expected": "refuse:terrain_unknown",
        "notes": "Missing/unknown terrain",
    },
    {
        "id": "SensorAuthorityRequestRefuse",
        "expected": "refuse:sensor_authority_forbidden",
        "notes": "sensor_authority stays false",
    },
]

GAIT_OBSTACLE_RECOVERY_FIXTURES = [
    {
        "id": "HoldTripodInHysteresisBand",
        "capability": "gait_choice",
        "expected": "hold:in_hysteresis_band",
        "notes": "Speed in (exit, enter) band holds current gait",
    },
    {
        "id": "EnterTripodFromWave",
        "capability": "gait_choice",
        "expected": "transition:speed_above_enter→TRIPOD",
        "notes": "Entry condition + stable ticks + safe support boundary",
    },
    {
        "id": "ExitTripodToWave",
        "capability": "gait_choice",
        "expected": "transition:speed_below_exit→WAVE",
        "notes": "Exit condition with hysteresis gap vs enter",
    },
    {
        "id": "RefuseRippleAutomatic",
        "capability": "gait_choice",
        "expected": "refuse:ripple_not_automatic",
        "notes": "RIPPLE fixed-gait breadth exists; never automatic",
    },
    {
        "id": "ChatterBlockedHold",
        "capability": "gait_choice",
        "expected": "hold:chatter_avoidance",
        "notes": "Unstable speed dwell blocks transition",
    },
    {
        "id": "UnsafeSupportBoundaryHold",
        "capability": "gait_choice",
        "expected": "hold:support_boundary_unsafe",
        "notes": "Handback only at safe support boundary",
    },
    {
        "id": "DirectTravelNoObstacleHold",
        "capability": "endpoint_replan",
        "expected": "hold:path_clear",
        "notes": "Direct travel when no obstacle",
    },
    {
        "id": "ReplanLateralOffsetProgress",
        "capability": "endpoint_replan",
        "expected": "replan:lateral_alternate_available",
        "notes": "Alternate endpoint within max_endpoint_shift_m",
    },
    {
        "id": "ReplanBeyondBoundStop",
        "capability": "endpoint_replan",
        "expected": "stop_fallback:replan_exceeds_bound",
        "notes": "Shift beyond bound → stop",
    },
    {
        "id": "OccupancyBlockedNoAlternateStop",
        "capability": "endpoint_replan",
        "expected": "stop_fallback:no_alternate_endpoint",
        "notes": "No clear alternate; stop available",
    },
    {
        "id": "RecoveryLateralProgress",
        "capability": "obstacle_recovery",
        "expected": "recover:recovery_offset_available",
        "notes": "Sideways correction inside offset/step bounds",
    },
    {
        "id": "RecoveryClearExitProgress",
        "capability": "obstacle_recovery",
        "expected": "hold:recovery_clear",
        "notes": "Exit condition: path clear → resume direct",
    },
    {
        "id": "RecoveryBoundExhaustedStop",
        "capability": "obstacle_recovery",
        "expected": "stop_fallback:recovery_bound_exhausted",
        "notes": "max_recovery_steps exhausted → stop",
    },
    {
        "id": "ObstacleNegotiateThenStopFallback",
        "capability": "obstacle_recovery",
        "expected": "stop_fallback:stop_available_fallback",
        "notes": "Offset beyond bound with stop available",
    },
]

HYSTERESIS_TABLE = {
    "enter_tripod_mps": 0.08,
    "exit_tripod_mps": 0.05,
    "min_stable_ticks": 3,
    "ripple_auto_allowed": False,
    "defaults_promoted": False,
    "source": "§3 DEFAULT_PROFILE_STUB observation speeds",
}

RECOVERY_LIMITS = {
    "max_endpoint_shift_m": 0.20,
    "max_recovery_offset_m": 0.15,
    "max_recovery_steps": 4,
    "goal_tolerance_m": 0.05,
    "defaults_promoted": False,
}

GAPS = [
    {
        "id": "live_obstacle_recovery_proposals",
        "detail": (
            "Opt-in §6.4 live gait-choice / obstacle-recovery proposals landed "
            "(default off; sensor_authority / live_authority false)."
        ),
    },
    {
        "id": "live_terrain_foothold_proposals",
        "detail": (
            "Opt-in §6.2–§6.3 live terrain observation + foothold-admission "
            "proposals landed (default off; sensor_authority false)."
        ),
    },
    {
        "id": "live_navigation_manager_adapter_followups",
        "detail": (
            "Opt-in nav.goto + nav.waypoints executable adapter landed (default off). "
            "Follow-ups: stacked PR merges."
        ),
    },
    {
        "id": "sensor_tof_authority",
        "detail": (
            "Matrix ToF / physical sensor authority deferred "
            "(MATRIX_TOF_TERRAIN_FUSION_PLAN)."
        ),
    },
    {
        "id": "physical_pilot",
        "detail": "Physical admission deferred with the supervised pilot.",
    },
]


def catalogue() -> dict[str, Any]:
    fixtures = (
        list(STRAIGHT_FIXTURES)
        + list(TURN_AND_WALK_FIXTURES)
        + list(LATERAL_FIXTURES)
        + list(LIFECYCLE_FIXTURES)
    )
    return {
        "schema_version": 1,
        "kind": "navigation_executable_footholds_catalogue",
        "doc": DOC,
        "terrain_doc": TERRAIN_DOC,
        "foothold_admit_doc": FOOTHOLD_ADMIT_DOC,
        "recovery_doc": RECOVERY_DOC,
        "live_doc": LIVE_DOC,
        "live_terrain_doc": LIVE_TERRAIN_DOC,
        "live_obstacle_doc": LIVE_OBSTACLE_DOC,
        "roadmap": ROADMAP,
        "pointers_only": [NAV_CAMPAIGN, TOF_PLAN],
        "defaults": "off",
        "physical": "deferred",
        "sensor_authority": "deferred",
        "slice": "section6_1_through_6_4_pure_fixtures",
        "pure_fixture_track": "complete",
        "live_adapter": "opt_in_default_off",
        "module": {
            "header": "hexapod-server/include/control/nav_executable_motion.hpp",
            "source": "hexapod-server/src/control/nav_executable_motion.cpp",
            "host_test": "hexapod-server/tests/test_nav_executable_motion.cpp",
            "ctest_name": "nav_executable_motion",
        },
        "terrain_module": {
            "header": "hexapod-server/include/control/nav_terrain_observation.hpp",
            "source": "hexapod-server/src/control/nav_terrain_observation.cpp",
            "host_test": "hexapod-server/tests/test_nav_terrain_observation.cpp",
            "ctest_name": "nav_terrain_observation",
        },
        "foothold_admit_module": {
            "header": "hexapod-server/include/control/nav_terrain_foothold_admission.hpp",
            "source": "hexapod-server/src/control/nav_terrain_foothold_admission.cpp",
            "host_test": "hexapod-server/tests/test_nav_terrain_foothold_admission.cpp",
            "ctest_name": "nav_terrain_foothold_admission",
        },
        "recovery_module": {
            "header": "hexapod-server/include/control/nav_gait_obstacle_recovery.hpp",
            "source": "hexapod-server/src/control/nav_gait_obstacle_recovery.cpp",
            "host_test": "hexapod-server/tests/test_nav_gait_obstacle_recovery.cpp",
            "ctest_name": "nav_gait_obstacle_recovery",
        },
        "live_module": {
            "header": "hexapod-server/include/control/nav_executable_live_adapter.hpp",
            "source": "hexapod-server/src/control/nav_executable_live_adapter.cpp",
            "host_test": "hexapod-server/tests/test_nav_executable_live_adapter.cpp",
            "ctest_name": "nav_executable_live_adapter",
            "env_flag": "HEXAPOD_NAV_EXECUTABLE_LIVE",
            "config_key": "Tuning.NavExecutableFootholdsLive",
            "defaults": "off",
        },
        "outcomes": ["progress", "adjust", "stop"],
        "modes": ["straight", "turn_and_walk", "lateral_correction"],
        "phases": ["none", "turning", "walking", "settling_yaw", "strafing"],
        "lifecycle_stops": ["cancelled", "goal_replaced", "plan_blocked", "overshoot", "goal_reached"],
        "terrain_kinds": [
            "plane",
            "slope",
            "edge",
            "low_obstacle",
            "missing_returns",
            "unknown",
        ],
        "gait_hysteresis_table": HYSTERESIS_TABLE,
        "recovery_limits": RECOVERY_LIMITS,
        "envelope_seed": ENVELOPE_SEED,
        "fixtures": fixtures,
        "straight_fixtures": STRAIGHT_FIXTURES,
        "turn_and_walk_fixtures": TURN_AND_WALK_FIXTURES,
        "lateral_fixtures": LATERAL_FIXTURES,
        "lifecycle_fixtures": LIFECYCLE_FIXTURES,
        "terrain_fixtures": TERRAIN_FIXTURES,
        "foothold_admission_fixtures": FOOTHOLD_ADMISSION_FIXTURES,
        "gait_obstacle_recovery_fixtures": GAIT_OBSTACLE_RECOVERY_FIXTURES,
        "gaps": GAPS,
        "next_slice_recommendation": (
            "stacked-pr-merges"
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="Emit full catalogue JSON.")
    args = parser.parse_args()
    payload = catalogue()
    if args.json:
        print(json.dumps(payload, indent=2))
        return 0
    print(f"doc: {payload['doc']}")
    print(f"slice: {payload['slice']}")
    print(f"defaults: {payload['defaults']}; physical: {payload['physical']}")
    print(
        f"envelope: {payload['envelope_seed']['gait']} "
        f"nominal={payload['envelope_seed']['nominal_forward_mps']} "
        f"max±X={payload['envelope_seed']['max_forward_mps']} "
        f"strafe={payload['envelope_seed']['max_strafe_mps']} "
        f"max_yaw={payload['envelope_seed']['max_yaw_radps']}"
    )
    print("\n## straight fixtures")
    for row in payload["straight_fixtures"]:
        print(f"- {row['id']}: {row['expected']}")
    print("\n## turn-and-walk fixtures")
    for row in payload["turn_and_walk_fixtures"]:
        print(f"- {row['id']}: {row['expected']}")
    print("\n## lateral fixtures")
    for row in payload["lateral_fixtures"]:
        print(f"- {row['id']}: {row['expected']}")
    print("\n## lifecycle fixtures")
    for row in payload["lifecycle_fixtures"]:
        print(f"- {row['id']}: {row['expected']}")
    print("\n## terrain fixtures (§6.2)")
    for row in payload["terrain_fixtures"]:
        print(f"- {row['id']}: {row['expected']}")
    print("\n## foothold admission fixtures (§6.3)")
    for row in payload["foothold_admission_fixtures"]:
        print(f"- {row['id']}: {row['expected']}")
    print("\n## gait / obstacle recovery fixtures (§6.4)")
    for row in payload["gait_obstacle_recovery_fixtures"]:
        print(f"- {row['id']}: {row['expected']}")
    print(
        "\nhysteresis: "
        f"enter={payload['gait_hysteresis_table']['enter_tripod_mps']} "
        f"exit={payload['gait_hysteresis_table']['exit_tripod_mps']} "
        f"dwell={payload['gait_hysteresis_table']['min_stable_ticks']}"
    )
    print(f"pure_fixture_track: {payload['pure_fixture_track']}")
    print("\n## gaps")
    for row in payload["gaps"]:
        print(f"- {row['id']}")
    print(f"\nnext: {payload['next_slice_recommendation']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
