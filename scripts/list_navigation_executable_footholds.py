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
    "max_yaw_radps": 0.45,
    "goal_tolerance_m": 0.05,
    "cross_track_tolerance_m": 0.02,
    "defaults_promoted": False,
    "release_ready": False,
    "source": "scripts/list_gait_operating_envelopes.py DEFAULT_PROFILE_STUB",
}

FIXTURES = [
    {
        "id": "StraightApproachProgress",
        "expected": "progress",
        "notes": "Nominal +vx straight approach inside envelope",
    },
    {
        "id": "SpeedClampAdjust",
        "expected": "adjust:speed_clamped_to_envelope",
        "notes": "Requested 0.50 m/s clamped to max_forward 0.20 m/s",
    },
    {
        "id": "GoalReachedStop",
        "expected": "stop:goal_reached",
        "notes": "Planar error inside goal tolerance",
    },
    {
        "id": "CancelStop",
        "expected": "stop:cancelled",
        "notes": "Cancel flag returns stop without motion",
    },
    {
        "id": "ReverseApproachProgress",
        "expected": "progress",
        "notes": "Nominal −vx straight reverse approach",
    },
    {
        "id": "OffAxisRejectStop",
        "expected": "stop:off_axis_goal",
        "notes": "Dominant cross-track rejected (no lateral correction yet)",
    },
    {
        "id": "OvershootStop",
        "expected": "stop:overshoot",
        "notes": "Along-track settled; cross-track remains",
    },
]

GAPS = [
    {
        "id": "live_navigation_manager_adapter",
        "detail": (
            "Wire Progress/Adjust/Stop into NavigationManager / nav.goto without "
            "changing production defaults (opt-in later)."
        ),
    },
    {
        "id": "turn_and_walk_and_lateral",
        "detail": (
            "Roadmap §6.1 next modes: turn-and-walk for longer goals, short "
            "lateral correction where the gait has verified control."
        ),
    },
    {
        "id": "terrain_footholds_and_tof",
        "detail": (
            "§6.2–6.3 terrain representation and foothold admission; matrix ToF "
            "authority deferred (MATRIX_TOF_TERRAIN_FUSION_PLAN)."
        ),
    },
    {
        "id": "physical_pilot",
        "detail": "Physical admission deferred with the supervised pilot.",
    },
]


def catalogue() -> dict[str, Any]:
    return {
        "schema_version": 1,
        "kind": "navigation_executable_footholds_catalogue",
        "doc": DOC,
        "roadmap": ROADMAP,
        "pointers_only": [NAV_CAMPAIGN, TOF_PLAN],
        "defaults": "off",
        "physical": "deferred",
        "sensor_authority": "deferred",
        "slice": "straight_approach_pure_interface",
        "module": {
            "header": "hexapod-server/include/control/nav_executable_motion.hpp",
            "source": "hexapod-server/src/control/nav_executable_motion.cpp",
            "host_test": "hexapod-server/tests/test_nav_executable_motion.cpp",
            "ctest_name": "nav_executable_motion",
        },
        "outcomes": ["progress", "adjust", "stop"],
        "envelope_seed": ENVELOPE_SEED,
        "fixtures": FIXTURES,
        "gaps": GAPS,
        "next_slice_recommendation": "opt-in-live-adapter-or-turn-and-walk-fixtures",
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
    print(f"envelope: {payload['envelope_seed']['gait']} "
          f"nominal={payload['envelope_seed']['nominal_forward_mps']} "
          f"max±X={payload['envelope_seed']['max_forward_mps']}")
    print("\n## fixtures")
    for row in payload["fixtures"]:
        print(f"- {row['id']}: {row['expected']}")
    print("\n## gaps")
    for row in payload["gaps"]:
        print(f"- {row['id']}")
    print(f"\nnext: {payload['next_slice_recommendation']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
