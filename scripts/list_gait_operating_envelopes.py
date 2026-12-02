#!/usr/bin/env python3
"""Print the gait operating-envelope catalogue (observation-only).

Maps LOCOMOTION_ROADMAP §3 axes (speed, direction, yaw, cadence, height) to
in-tree harness points. Does not run simulations, enable flags, or promote
defaults.
"""

from __future__ import annotations

import argparse
import json
from typing import Any

# Keep ids stable: host tests assert on them.
ENVELOPE_POINTS: list[dict[str, Any]] = [
    {
        "id": "wave-slow-forward-clearance",
        "gait": "WAVE",
        "role": "slow_travel",
        "status": "seed",
        "axes": {
            "speed_mps": 0.05,
            "direction": "+X",
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_physics_sim_wave_slow_walk_foot_clearance.cpp",
        "case": "wave_slow_walk_foot_clearance",
        "margins": [
            "foot_tip_above_ground",
            "swing_contact_loss",
            "body_undershoot_limit",
        ],
        "limiting_leg": None,
        "limiting_mechanism": None,
        "notes": "Roadmap §3 WAVE slow/recovery seed (clearance).",
    },
    {
        "id": "wave-batch5-recovery-interruptions",
        "gait": "WAVE",
        "role": "recovery_interruption",
        "status": "seed",
        "axes": {
            "speed_mps": None,
            "direction": "diagonal|stop|reverse",
            "yaw_radps": 0.0,
            "cadence": "scenario",
            "body_height_m": 0.12,
        },
        "harness": "scripts/qualify_gait_handoffs.py",
        "case": "BATCH5_ROUTE_MATRIX",
        "margins": [
            "middle_clearance",
            "peak_penetration",
            "command_progress_ge_0_70",
            "interruption_ownership",
        ],
        "limiting_leg": None,
        "limiting_mechanism": None,
        "notes": "Opt-in measured-handoff stack; defaults remain off.",
    },
    {
        "id": "tripod-steady-forward-regression",
        "gait": "TRIPOD",
        "role": "steady_travel",
        "status": "seed",
        "axes": {
            "speed_mps": 0.08,
            "direction": "+X",
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_locomotion_regression_suite.cpp",
        "case": "steady_forward_walk",
        "margins": ["fault_free", "hold_bounds", "stride_progress", "tilt_retain"],
        "limiting_leg": None,
        "limiting_mechanism": None,
        "notes": "Roadmap §3 TRIPOD steady-travel seed.",
    },
    {
        "id": "tripod-slow-forward-clearance",
        "gait": "TRIPOD",
        "role": "slow_travel",
        "status": "seed",
        "axes": {
            "speed_mps": 0.06,
            "direction": "+X",
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_physics_sim_slow_fwd_walk_foot_clearance.cpp",
        "case": "slow_fwd_walk_foot_clearance",
        "margins": [
            "foot_tip_above_ground",
            "swing_contact_loss",
            "body_undershoot_limit",
        ],
        "limiting_leg": None,
        "limiting_mechanism": None,
        "notes": "Clearance at low TRIPOD speed.",
    },
    {
        "id": "tripod-forward-walk-distance",
        "gait": "TRIPOD",
        "role": "steady_travel_probe",
        "status": "seed",
        "axes": {
            "speed_mps": 0.20,
            "direction": "+X",
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": None,
        },
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "forward_walk",
        "margins": ["distance", "horizontal_speed", "body_height"],
        "limiting_leg": None,
        "limiting_mechanism": None,
        "notes": "Higher-speed TRIPOD probe; height from test config.",
    },
    {
        "id": "tripod-reverse-walk-distance",
        "gait": "TRIPOD",
        "role": "steady_travel",
        "status": "mapped",
        "axes": {
            "speed_mps": 0.20,
            "direction": "-X",
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": None,
        },
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "reverse_walk",
        "margins": ["distance", "horizontal_speed", "body_height"],
        "limiting_leg": None,
        "limiting_mechanism": None,
        "notes": "Direction-axis expansion: TRIPOD reverse catalogued from existing walk_distance.",
    },
    {
        "id": "tripod-yaw-positive-regression",
        "gait": "TRIPOD",
        "role": "yaw",
        "status": "mapped",
        "axes": {
            "speed_mps": 0.0,
            "direction": "spot",
            "yaw_radps": 0.45,
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_locomotion_regression_suite.cpp",
        "case": "turn_in_place",
        "margins": [
            "yaw_delta_abs_min_rad",
            "commanded_yaw_direction",
            "net_displacement_m_max",
            "path_length_m_max",
            "stride_count_min",
            "fault_free",
        ],
        "limiting_leg": None,
        "limiting_mechanism": "translation_and_path_bounds",
        "notes": (
            "Default-supported +yaw spot turn. Gates retain |Δψ| and sign; "
            "longer windows tip via rapid body rate / clearance "
            "(see test_physics_sim_turn_foot_clearance)."
        ),
    },
    {
        "id": "tripod-yaw-negative-regression",
        "gait": "TRIPOD",
        "role": "yaw",
        "status": "mapped",
        "axes": {
            "speed_mps": 0.0,
            "direction": "spot",
            "yaw_radps": -0.45,
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_locomotion_regression_suite.cpp",
        "case": "turn_in_place_negative",
        "margins": [
            "yaw_delta_abs_min_rad",
            "commanded_yaw_direction",
            "net_displacement_m_max",
            "path_length_m_max",
            "stride_count_min",
            "fault_free",
        ],
        "limiting_leg": None,
        "limiting_mechanism": "translation_and_path_bounds",
        "notes": (
            "Yaw-axis expansion: −yaw mirror of turn_in_place under the same "
            "default height/rate. Same retain bounds; limiting leg unset."
        ),
    },
    {
        "id": "ripple-mixed-transition-only",
        "gait": "RIPPLE",
        "role": "mixed_transition_snippet",
        "status": "inventory",
        "axes": {
            "speed_mps": 0.05,
            "direction": "oblique",
            "yaw_radps": 0.18,
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_locomotion_regression_suite.cpp",
        "case": "gait_transition_stability",
        "margins": ["fault_free", "multi_gait_segments"],
        "limiting_leg": None,
        "limiting_mechanism": None,
        "notes": "Not a fixed-gait RIPPLE envelope; listed so the gap is explicit.",
    },
]

AXES = ("speed", "direction", "yaw", "cadence", "height")
GAITS = ("WAVE", "TRIPOD", "RIPPLE")


def catalogue() -> dict[str, Any]:
    gaps = [
        {
            "axis": "cadence",
            "detail": "No harness varies stride rate independently of commanded speed.",
        },
        {
            "axis": "direction",
            "detail": "Strafe ±Y has no first-class envelope row for any gait.",
        },
        {
            "axis": "gait",
            "detail": "RIPPLE lacks fixed-gait slow/steady points outside mixed transitions.",
        },
        {
            "axis": "margins",
            "detail": "Limiting leg / mechanism are not retained per envelope point.",
        },
        {
            "axis": "boundary",
            "detail": "Intentional governor refusals outside the envelope are not catalogued.",
        },
    ]
    return {
        "schema_version": 1,
        "doc": "docs/GAIT_OPERATING_ENVELOPES.md",
        "roadmap": "docs/LOCOMOTION_ROADMAP.md#3-qualify-gaits-as-operating-envelopes",
        "defaults": "off",
        "physical": "deferred",
        "axes": list(AXES),
        "points": ENVELOPE_POINTS,
        "gaps": gaps,
        "next_axis_recommendation": "wave-height-retain-fields",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="Emit the full catalogue as JSON.")
    parser.add_argument("--gait", choices=GAITS, help="Filter points by gait.")
    parser.add_argument(
        "--axis",
        choices=AXES,
        help="Print gap notes for one axis (still lists matching points).",
    )
    parser.add_argument(
        "--status",
        choices=("seed", "mapped", "inventory"),
        help="Filter points by catalogue status.",
    )
    args = parser.parse_args()
    payload = catalogue()
    points = payload["points"]
    if args.gait:
        points = [row for row in points if row["gait"] == args.gait]
    if args.status:
        points = [row for row in points if row["status"] == args.status]
    if args.axis == "speed":
        points = [row for row in points if row["axes"].get("speed_mps") is not None]
    elif args.axis == "direction":
        points = [row for row in points if row["axes"].get("direction") is not None]
    elif args.axis == "yaw":
        points = [
            row
            for row in points
            if row["axes"].get("yaw_radps") is not None or row["role"] == "yaw"
        ]
    elif args.axis == "cadence":
        points = [row for row in points if row["axes"].get("cadence") is not None]
    elif args.axis == "height":
        points = [row for row in points if row["axes"].get("body_height_m") is not None]

    payload = {**payload, "points": points}
    if args.json:
        print(json.dumps(payload, indent=2, allow_nan=False))
        return 0

    print(f"# gait operating envelopes ({len(points)} points)")
    for row in points:
        axes = row["axes"]
        print(
            f"- {row['id']}: {row['gait']} {row['role']} [{row['status']}] "
            f"speed={axes.get('speed_mps')} dir={axes.get('direction')} "
            f"yaw={axes.get('yaw_radps')} h={axes.get('body_height_m')} "
            f"-> {row['case']}"
        )
    if args.axis:
        print(f"\n## gaps touching axis={args.axis}")
        for gap in catalogue()["gaps"]:
            if gap["axis"] in {args.axis, "gait", "margins", "boundary"}:
                print(f"- {gap['axis']}: {gap['detail']}")
    else:
        print("\n## gaps")
        for gap in payload["gaps"]:
            print(f"- {gap['axis']}: {gap['detail']}")
        print(f"\nnext_axis_recommendation: {payload['next_axis_recommendation']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
