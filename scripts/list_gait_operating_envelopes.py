#!/usr/bin/env python3
"""Print the gait operating-envelope catalogue (observation-only).

Maps LOCOMOTION_ROADMAP §3 axes (speed, direction, yaw, cadence, height) to
in-tree harness points. Does not run simulations, enable flags, or promote
defaults.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from qualify_gait_handoffs import (  # noqa: E402
    WAVE_HEIGHT_ENVELOPE_MATRIX,
    WAVE_HEIGHT_ENVELOPE_RETAINS,
)

# Physics-sim WAVE slow height retain keys (test_limits / metrics JSON).
WAVE_SLOW_HEIGHT_RETAINS = (
    "commanded_body_height_m",
    "max_body_undershoot_m",
    "min_foot_tip_world_z_m",
    "swing_contact_loss",
)

# Focused §3 screen: TRIPOD steady travel at 0.20 m/s scored for joint-rate
# margins against the MG996R no-load cap (kServoNoLoadSpeedRadPerSec ≈ 7.48).
# Metrics come from test_physics_sim_walk_distance JSON emits.
TRIPOD_JOINT_RATE_NO_LOAD_RADPS = 7.479982508547127
TRIPOD_JOINT_RATE_ENVELOPE_MATRIX = {
    "forward_walk": {
        "speed_mps": 0.20,
        "direction": "+X",
        "role": "steady_travel_joint_rate",
    },
    "reverse_walk": {
        "speed_mps": 0.20,
        "direction": "-X",
        "role": "steady_travel_joint_rate",
    },
}
TRIPOD_JOINT_RATE_ENVELOPE_RETAINS = (
    "maximum_servo_target_rate_radps",
    "maximum_servo_target_rate_by_joint_radps",
    "servo_target_rate_above_no_load_samples",
    "servo_target_rate_samples",
)
TRIPOD_JOINT_RATE_ROUTE_RETAINS = (
    "distance",
    "horizontal_speed",
    "body_height",
)

# Focused §3 screen: TRIPOD ±Y strafe via motion_performance compass cases
# (body-frame heading ±π/2 at 0.05 m/s). Lateral walk gates + FK clearance.
TRIPOD_STRAFE_ENVELOPE_MATRIX = {
    "compass_strafe_left": {
        "speed_mps": 0.05,
        "direction": "+Y",
        "heading_rad": 1.5707963267948966,
        "role": "strafe",
    },
    "compass_strafe_right": {
        "speed_mps": 0.05,
        "direction": "-Y",
        "heading_rad": -1.5707963267948966,
        "role": "strafe",
    },
}
TRIPOD_STRAFE_ENVELOPE_RETAINS = (
    "max_commanded_tracking_error_m",
    "max_contact_anchor_max_drift_m",
    "max_contact_tracking_error_m",
    "min_fk_foot_tip_world_z_m",
    "fault_free",
)

# Focused §3 screen: TRIPOD forward-diagonal compass (±π/4) at 0.05 m/s.
# Shares the motion_performance lateral/diagonal gate profile with ±Y strafe.
TRIPOD_DIAGONAL_ENVELOPE_MATRIX = {
    "compass_diag_fwd_left": {
        "speed_mps": 0.05,
        "direction": "+X+Y",
        "heading_rad": 0.7853981633974483,
        "role": "diagonal",
    },
    "compass_diag_fwd_right": {
        "speed_mps": 0.05,
        "direction": "+X-Y",
        "heading_rad": -0.7853981633974483,
        "role": "diagonal",
    },
}
TRIPOD_DIAGONAL_ENVELOPE_RETAINS = (
    "max_commanded_tracking_error_m",
    "max_contact_anchor_max_drift_m",
    "max_contact_tracking_error_m",
    "min_fk_foot_tip_world_z_m",
    "fault_free",
)

# Focused §3 screen: TRIPOD reverse-diagonal compass (±3π/4) at 0.05 m/s.
# Sibling of forward-diagonal; same lateral/diagonal gate profile.
TRIPOD_REVERSE_DIAGONAL_ENVELOPE_MATRIX = {
    "compass_diag_rev_left": {
        "speed_mps": 0.05,
        "direction": "-X+Y",
        "heading_rad": 2.356194490192345,
        "role": "reverse_diagonal",
    },
    "compass_diag_rev_right": {
        "speed_mps": 0.05,
        "direction": "-X-Y",
        "heading_rad": -2.356194490192345,
        "role": "reverse_diagonal",
    },
}
TRIPOD_REVERSE_DIAGONAL_ENVELOPE_RETAINS = (
    "max_commanded_tracking_error_m",
    "max_contact_anchor_max_drift_m",
    "max_contact_tracking_error_m",
    "min_fk_foot_tip_world_z_m",
    "fault_free",
)

# Focused §3 seed: fixed-gait RIPPLE slow forward via motion_performance
# gait_compare_ripple (0.06 m/s, +X, height 0.14 m). Forward-like gates.
RIPPLE_SLOW_ENVELOPE_MATRIX = {
    "gait_compare_ripple": {
        "speed_mps": 0.06,
        "direction": "+X",
        "role": "slow_travel",
        "body_height_m": 0.14,
    },
}
RIPPLE_SLOW_ENVELOPE_RETAINS = (
    "max_commanded_tracking_error_m",
    "max_contact_anchor_max_drift_m",
    "max_contact_tracking_error_m",
    "min_fk_foot_tip_world_z_m",
    "fault_free",
)

# Focused §3 screen: fixed-gait RIPPLE breadth beyond the slow +X seed.
# Reverse @ 0.06 m/s (forward-like gates); ±Y strafe @ 0.05 m/s (lateral gates).
# Not a default profile or automatic-transition claim.
RIPPLE_BREADTH_ENVELOPE_MATRIX = {
    "compass_ripple_backward": {
        "speed_mps": 0.06,
        "direction": "-X",
        "heading_rad": 3.141592653589793,
        "role": "slow_reverse",
        "body_height_m": 0.14,
        "gate_profile": "forward_like",
    },
    "compass_ripple_strafe_left": {
        "speed_mps": 0.05,
        "direction": "+Y",
        "heading_rad": 1.5707963267948966,
        "role": "strafe",
        "body_height_m": 0.14,
        "gate_profile": "lateral",
    },
    "compass_ripple_strafe_right": {
        "speed_mps": 0.05,
        "direction": "-Y",
        "heading_rad": -1.5707963267948966,
        "role": "strafe",
        "body_height_m": 0.14,
        "gate_profile": "lateral",
    },
}
RIPPLE_BREADTH_ENVELOPE_RETAINS = (
    "max_commanded_tracking_error_m",
    "max_contact_anchor_max_drift_m",
    "max_contact_tracking_error_m",
    "min_fk_foot_tip_world_z_m",
    "fault_free",
)

# Focused §3 screen: fixed-gait RIPPLE diagonals (±π/4, ±3π/4) at 0.05 m/s.
# Not a default profile or automatic-transition claim.
RIPPLE_DIAGONAL_ENVELOPE_MATRIX = {
    "compass_ripple_diag_fwd_left": {
        "speed_mps": 0.05,
        "direction": "+X+Y",
        "heading_rad": 0.7853981633974483,
        "role": "diagonal",
        "body_height_m": 0.14,
    },
    "compass_ripple_diag_fwd_right": {
        "speed_mps": 0.05,
        "direction": "+X-Y",
        "heading_rad": -0.7853981633974483,
        "role": "diagonal",
        "body_height_m": 0.14,
    },
    "compass_ripple_diag_rev_left": {
        "speed_mps": 0.05,
        "direction": "-X+Y",
        "heading_rad": 2.356194490192345,
        "role": "reverse_diagonal",
        "body_height_m": 0.14,
    },
    "compass_ripple_diag_rev_right": {
        "speed_mps": 0.05,
        "direction": "-X-Y",
        "heading_rad": -2.356194490192345,
        "role": "reverse_diagonal",
        "body_height_m": 0.14,
    },
}
RIPPLE_DIAGONAL_ENVELOPE_RETAINS = (
    "max_commanded_tracking_error_m",
    "max_contact_anchor_max_drift_m",
    "max_contact_tracking_error_m",
    "min_fk_foot_tip_world_z_m",
    "fault_free",
)

# Focused §3 screen: fixed-gait RIPPLE spot ±yaw at 0.45 rad/s (regression).
# Same retain bounds as TRIPOD turn_in_place; still not default/auto.
RIPPLE_YAW_ENVELOPE_MATRIX = {
    "ripple_turn_in_place": {
        "yaw_radps": 0.45,
        "role": "spot_yaw",
        "body_height_m": 0.14,
    },
    "ripple_turn_in_place_negative": {
        "yaw_radps": -0.45,
        "role": "spot_yaw",
        "body_height_m": 0.14,
    },
}
RIPPLE_YAW_ENVELOPE_RETAINS = (
    "yaw_delta_abs_min_rad",
    "commanded_yaw_direction",
    "net_displacement_m_max",
    "path_length_m_max",
    "stride_count_min",
    "fault_free",
)

# Focused §3 screen: fixed-gait WAVE ±Y strafe at 0.05 m/s (lateral gates).
# Complements WAVE slow/height seeds; not a default-profile promotion.
WAVE_STRAFE_ENVELOPE_MATRIX = {
    "compass_wave_strafe_left": {
        "speed_mps": 0.05,
        "direction": "+Y",
        "heading_rad": 1.5707963267948966,
        "role": "strafe",
        "body_height_m": 0.14,
    },
    "compass_wave_strafe_right": {
        "speed_mps": 0.05,
        "direction": "-Y",
        "heading_rad": -1.5707963267948966,
        "role": "strafe",
        "body_height_m": 0.14,
    },
}
WAVE_STRAFE_ENVELOPE_RETAINS = (
    "max_commanded_tracking_error_m",
    "max_contact_anchor_max_drift_m",
    "max_contact_tracking_error_m",
    "min_fk_foot_tip_world_z_m",
    "fault_free",
)

# Focused §3 screen: intentional refusals / attenuation outside the supported
# envelope (regression suite). Soft governor attenuation vs freshness hard stop.
GOVERNOR_REFUSAL_ENVELOPE_MATRIX = {
    "aggressive_governor": {
        "speed_mps": 0.28,
        "direction": "oblique",
        "heading_rad": 0.24,
        "role": "outside_envelope_attenuation",
        "refusal_kind": "soft_scale",
    },
    "command_timeout_fallback": {
        "speed_mps": None,
        "direction": "stale_intent",
        "heading_rad": None,
        "role": "freshness_refusal",
        "refusal_kind": "hard_timeout",
    },
}
GOVERNOR_REFUSAL_ATTENUATION_RETAINS = (
    "min_command_scale",
    "min_cadence_scale",
    "max_governed_speed_mps",
    "stride_count",
    "fault_free",
)
GOVERNOR_REFUSAL_TIMEOUT_RETAINS = (
    "COMMAND_TIMEOUT",
    "SAFE_IDLE",
    "first_fault_step",
    "path_length_m_max_after_fault",
    "net_displacement_m_max_after_fault",
)

# Protocol LegID order used by walk_distance / server arrays.
LIMITING_LEG_NAMES = ("R3", "L3", "R2", "L2", "R1", "L1")
# Evidence-backed limiting legs from walk_distance loaded-stance workspace hits
# (2026-12-02 Europe/London). Rate saturation remains plant-wide (all joints).
LIMITING_LEG_EVIDENCE = {
    "forward_walk": {
        "limiting_leg": 5,  # L1
        "limiting_leg_name": "L1",
        "mechanism": "workspace_reach",
        "workspace_limited_samples": [0, 0, 972, 934, 1072, 1152],
    },
    "reverse_walk": {
        "limiting_leg": 1,  # L3
        "limiting_leg_name": "L3",
        "mechanism": "workspace_reach",
        "workspace_limited_samples": [1072, 1163, 999, 914, 0, 0],
    },
}
LIMITING_LEG_ENVELOPE_RETAINS = (
    "limiting_leg_by_workspace_hits",
    "limiting_leg_name_by_workspace_hits",
    "loaded_stance_workspace_limited_samples",
    "loaded_stance_slew_limited_samples",
    "loaded_stance_stroke_limited_samples",
    "workspace_hit_reach_samples",
)

# Focused §3 cadence axis: default-supported cadence is speed-coupled via the
# scheduler law (not an independent stride-rate knob). Record observed Hz /
# cadence_scale at already-mapped default TRIPOD 0.20 m/s points, plus the
# outside-envelope governor-scaled boundary. Evidence 2026-12-02 Europe/London.
CADENCE_ENVELOPE_MATRIX = {
    "forward_walk": {
        "speed_mps": 0.20,
        "direction": "+X",
        "cadence_kind": "scheduler_default",
        "mean_gait_frequency_hz": 0.789904,
        "mean_governor_cadence_scale": 0.910845,
        "role": "default_supported_cadence",
    },
    "reverse_walk": {
        "speed_mps": 0.20,
        "direction": "-X",
        "cadence_kind": "scheduler_default",
        "mean_gait_frequency_hz": 0.789943,
        "mean_governor_cadence_scale": 0.910719,
        "role": "default_supported_cadence",
    },
    "aggressive_governor": {
        "speed_mps": 0.28,
        "direction": "oblique",
        "cadence_kind": "governor_scaled",
        "min_cadence_scale": 0.84996,
        "role": "outside_envelope_cadence_attenuation",
    },
}
CADENCE_DEFAULT_ENVELOPE_RETAINS = (
    "mean_gait_frequency_hz",
    "mean_governor_cadence_scale",
)
CADENCE_GOVERNOR_ENVELOPE_RETAINS = (
    "min_cadence_scale",
    "min_command_scale",
    "stride_count",
    "fault_free",
)

# Independent fixed-speed / varied-Hz plant sweep is blocked: production derives
# stride frequency from commanded speed_mag (buildTargetUnifiedGait) and has no
# independent Hz config/env knob. Live governor cadence_scale is severity-tied and
# also scales command, so achieved body speed is not held. Smallest safe
# substitute: host GaitScheduler probe forcing cadence_scale at fixed requested
# vx=0.20 m/s (test_gait_params::testIndependentCadenceScaleAtFixedSpeed).
# Evidence 2026-12-02 Europe/London.
INDEPENDENT_CADENCE_SWEEP_BLOCKER = {
    "plant_sweep_possible": False,
    "reason": (
        "No independent stride-frequency control knob: open-loop Hz comes from "
        "speed-coupled gait law; live governor cadence_scale co-moves with "
        "command_scale under severity, so fixed achieved speed across Hz is not "
        "holdable without new controls."
    ),
    "required_before_plant_sweep": (
        "Explicit cadence override (or decoupled cadence_scale) that leaves "
        "commanded/achieved planar speed unchanged under test."
    ),
    "substitute": "host_forced_cadence_scale_at_fixed_requested_speed",
}
INDEPENDENT_CADENCE_HOST_SWEEP = {
    "fixed_requested_speed_mps": 0.20,
    "direction": "+X",
    "gait": "TRIPOD",
    "harness": "hexapod-server/tests/test_gait_params.cpp",
    "case": "independent_cadence_host_sweep",
    "points": [
        {
            "cadence_scale": 1.0,
            "stride_phase_rate_hz": 0.965685,
        },
        {
            "cadence_scale": 0.85,
            "stride_phase_rate_hz": 0.820833,
        },
        {
            "cadence_scale": 0.60,
            "stride_phase_rate_hz": 0.579411,
        },
    ],
}
INDEPENDENT_CADENCE_HOST_RETAINS = (
    "fixed_requested_speed_mps",
    "cadence_scale",
    "stride_phase_rate_hz",
    "requested_vx_mps",
)

# Observation-only named default + rollback stubs derived from the current
# envelope inventory. Not a release profile: defaults stay off; no flag
# promotion; section3_readiness.default_profile_table_ready remains false.
DEFAULT_PROFILE_STUB = {
    "name": "level_floor_sim_candidate_v0",
    "status": "observation_stub",
    "defaults_promoted": False,
    "release_ready": False,
    "plant": "physics-sim / host fixtures",
    "primary_gait": "TRIPOD",
    "secondary_gait": "WAVE",
    "ripple_role": "fixed_gait_breadth_not_default",
    "body_height_m": 0.14,
    "cadence": "scheduler_default_speed_coupled",
    "supported": {
        "tripod_forward_speed_mps_nominal": 0.08,
        "tripod_forward_speed_mps_upper_mapped": 0.20,
        "tripod_reverse_speed_mps_upper_mapped": 0.20,
        "tripod_strafe_speed_mps": 0.05,
        "tripod_diagonal_speed_mps": 0.05,
        "tripod_reverse_diagonal_speed_mps": 0.05,
        "tripod_spot_yaw_radps": 0.45,
        "wave_slow_speed_mps": 0.05,
        "wave_strafe_speed_mps": 0.05,
        "wave_height_m_min": 0.110,
        "wave_height_m_nominal": 0.14,
        "wave_height_m_max": 0.155,
        "ripple_slow_speed_mps": 0.06,
        "ripple_reverse_speed_mps": 0.06,
        "ripple_strafe_speed_mps": 0.05,
        "ripple_diagonal_speed_mps": 0.05,
        "ripple_spot_yaw_radps": 0.45,
    },
    "known_limits": [
        "Independent plant cadence (fixed speed / varied Hz) blocked — no Hz knob.",
        "RIPPLE fixed-gait forward/reverse/strafe/diagonal/spot-yaw mapped; still not default or auto-transition.",
        "Limiting-leg retains exist only on TRIPOD 0.20 m/s ±X (L1 / L3).",
        "Strafe/diagonal mapped only at 0.05 m/s (TRIPOD/WAVE/RIPPLE); higher-speed open.",
        "Outside-envelope response is soft attenuation + freshness hard-stop only.",
        "0.20 m/s TRIPOD is an upper mapped joint-rate point, not the nominal default.",
    ],
    "envelope_point_ids": [
        "tripod-steady-forward-regression",
        "tripod-slow-forward-clearance",
        "tripod-forward-walk-distance",
        "tripod-reverse-walk-distance",
        "tripod-strafe-left-compass",
        "tripod-strafe-right-compass",
        "tripod-diagonal-fwd-left-compass",
        "tripod-diagonal-fwd-right-compass",
        "tripod-diagonal-rev-left-compass",
        "tripod-diagonal-rev-right-compass",
        "tripod-yaw-positive-regression",
        "tripod-yaw-negative-regression",
        "wave-slow-forward-clearance",
        "wave-height-level-qualify",
        "wave-height-rise-qualify",
        "wave-height-fall-qualify",
        "wave-batch5-recovery-interruptions",
        "wave-strafe-left-compass",
        "wave-strafe-right-compass",
        "ripple-slow-forward-compare",
        "ripple-slow-reverse-compass",
        "ripple-strafe-left-compass",
        "ripple-strafe-right-compass",
        "ripple-diagonal-fwd-left-compass",
        "ripple-diagonal-fwd-right-compass",
        "ripple-diagonal-rev-left-compass",
        "ripple-diagonal-rev-right-compass",
        "ripple-yaw-positive-regression",
        "ripple-yaw-negative-regression",
        "governor-refusal-aggressive-attenuation",
        "governor-refusal-command-timeout",
    ],
    "rollback_profile": "level_floor_sim_rollback_v0",
}
ROLLBACK_PROFILE_STUB = {
    "name": "level_floor_sim_rollback_v0",
    "status": "observation_stub",
    "defaults_promoted": False,
    "release_ready": False,
    "pointer_from": "level_floor_sim_candidate_v0",
    "primary_gait": "WAVE",
    "secondary_gait": "TRIPOD",
    "ripple_role": "excluded",
    "body_height_m": 0.14,
    "cadence": "scheduler_default_speed_coupled",
    "supported": {
        "wave_slow_speed_mps": 0.05,
        "tripod_forward_speed_mps_max": 0.06,
        "tripod_spot_yaw_radps": 0.0,
        "tripod_strafe_speed_mps": 0.0,
        "wave_height_m": 0.14,
    },
    "known_limits": [
        "Rollback excludes TRIPOD 0.20 m/s travel, ±Y strafe, spot yaw, and RIPPLE.",
        "WAVE height ladder variants stay opt-in qualify screens, not rollback admits.",
        "Still observation-only; does not flip runtime defaults.",
    ],
    "envelope_point_ids": [
        "wave-slow-forward-clearance",
        "tripod-slow-forward-clearance",
        "governor-refusal-command-timeout",
    ],
}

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
        "margins": list(WAVE_SLOW_HEIGHT_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "body_undershoot_and_foot_clearance",
        "notes": (
            "Default-supported WAVE height seed at 0.14 m. Retain keys match "
            "physics-sim test_limits / emitted metrics."
        ),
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
        "id": "wave-height-level-qualify",
        "gait": "WAVE",
        "role": "height_level",
        "status": "mapped",
        "axes": {
            "speed_mps": None,
            "direction": "handoff_route",
            "yaw_radps": 0.0,
            "cadence": "scenario",
            "body_height_m": WAVE_HEIGHT_ENVELOPE_MATRIX["wave-tripod-height-level"][
                "body_height_m"
            ],
        },
        "harness": "scripts/qualify_gait_handoffs.py",
        "case": "wave-tripod-height-level",
        "margins": [
            *WAVE_HEIGHT_ENVELOPE_RETAINS,
            "measured_tripod_return",
        ],
        "limiting_leg": None,
        "limiting_mechanism": "swing_clearance_and_penetration",
        "notes": (
            "WAVE height ladder level (0.120 m). Also requires measured TRIPOD "
            "return evidence on this route."
        ),
    },
    {
        "id": "wave-height-rise-qualify",
        "gait": "WAVE",
        "role": "height_rise",
        "status": "mapped",
        "axes": {
            "speed_mps": None,
            "direction": "handoff_route",
            "yaw_radps": 0.0,
            "cadence": "scenario",
            "body_height_m": WAVE_HEIGHT_ENVELOPE_MATRIX["wave-tripod-height-rise"][
                "body_height_m"
            ],
        },
        "harness": "scripts/qualify_gait_handoffs.py",
        "case": "wave-tripod-height-rise",
        "margins": list(WAVE_HEIGHT_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "swing_clearance_and_penetration",
        "notes": "WAVE height ladder rise (0.155 m) under default-supported plant.",
    },
    {
        "id": "wave-height-fall-qualify",
        "gait": "WAVE",
        "role": "height_fall",
        "status": "mapped",
        "axes": {
            "speed_mps": None,
            "direction": "handoff_route",
            "yaw_radps": 0.0,
            "cadence": "scenario",
            "body_height_m": WAVE_HEIGHT_ENVELOPE_MATRIX["wave-tripod-height-fall"][
                "body_height_m"
            ],
        },
        "harness": "scripts/qualify_gait_handoffs.py",
        "case": "wave-tripod-height-fall",
        "margins": list(WAVE_HEIGHT_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "swing_clearance_and_penetration",
        "notes": (
            "WAVE height ladder fall (0.110 m). Neighbor/raised-platform falls "
            "remain disturbance inventory, not this envelope row."
        ),
    },
    {
        "id": "wave-strafe-left-compass",
        "gait": "WAVE",
        "role": "strafe",
        "status": "mapped",
        "axes": {
            "speed_mps": WAVE_STRAFE_ENVELOPE_MATRIX["compass_wave_strafe_left"][
                "speed_mps"
            ],
            "direction": WAVE_STRAFE_ENVELOPE_MATRIX["compass_wave_strafe_left"][
                "direction"
            ],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": WAVE_STRAFE_ENVELOPE_MATRIX["compass_wave_strafe_left"][
                "body_height_m"
            ],
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_wave_strafe_left",
        "margins": list(WAVE_STRAFE_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "Fixed-gait WAVE +Y strafe (heading +π/2) at 0.05 m/s. Lateral "
            "gate profile; complements slow/height WAVE seeds."
        ),
    },
    {
        "id": "wave-strafe-right-compass",
        "gait": "WAVE",
        "role": "strafe",
        "status": "mapped",
        "axes": {
            "speed_mps": WAVE_STRAFE_ENVELOPE_MATRIX["compass_wave_strafe_right"][
                "speed_mps"
            ],
            "direction": WAVE_STRAFE_ENVELOPE_MATRIX["compass_wave_strafe_right"][
                "direction"
            ],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": WAVE_STRAFE_ENVELOPE_MATRIX["compass_wave_strafe_right"][
                "body_height_m"
            ],
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_wave_strafe_right",
        "margins": list(WAVE_STRAFE_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "Fixed-gait WAVE −Y strafe (heading −π/2) at 0.05 m/s. Same "
            "lateral retains as +Y."
        ),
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
        "role": "steady_travel_joint_rate",
        "status": "mapped",
        "axes": {
            "speed_mps": TRIPOD_JOINT_RATE_ENVELOPE_MATRIX["forward_walk"]["speed_mps"],
            "direction": TRIPOD_JOINT_RATE_ENVELOPE_MATRIX["forward_walk"]["direction"],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "cadence_hz": CADENCE_ENVELOPE_MATRIX["forward_walk"][
                "mean_gait_frequency_hz"
            ],
            "body_height_m": None,
        },
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "forward_walk",
        "margins": [
            *TRIPOD_JOINT_RATE_ROUTE_RETAINS,
            *TRIPOD_JOINT_RATE_ENVELOPE_RETAINS,
            *LIMITING_LEG_ENVELOPE_RETAINS,
            *CADENCE_DEFAULT_ENVELOPE_RETAINS,
        ],
        "limiting_leg": LIMITING_LEG_EVIDENCE["forward_walk"]["limiting_leg"],
        "limiting_leg_name": LIMITING_LEG_EVIDENCE["forward_walk"]["limiting_leg_name"],
        "limiting_mechanism": "workspace_reach",
        "notes": (
            "TRIPOD 0.20 m/s forward. Limiting leg L1 from workspace-hit argmax; "
            "servo target rate also saturates the no-load cap plant-wide "
            f"({TRIPOD_JOINT_RATE_NO_LOAD_RADPS:.6f} rad/s) with above_no_load==0. "
            "Default cadence ≈ "
            f"{CADENCE_ENVELOPE_MATRIX['forward_walk']['mean_gait_frequency_hz']:.3f} Hz "
            "(speed-coupled scheduler; mean cadence_scale ≈ "
            f"{CADENCE_ENVELOPE_MATRIX['forward_walk']['mean_governor_cadence_scale']:.3f}). "
            "Height from test config."
        ),
    },
    {
        "id": "tripod-reverse-walk-distance",
        "gait": "TRIPOD",
        "role": "steady_travel_joint_rate",
        "status": "mapped",
        "axes": {
            "speed_mps": TRIPOD_JOINT_RATE_ENVELOPE_MATRIX["reverse_walk"]["speed_mps"],
            "direction": TRIPOD_JOINT_RATE_ENVELOPE_MATRIX["reverse_walk"]["direction"],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "cadence_hz": CADENCE_ENVELOPE_MATRIX["reverse_walk"][
                "mean_gait_frequency_hz"
            ],
            "body_height_m": None,
        },
        "harness": "hexapod-server/tests/test_physics_sim_walk_distance.cpp",
        "case": "reverse_walk",
        "margins": [
            *TRIPOD_JOINT_RATE_ROUTE_RETAINS,
            *TRIPOD_JOINT_RATE_ENVELOPE_RETAINS,
            *LIMITING_LEG_ENVELOPE_RETAINS,
            *CADENCE_DEFAULT_ENVELOPE_RETAINS,
        ],
        "limiting_leg": LIMITING_LEG_EVIDENCE["reverse_walk"]["limiting_leg"],
        "limiting_leg_name": LIMITING_LEG_EVIDENCE["reverse_walk"]["limiting_leg_name"],
        "limiting_mechanism": "workspace_reach",
        "notes": (
            "TRIPOD 0.20 m/s reverse. Limiting leg L3 from workspace-hit argmax; "
            "same plant-wide no-load target-rate retains as forward. Default "
            "cadence ≈ "
            f"{CADENCE_ENVELOPE_MATRIX['reverse_walk']['mean_gait_frequency_hz']:.3f} Hz."
        ),
    },
    {
        "id": "tripod-strafe-left-compass",
        "gait": "TRIPOD",
        "role": "strafe",
        "status": "mapped",
        "axes": {
            "speed_mps": TRIPOD_STRAFE_ENVELOPE_MATRIX["compass_strafe_left"]["speed_mps"],
            "direction": TRIPOD_STRAFE_ENVELOPE_MATRIX["compass_strafe_left"]["direction"],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_strafe_left",
        "margins": list(TRIPOD_STRAFE_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "TRIPOD +Y strafe (heading +π/2) at 0.05 m/s. Lateral gate profile in "
            "motion_performance; directional_progress is diagnostic-only."
        ),
    },
    {
        "id": "tripod-strafe-right-compass",
        "gait": "TRIPOD",
        "role": "strafe",
        "status": "mapped",
        "axes": {
            "speed_mps": TRIPOD_STRAFE_ENVELOPE_MATRIX["compass_strafe_right"]["speed_mps"],
            "direction": TRIPOD_STRAFE_ENVELOPE_MATRIX["compass_strafe_right"]["direction"],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_strafe_right",
        "margins": list(TRIPOD_STRAFE_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "TRIPOD −Y strafe (heading −π/2) at 0.05 m/s. Same lateral retains as +Y."
        ),
    },
    {
        "id": "tripod-diagonal-fwd-left-compass",
        "gait": "TRIPOD",
        "role": "diagonal",
        "status": "mapped",
        "axes": {
            "speed_mps": TRIPOD_DIAGONAL_ENVELOPE_MATRIX["compass_diag_fwd_left"][
                "speed_mps"
            ],
            "direction": TRIPOD_DIAGONAL_ENVELOPE_MATRIX["compass_diag_fwd_left"][
                "direction"
            ],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_diag_fwd_left",
        "margins": list(TRIPOD_DIAGONAL_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "TRIPOD forward-diagonal +X+Y (heading +π/4) at 0.05 m/s. Shares the "
            "motion_performance lateral/diagonal gate profile with ±Y strafe."
        ),
    },
    {
        "id": "tripod-diagonal-fwd-right-compass",
        "gait": "TRIPOD",
        "role": "diagonal",
        "status": "mapped",
        "axes": {
            "speed_mps": TRIPOD_DIAGONAL_ENVELOPE_MATRIX["compass_diag_fwd_right"][
                "speed_mps"
            ],
            "direction": TRIPOD_DIAGONAL_ENVELOPE_MATRIX["compass_diag_fwd_right"][
                "direction"
            ],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_diag_fwd_right",
        "margins": list(TRIPOD_DIAGONAL_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "TRIPOD forward-diagonal +X−Y (heading −π/4) at 0.05 m/s. Same "
            "lateral/diagonal retains as +X+Y."
        ),
    },
    {
        "id": "tripod-diagonal-rev-left-compass",
        "gait": "TRIPOD",
        "role": "reverse_diagonal",
        "status": "mapped",
        "axes": {
            "speed_mps": TRIPOD_REVERSE_DIAGONAL_ENVELOPE_MATRIX[
                "compass_diag_rev_left"
            ]["speed_mps"],
            "direction": TRIPOD_REVERSE_DIAGONAL_ENVELOPE_MATRIX[
                "compass_diag_rev_left"
            ]["direction"],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_diag_rev_left",
        "margins": list(TRIPOD_REVERSE_DIAGONAL_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "TRIPOD reverse-diagonal −X+Y (heading +3π/4) at 0.05 m/s. Sibling "
            "of forward-diagonal; same lateral/diagonal gate profile."
        ),
    },
    {
        "id": "tripod-diagonal-rev-right-compass",
        "gait": "TRIPOD",
        "role": "reverse_diagonal",
        "status": "mapped",
        "axes": {
            "speed_mps": TRIPOD_REVERSE_DIAGONAL_ENVELOPE_MATRIX[
                "compass_diag_rev_right"
            ]["speed_mps"],
            "direction": TRIPOD_REVERSE_DIAGONAL_ENVELOPE_MATRIX[
                "compass_diag_rev_right"
            ]["direction"],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_diag_rev_right",
        "margins": list(TRIPOD_REVERSE_DIAGONAL_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "TRIPOD reverse-diagonal −X−Y (heading −3π/4) at 0.05 m/s. Same "
            "lateral/diagonal retains as −X+Y."
        ),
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
        "id": "ripple-slow-forward-compare",
        "gait": "RIPPLE",
        "role": "slow_travel",
        "status": "seed",
        "axes": {
            "speed_mps": RIPPLE_SLOW_ENVELOPE_MATRIX["gait_compare_ripple"]["speed_mps"],
            "direction": RIPPLE_SLOW_ENVELOPE_MATRIX["gait_compare_ripple"]["direction"],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": RIPPLE_SLOW_ENVELOPE_MATRIX["gait_compare_ripple"][
                "body_height_m"
            ],
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "gait_compare_ripple",
        "margins": list(RIPPLE_SLOW_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "forward_tracking_and_clearance",
        "notes": (
            "Fixed-gait RIPPLE slow seed at 0.06 m/s +X. motion_performance "
            "forward-like gates; not a promotion or automatic transition claim."
        ),
    },
    {
        "id": "ripple-slow-reverse-compass",
        "gait": "RIPPLE",
        "role": "slow_reverse",
        "status": "mapped",
        "axes": {
            "speed_mps": RIPPLE_BREADTH_ENVELOPE_MATRIX["compass_ripple_backward"][
                "speed_mps"
            ],
            "direction": RIPPLE_BREADTH_ENVELOPE_MATRIX["compass_ripple_backward"][
                "direction"
            ],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": RIPPLE_BREADTH_ENVELOPE_MATRIX["compass_ripple_backward"][
                "body_height_m"
            ],
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_ripple_backward",
        "margins": list(RIPPLE_BREADTH_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "forward_tracking_and_clearance",
        "notes": (
            "Fixed-gait RIPPLE reverse (−X, heading π) at 0.06 m/s. Breadth "
            "beyond the +X seed; not a default or auto-transition claim."
        ),
    },
    {
        "id": "ripple-strafe-left-compass",
        "gait": "RIPPLE",
        "role": "strafe",
        "status": "mapped",
        "axes": {
            "speed_mps": RIPPLE_BREADTH_ENVELOPE_MATRIX["compass_ripple_strafe_left"][
                "speed_mps"
            ],
            "direction": RIPPLE_BREADTH_ENVELOPE_MATRIX["compass_ripple_strafe_left"][
                "direction"
            ],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": RIPPLE_BREADTH_ENVELOPE_MATRIX[
                "compass_ripple_strafe_left"
            ]["body_height_m"],
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_ripple_strafe_left",
        "margins": list(RIPPLE_BREADTH_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "Fixed-gait RIPPLE +Y strafe (heading +π/2) at 0.05 m/s. Lateral "
            "gate profile; not a default or auto-transition claim."
        ),
    },
    {
        "id": "ripple-strafe-right-compass",
        "gait": "RIPPLE",
        "role": "strafe",
        "status": "mapped",
        "axes": {
            "speed_mps": RIPPLE_BREADTH_ENVELOPE_MATRIX["compass_ripple_strafe_right"][
                "speed_mps"
            ],
            "direction": RIPPLE_BREADTH_ENVELOPE_MATRIX["compass_ripple_strafe_right"][
                "direction"
            ],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": RIPPLE_BREADTH_ENVELOPE_MATRIX[
                "compass_ripple_strafe_right"
            ]["body_height_m"],
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_ripple_strafe_right",
        "margins": list(RIPPLE_BREADTH_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "Fixed-gait RIPPLE −Y strafe (heading −π/2) at 0.05 m/s. Same "
            "lateral retains as +Y; not a default or auto-transition claim."
        ),
    },
    {
        "id": "ripple-diagonal-fwd-left-compass",
        "gait": "RIPPLE",
        "role": "diagonal",
        "status": "mapped",
        "axes": {
            "speed_mps": RIPPLE_DIAGONAL_ENVELOPE_MATRIX["compass_ripple_diag_fwd_left"][
                "speed_mps"
            ],
            "direction": RIPPLE_DIAGONAL_ENVELOPE_MATRIX["compass_ripple_diag_fwd_left"][
                "direction"
            ],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": RIPPLE_DIAGONAL_ENVELOPE_MATRIX[
                "compass_ripple_diag_fwd_left"
            ]["body_height_m"],
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_ripple_diag_fwd_left",
        "margins": list(RIPPLE_DIAGONAL_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "Fixed-gait RIPPLE forward-diagonal +X+Y (+π/4) at 0.05 m/s. Not "
            "default or auto-transition."
        ),
    },
    {
        "id": "ripple-diagonal-fwd-right-compass",
        "gait": "RIPPLE",
        "role": "diagonal",
        "status": "mapped",
        "axes": {
            "speed_mps": RIPPLE_DIAGONAL_ENVELOPE_MATRIX["compass_ripple_diag_fwd_right"][
                "speed_mps"
            ],
            "direction": RIPPLE_DIAGONAL_ENVELOPE_MATRIX[
                "compass_ripple_diag_fwd_right"
            ]["direction"],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": RIPPLE_DIAGONAL_ENVELOPE_MATRIX[
                "compass_ripple_diag_fwd_right"
            ]["body_height_m"],
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_ripple_diag_fwd_right",
        "margins": list(RIPPLE_DIAGONAL_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "Fixed-gait RIPPLE forward-diagonal +X−Y (−π/4) at 0.05 m/s."
        ),
    },
    {
        "id": "ripple-diagonal-rev-left-compass",
        "gait": "RIPPLE",
        "role": "reverse_diagonal",
        "status": "mapped",
        "axes": {
            "speed_mps": RIPPLE_DIAGONAL_ENVELOPE_MATRIX["compass_ripple_diag_rev_left"][
                "speed_mps"
            ],
            "direction": RIPPLE_DIAGONAL_ENVELOPE_MATRIX["compass_ripple_diag_rev_left"][
                "direction"
            ],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": RIPPLE_DIAGONAL_ENVELOPE_MATRIX[
                "compass_ripple_diag_rev_left"
            ]["body_height_m"],
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_ripple_diag_rev_left",
        "margins": list(RIPPLE_DIAGONAL_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "Fixed-gait RIPPLE reverse-diagonal −X+Y (+3π/4) at 0.05 m/s."
        ),
    },
    {
        "id": "ripple-diagonal-rev-right-compass",
        "gait": "RIPPLE",
        "role": "reverse_diagonal",
        "status": "mapped",
        "axes": {
            "speed_mps": RIPPLE_DIAGONAL_ENVELOPE_MATRIX[
                "compass_ripple_diag_rev_right"
            ]["speed_mps"],
            "direction": RIPPLE_DIAGONAL_ENVELOPE_MATRIX[
                "compass_ripple_diag_rev_right"
            ]["direction"],
            "yaw_radps": 0.0,
            "cadence": "scheduler_default",
            "body_height_m": RIPPLE_DIAGONAL_ENVELOPE_MATRIX[
                "compass_ripple_diag_rev_right"
            ]["body_height_m"],
        },
        "harness": "hexapod-server/tests/test_motion_performance_suite.cpp",
        "case": "compass_ripple_diag_rev_right",
        "margins": list(RIPPLE_DIAGONAL_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "lateral_tracking_and_clearance",
        "notes": (
            "Fixed-gait RIPPLE reverse-diagonal −X−Y (−3π/4) at 0.05 m/s."
        ),
    },
    {
        "id": "ripple-yaw-positive-regression",
        "gait": "RIPPLE",
        "role": "yaw",
        "status": "mapped",
        "axes": {
            "speed_mps": 0.0,
            "direction": "spot",
            "yaw_radps": RIPPLE_YAW_ENVELOPE_MATRIX["ripple_turn_in_place"][
                "yaw_radps"
            ],
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_locomotion_regression_suite.cpp",
        "case": "ripple_turn_in_place",
        "margins": list(RIPPLE_YAW_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "translation_and_path_bounds",
        "notes": (
            "Fixed-gait RIPPLE +yaw spot turn at 0.45 rad/s. Same retain bounds "
            "as TRIPOD turn_in_place; not default or auto-transition."
        ),
    },
    {
        "id": "ripple-yaw-negative-regression",
        "gait": "RIPPLE",
        "role": "yaw",
        "status": "mapped",
        "axes": {
            "speed_mps": 0.0,
            "direction": "spot",
            "yaw_radps": RIPPLE_YAW_ENVELOPE_MATRIX["ripple_turn_in_place_negative"][
                "yaw_radps"
            ],
            "cadence": "scheduler_default",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_locomotion_regression_suite.cpp",
        "case": "ripple_turn_in_place_negative",
        "margins": list(RIPPLE_YAW_ENVELOPE_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "translation_and_path_bounds",
        "notes": (
            "Fixed-gait RIPPLE −yaw spot turn at −0.45 rad/s. Mirror of +yaw."
        ),
    },
    {
        "id": "governor-refusal-aggressive-attenuation",
        "gait": "TRIPOD",
        "role": "outside_envelope_attenuation",
        "status": "mapped",
        "axes": {
            "speed_mps": GOVERNOR_REFUSAL_ENVELOPE_MATRIX["aggressive_governor"][
                "speed_mps"
            ],
            "direction": GOVERNOR_REFUSAL_ENVELOPE_MATRIX["aggressive_governor"][
                "direction"
            ],
            "yaw_radps": 0.0,
            "cadence": "governor_scaled",
            "body_height_m": 0.14,
        },
        "harness": "hexapod-server/tests/test_locomotion_regression_suite.cpp",
        "case": "aggressive_governor",
        "margins": list(
            dict.fromkeys(
                (
                    *GOVERNOR_REFUSAL_ATTENUATION_RETAINS,
                    *CADENCE_GOVERNOR_ENVELOPE_RETAINS,
                )
            )
        ),
        "limiting_leg": None,
        "limiting_mechanism": "command_and_cadence_scale",
        "notes": (
            "Intentional over-demand (0.28 m/s, heading 0.24). Governor soft-refuses "
            "via continuous scale/cadence attenuation "
            f"(min_cadence_scale ≈ {CADENCE_ENVELOPE_MATRIX['aggressive_governor']['min_cadence_scale']:.3f}); "
            "must still step fault-free. Cadence-axis boundary for §3."
        ),
    },
    {
        "id": "governor-refusal-command-timeout",
        "gait": "TRIPOD",
        "role": "freshness_refusal",
        "status": "mapped",
        "axes": {
            "speed_mps": GOVERNOR_REFUSAL_ENVELOPE_MATRIX["command_timeout_fallback"][
                "speed_mps"
            ],
            "direction": GOVERNOR_REFUSAL_ENVELOPE_MATRIX["command_timeout_fallback"][
                "direction"
            ],
            "yaw_radps": 0.0,
            "cadence": "stale_intent",
            "body_height_m": None,
        },
        "harness": "hexapod-server/tests/test_locomotion_regression_suite.cpp",
        "case": "command_timeout_fallback",
        "margins": list(GOVERNOR_REFUSAL_TIMEOUT_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "intent_freshness_timeout",
        "notes": (
            "Stale command stream hard-refuses continued walk: COMMAND_TIMEOUT → "
            "SAFE_IDLE with bounded post-fault motion."
        ),
    },
    {
        "id": "tripod-independent-cadence-host-sweep",
        "gait": "TRIPOD",
        "role": "independent_cadence_substitute",
        "status": "inventory",
        "axes": {
            "speed_mps": INDEPENDENT_CADENCE_HOST_SWEEP["fixed_requested_speed_mps"],
            "direction": INDEPENDENT_CADENCE_HOST_SWEEP["direction"],
            "yaw_radps": 0.0,
            "cadence": "forced_cadence_scale_sweep",
            "cadence_hz": [
                row["stride_phase_rate_hz"]
                for row in INDEPENDENT_CADENCE_HOST_SWEEP["points"]
            ],
            "body_height_m": None,
        },
        "harness": INDEPENDENT_CADENCE_HOST_SWEEP["harness"],
        "case": INDEPENDENT_CADENCE_HOST_SWEEP["case"],
        "margins": list(INDEPENDENT_CADENCE_HOST_RETAINS),
        "limiting_leg": None,
        "limiting_mechanism": "no_independent_hz_knob",
        "notes": (
            "Plant fixed-speed/varied-Hz sweep blocked "
            f"({INDEPENDENT_CADENCE_SWEEP_BLOCKER['reason']}). "
            "Substitute: host-forced cadence_scale at fixed requested 0.20 m/s "
            "yields stride Hz "
            + ", ".join(
                f"{row['cadence_scale']:.2f}→{row['stride_phase_rate_hz']:.3f} Hz"
                for row in INDEPENDENT_CADENCE_HOST_SWEEP["points"]
            )
            + ". Not a live plant envelope admit."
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
        "notes": (
            "Mixed-transition inventory only; fixed-gait seed is "
            "ripple-slow-forward-compare."
        ),
    },
]

AXES = ("speed", "direction", "yaw", "cadence", "height")
GAITS = ("WAVE", "TRIPOD", "RIPPLE")


def catalogue() -> dict[str, Any]:
    gaps = [
        {
            "axis": "cadence",
            "detail": (
                "Default-supported cadence mapped as speed-coupled scheduler Hz at "
                "TRIPOD 0.20 m/s (±X) plus governor-scaled attenuation. Independent "
                "plant fixed-speed/varied-Hz sweep is blocked (no Hz knob; live "
                "cadence_scale co-moves with command_scale). Host-forced "
                "cadence_scale substitute exists at fixed requested 0.20 m/s."
            ),
        },
        {
            "axis": "direction",
            "detail": (
                "TRIPOD/WAVE/RIPPLE ±Y strafe and TRIPOD/RIPPLE diagonals "
                "(fwd ±π/4, rev ±3π/4) mapped at 0.05 m/s; higher-speed "
                "strafe remains open."
            ),
        },
        {
            "axis": "gait",
            "detail": (
                "RIPPLE fixed-gait forward/reverse/strafe/diagonal/spot-yaw "
                "mapped; higher-speed and automatic-transition claims remain "
                "open. Still not default."
            ),
        },
        {
            "axis": "margins",
            "detail": (
                "TRIPOD 0.20 m/s forward/reverse record limiting_leg from workspace "
                "hits (L1 / L3); most other envelope points still lack per-leg retains."
            ),
        },
        {
            "axis": "boundary",
            "detail": (
                "Soft attenuation (aggressive_governor) and freshness hard-stop "
                "(command_timeout_fallback) are mapped; broader refusal catalogue "
                "(hard speed caps, explicit reject telemetry) remains thin."
            ),
        },
        {
            "axis": "height",
            "detail": (
                "Raised-platform / neighbor-fall WAVE height variants remain disturbance "
                "inventory, not default-supported envelope admits."
            ),
        },
        {
            "axis": "speed",
            "detail": (
                "TRIPOD 0.20 m/s joint-rate margins are mapped against the no-load slew "
                "cap; stepped speed ladders and per-leg limiting-joint ids remain open."
            ),
        },
        {
            "axis": "profile",
            "detail": (
                "Observation-only stubs level_floor_sim_candidate_v0 + "
                "level_floor_sim_rollback_v0 exist; not release-ready and defaults "
                "remain off."
            ),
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
        "wave_height_envelope_matrix": WAVE_HEIGHT_ENVELOPE_MATRIX,
        "wave_height_envelope_retains": list(WAVE_HEIGHT_ENVELOPE_RETAINS),
        "wave_slow_height_retains": list(WAVE_SLOW_HEIGHT_RETAINS),
        "tripod_joint_rate_envelope_matrix": TRIPOD_JOINT_RATE_ENVELOPE_MATRIX,
        "tripod_joint_rate_envelope_retains": list(TRIPOD_JOINT_RATE_ENVELOPE_RETAINS),
        "tripod_joint_rate_no_load_radps": TRIPOD_JOINT_RATE_NO_LOAD_RADPS,
        "tripod_strafe_envelope_matrix": TRIPOD_STRAFE_ENVELOPE_MATRIX,
        "tripod_strafe_envelope_retains": list(TRIPOD_STRAFE_ENVELOPE_RETAINS),
        "tripod_diagonal_envelope_matrix": TRIPOD_DIAGONAL_ENVELOPE_MATRIX,
        "tripod_diagonal_envelope_retains": list(TRIPOD_DIAGONAL_ENVELOPE_RETAINS),
        "tripod_reverse_diagonal_envelope_matrix": TRIPOD_REVERSE_DIAGONAL_ENVELOPE_MATRIX,
        "tripod_reverse_diagonal_envelope_retains": list(
            TRIPOD_REVERSE_DIAGONAL_ENVELOPE_RETAINS
        ),
        "ripple_slow_envelope_matrix": RIPPLE_SLOW_ENVELOPE_MATRIX,
        "ripple_slow_envelope_retains": list(RIPPLE_SLOW_ENVELOPE_RETAINS),
        "ripple_breadth_envelope_matrix": RIPPLE_BREADTH_ENVELOPE_MATRIX,
        "ripple_breadth_envelope_retains": list(RIPPLE_BREADTH_ENVELOPE_RETAINS),
        "ripple_diagonal_envelope_matrix": RIPPLE_DIAGONAL_ENVELOPE_MATRIX,
        "ripple_diagonal_envelope_retains": list(RIPPLE_DIAGONAL_ENVELOPE_RETAINS),
        "ripple_yaw_envelope_matrix": RIPPLE_YAW_ENVELOPE_MATRIX,
        "ripple_yaw_envelope_retains": list(RIPPLE_YAW_ENVELOPE_RETAINS),
        "wave_strafe_envelope_matrix": WAVE_STRAFE_ENVELOPE_MATRIX,
        "wave_strafe_envelope_retains": list(WAVE_STRAFE_ENVELOPE_RETAINS),
        "governor_refusal_envelope_matrix": GOVERNOR_REFUSAL_ENVELOPE_MATRIX,
        "governor_refusal_attenuation_retains": list(
            GOVERNOR_REFUSAL_ATTENUATION_RETAINS
        ),
        "governor_refusal_timeout_retains": list(GOVERNOR_REFUSAL_TIMEOUT_RETAINS),
        "limiting_leg_names": list(LIMITING_LEG_NAMES),
        "limiting_leg_evidence": LIMITING_LEG_EVIDENCE,
        "limiting_leg_envelope_retains": list(LIMITING_LEG_ENVELOPE_RETAINS),
        "cadence_envelope_matrix": CADENCE_ENVELOPE_MATRIX,
        "cadence_default_envelope_retains": list(CADENCE_DEFAULT_ENVELOPE_RETAINS),
        "cadence_governor_envelope_retains": list(CADENCE_GOVERNOR_ENVELOPE_RETAINS),
        "independent_cadence_sweep_blocker": INDEPENDENT_CADENCE_SWEEP_BLOCKER,
        "independent_cadence_host_sweep": INDEPENDENT_CADENCE_HOST_SWEEP,
        "independent_cadence_host_retains": list(INDEPENDENT_CADENCE_HOST_RETAINS),
        "default_profile_stub": DEFAULT_PROFILE_STUB,
        "rollback_profile_stub": ROLLBACK_PROFILE_STUB,
        "gaps": gaps,
        "next_axis_recommendation": "pause-section3-for-section5-capacity",
        "section3_readiness": {
            "default_profile_table_ready": False,
            "default_profile_stub_published": True,
            "section3_pause_for_section5_ok": True,
            "reason": (
                "Observation-only stubs level_floor_sim_candidate_v0 / "
                "level_floor_sim_rollback_v0 name a candidate config, known "
                "limits, and rollback pointer from the current inventory. "
                "Still not release-ready: defaults remain off; RIPPLE has "
                "fixed-gait breadth but is not default; independent plant "
                "cadence is blocked; limiting-leg coverage is narrow. §3 may "
                "pause for §5 capacity work."
            ),
        },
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
    parser.add_argument(
        "--screen",
        choices=(
            "wave-height",
            "tripod-joint-rate",
            "tripod-strafe",
            "tripod-diagonal",
            "tripod-reverse-diagonal",
            "ripple-slow",
            "ripple-breadth",
            "ripple-yaw-diagonal",
            "wave-strafe",
            "governor-refusal",
            "limiting-leg",
            "cadence",
            "independent-cadence",
            "default-profile",
        ),
        help="Print one focused envelope screen (cases + retain field names).",
    )
    args = parser.parse_args()
    payload = catalogue()
    if args.screen == "wave-height":
        screen = {
            "screen": "wave-height",
            "matrix": WAVE_HEIGHT_ENVELOPE_MATRIX,
            "qualify_retains": list(WAVE_HEIGHT_ENVELOPE_RETAINS),
            "physics_slow_retains": list(WAVE_SLOW_HEIGHT_RETAINS),
            "points": [
                row
                for row in payload["points"]
                if row["id"].startswith("wave-height-")
                or row["id"] == "wave-slow-forward-clearance"
            ],
            "qualify_command": (
                "python3 scripts/qualify_gait_handoffs.py --unpaced --jobs 1 "
                "--wave-support-exchange --case wave-tripod-height-level "
                "--case wave-tripod-height-rise --case wave-tripod-height-fall "
                "--output /var/tmp/hexapod-wave-height-envelope"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen wave-height")
            print("qualify_retains:", ", ".join(screen["qualify_retains"]))
            print("physics_slow_retains:", ", ".join(screen["physics_slow_retains"]))
            for name, meta in WAVE_HEIGHT_ENVELOPE_MATRIX.items():
                print(f"- {name}: h={meta['body_height_m']} role={meta['role']}")
            print("command:", screen["qualify_command"])
        return 0
    if args.screen == "tripod-joint-rate":
        screen = {
            "screen": "tripod-joint-rate",
            "matrix": TRIPOD_JOINT_RATE_ENVELOPE_MATRIX,
            "retains": list(TRIPOD_JOINT_RATE_ENVELOPE_RETAINS),
            "route_retains": list(TRIPOD_JOINT_RATE_ROUTE_RETAINS),
            "no_load_radps": TRIPOD_JOINT_RATE_NO_LOAD_RADPS,
            "points": [
                row
                for row in payload["points"]
                if row["id"]
                in ("tripod-forward-walk-distance", "tripod-reverse-walk-distance")
            ],
            "command": (
                "cd hexapod-server && cmake --build --preset tests -j2 "
                "--target test_physics_sim_walk_distance && "
                "HEXAPOD_WALK_TEST_CASE=forward_walk "
                "./build-tests/test_physics_sim_walk_distance "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--emit-metrics-json && "
                "HEXAPOD_WALK_TEST_CASE=reverse_walk "
                "./build-tests/test_physics_sim_walk_distance "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--emit-metrics-json"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen tripod-joint-rate")
            print(f"no_load_radps: {TRIPOD_JOINT_RATE_NO_LOAD_RADPS}")
            print("retains:", ", ".join(screen["retains"]))
            print("route_retains:", ", ".join(screen["route_retains"]))
            for name, meta in TRIPOD_JOINT_RATE_ENVELOPE_MATRIX.items():
                print(
                    f"- {name}: speed={meta['speed_mps']} dir={meta['direction']} "
                    f"role={meta['role']}"
                )
            print("command:", screen["command"])
        return 0
    if args.screen == "tripod-strafe":
        screen = {
            "screen": "tripod-strafe",
            "matrix": TRIPOD_STRAFE_ENVELOPE_MATRIX,
            "retains": list(TRIPOD_STRAFE_ENVELOPE_RETAINS),
            "points": [
                row
                for row in payload["points"]
                if row["id"]
                in ("tripod-strafe-left-compass", "tripod-strafe-right-compass")
            ],
            "command": (
                "cd hexapod-server && cmake --build --preset tests -j2 "
                "--target test_motion_performance_suite && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_strafe_left --emit-metrics-json && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_strafe_right --emit-metrics-json"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen tripod-strafe")
            print("retains:", ", ".join(screen["retains"]))
            for name, meta in TRIPOD_STRAFE_ENVELOPE_MATRIX.items():
                print(
                    f"- {name}: speed={meta['speed_mps']} dir={meta['direction']} "
                    f"heading={meta['heading_rad']} role={meta['role']}"
                )
            print("command:", screen["command"])
        return 0
    if args.screen == "tripod-diagonal":
        screen = {
            "screen": "tripod-diagonal",
            "matrix": TRIPOD_DIAGONAL_ENVELOPE_MATRIX,
            "retains": list(TRIPOD_DIAGONAL_ENVELOPE_RETAINS),
            "points": [
                row
                for row in payload["points"]
                if row["id"]
                in (
                    "tripod-diagonal-fwd-left-compass",
                    "tripod-diagonal-fwd-right-compass",
                )
            ],
            "command": (
                "cd hexapod-server && cmake --build --preset tests -j2 "
                "--target test_motion_performance_suite && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_diag_fwd_left --emit-metrics-json && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_diag_fwd_right --emit-metrics-json"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen tripod-diagonal")
            print("retains:", ", ".join(screen["retains"]))
            for name, meta in TRIPOD_DIAGONAL_ENVELOPE_MATRIX.items():
                print(
                    f"- {name}: speed={meta['speed_mps']} dir={meta['direction']} "
                    f"heading={meta['heading_rad']} role={meta['role']}"
                )
            print("command:", screen["command"])
        return 0
    if args.screen == "tripod-reverse-diagonal":
        screen = {
            "screen": "tripod-reverse-diagonal",
            "matrix": TRIPOD_REVERSE_DIAGONAL_ENVELOPE_MATRIX,
            "retains": list(TRIPOD_REVERSE_DIAGONAL_ENVELOPE_RETAINS),
            "points": [
                row
                for row in payload["points"]
                if row["id"]
                in (
                    "tripod-diagonal-rev-left-compass",
                    "tripod-diagonal-rev-right-compass",
                )
            ],
            "command": (
                "cd hexapod-server && cmake --build --preset tests -j2 "
                "--target test_motion_performance_suite && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_diag_rev_left --emit-metrics-json && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_diag_rev_right --emit-metrics-json"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen tripod-reverse-diagonal")
            print("retains:", ", ".join(screen["retains"]))
            for name, meta in TRIPOD_REVERSE_DIAGONAL_ENVELOPE_MATRIX.items():
                print(
                    f"- {name}: speed={meta['speed_mps']} dir={meta['direction']} "
                    f"heading={meta['heading_rad']} role={meta['role']}"
                )
            print("command:", screen["command"])
        return 0
    if args.screen == "ripple-slow":
        screen = {
            "screen": "ripple-slow",
            "matrix": RIPPLE_SLOW_ENVELOPE_MATRIX,
            "retains": list(RIPPLE_SLOW_ENVELOPE_RETAINS),
            "points": [
                row
                for row in payload["points"]
                if row["id"] == "ripple-slow-forward-compare"
            ],
            "command": (
                "cd hexapod-server && cmake --build --preset tests -j2 "
                "--target test_motion_performance_suite && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case gait_compare_ripple --emit-metrics-json"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen ripple-slow")
            print("retains:", ", ".join(screen["retains"]))
            for name, meta in RIPPLE_SLOW_ENVELOPE_MATRIX.items():
                print(
                    f"- {name}: speed={meta['speed_mps']} dir={meta['direction']} "
                    f"h={meta['body_height_m']} role={meta['role']}"
                )
            print("command:", screen["command"])
        return 0
    if args.screen == "ripple-breadth":
        screen = {
            "screen": "ripple-breadth",
            "matrix": RIPPLE_BREADTH_ENVELOPE_MATRIX,
            "retains": list(RIPPLE_BREADTH_ENVELOPE_RETAINS),
            "points": [
                row
                for row in payload["points"]
                if row["id"]
                in (
                    "ripple-slow-reverse-compass",
                    "ripple-strafe-left-compass",
                    "ripple-strafe-right-compass",
                )
            ],
            "command": (
                "cd hexapod-server && cmake --build --preset tests -j2 "
                "--target test_motion_performance_suite && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_ripple_backward --emit-metrics-json && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_ripple_strafe_left --emit-metrics-json && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_ripple_strafe_right --emit-metrics-json"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen ripple-breadth")
            print("retains:", ", ".join(screen["retains"]))
            for name, meta in RIPPLE_BREADTH_ENVELOPE_MATRIX.items():
                print(
                    f"- {name}: speed={meta['speed_mps']} dir={meta['direction']} "
                    f"heading={meta['heading_rad']} role={meta['role']} "
                    f"gate={meta['gate_profile']}"
                )
            print("command:", screen["command"])
        return 0
    if args.screen == "ripple-yaw-diagonal":
        screen = {
            "screen": "ripple-yaw-diagonal",
            "diagonal_matrix": RIPPLE_DIAGONAL_ENVELOPE_MATRIX,
            "diagonal_retains": list(RIPPLE_DIAGONAL_ENVELOPE_RETAINS),
            "yaw_matrix": RIPPLE_YAW_ENVELOPE_MATRIX,
            "yaw_retains": list(RIPPLE_YAW_ENVELOPE_RETAINS),
            "points": [
                row
                for row in payload["points"]
                if row["id"].startswith("ripple-diagonal-")
                or row["id"].startswith("ripple-yaw-")
            ],
            "command": (
                "cd hexapod-server && cmake --build --preset tests -j2 "
                "--target test_motion_performance_suite "
                "--target test_locomotion_regression_suite && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_ripple_diag_fwd_left --emit-metrics-json && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_ripple_diag_fwd_right --emit-metrics-json && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_ripple_diag_rev_left --emit-metrics-json && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_ripple_diag_rev_right --emit-metrics-json && "
                "./build-tests/test_locomotion_regression_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--case ripple_turn_in_place && "
                "./build-tests/test_locomotion_regression_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--case ripple_turn_in_place_negative"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen ripple-yaw-diagonal")
            print("diagonal_retains:", ", ".join(screen["diagonal_retains"]))
            for name, meta in RIPPLE_DIAGONAL_ENVELOPE_MATRIX.items():
                print(
                    f"- {name}: speed={meta['speed_mps']} dir={meta['direction']} "
                    f"heading={meta['heading_rad']} role={meta['role']}"
                )
            print("yaw_retains:", ", ".join(screen["yaw_retains"]))
            for name, meta in RIPPLE_YAW_ENVELOPE_MATRIX.items():
                print(f"- {name}: yaw={meta['yaw_radps']} role={meta['role']}")
            print("command:", screen["command"])
        return 0
    if args.screen == "wave-strafe":
        screen = {
            "screen": "wave-strafe",
            "matrix": WAVE_STRAFE_ENVELOPE_MATRIX,
            "retains": list(WAVE_STRAFE_ENVELOPE_RETAINS),
            "points": [
                row
                for row in payload["points"]
                if row["id"]
                in ("wave-strafe-left-compass", "wave-strafe-right-compass")
            ],
            "command": (
                "cd hexapod-server && cmake --build --preset tests -j2 "
                "--target test_motion_performance_suite && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_wave_strafe_left --emit-metrics-json && "
                "./build-tests/test_motion_performance_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--profile full --case compass_wave_strafe_right --emit-metrics-json"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen wave-strafe")
            print("retains:", ", ".join(screen["retains"]))
            for name, meta in WAVE_STRAFE_ENVELOPE_MATRIX.items():
                print(
                    f"- {name}: speed={meta['speed_mps']} dir={meta['direction']} "
                    f"heading={meta['heading_rad']} role={meta['role']}"
                )
            print("command:", screen["command"])
        return 0
    if args.screen == "governor-refusal":
        screen = {
            "screen": "governor-refusal",
            "matrix": GOVERNOR_REFUSAL_ENVELOPE_MATRIX,
            "attenuation_retains": list(GOVERNOR_REFUSAL_ATTENUATION_RETAINS),
            "timeout_retains": list(GOVERNOR_REFUSAL_TIMEOUT_RETAINS),
            "points": [
                row
                for row in payload["points"]
                if row["id"].startswith("governor-refusal-")
            ],
            "command": (
                "cd hexapod-server && cmake --build --preset tests -j2 "
                "--target test_locomotion_regression_suite && "
                "./build-tests/test_locomotion_regression_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--case aggressive_governor && "
                "./build-tests/test_locomotion_regression_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--case command_timeout_fallback"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen governor-refusal")
            print("attenuation_retains:", ", ".join(screen["attenuation_retains"]))
            print("timeout_retains:", ", ".join(screen["timeout_retains"]))
            for name, meta in GOVERNOR_REFUSAL_ENVELOPE_MATRIX.items():
                print(
                    f"- {name}: kind={meta['refusal_kind']} role={meta['role']} "
                    f"speed={meta['speed_mps']} dir={meta['direction']}"
                )
            print("command:", screen["command"])
        return 0
    if args.screen == "limiting-leg":
        screen = {
            "screen": "limiting-leg",
            "leg_names": list(LIMITING_LEG_NAMES),
            "evidence": LIMITING_LEG_EVIDENCE,
            "retains": list(LIMITING_LEG_ENVELOPE_RETAINS),
            "points": [
                row
                for row in payload["points"]
                if row.get("limiting_leg") is not None
            ],
            "command": (
                "cd hexapod-server && cmake --build --preset tests -j2 "
                "--target test_physics_sim_walk_distance && "
                "HEXAPOD_WALK_TEST_CASE=forward_walk "
                "./build-tests/test_physics_sim_walk_distance "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--emit-metrics-json && "
                "HEXAPOD_WALK_TEST_CASE=reverse_walk "
                "./build-tests/test_physics_sim_walk_distance "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--emit-metrics-json"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen limiting-leg")
            print("leg_names:", ", ".join(LIMITING_LEG_NAMES))
            print("retains:", ", ".join(screen["retains"]))
            for case, meta in LIMITING_LEG_EVIDENCE.items():
                print(
                    f"- {case}: limiting_leg={meta['limiting_leg']} "
                    f"({meta['limiting_leg_name']}) mechanism={meta['mechanism']}"
                )
            print("command:", screen["command"])
        return 0
    if args.screen == "cadence":
        screen = {
            "screen": "cadence",
            "matrix": CADENCE_ENVELOPE_MATRIX,
            "default_retains": list(CADENCE_DEFAULT_ENVELOPE_RETAINS),
            "governor_retains": list(CADENCE_GOVERNOR_ENVELOPE_RETAINS),
            "points": [
                row
                for row in payload["points"]
                if row["case"] in CADENCE_ENVELOPE_MATRIX
            ],
            "note": (
                "Default-supported cadence is speed-coupled (scheduler law); "
                "independent stride-rate sweeps remain open."
            ),
            "command": (
                "cd hexapod-server && cmake --build --preset tests -j2 "
                "--target test_physics_sim_walk_distance "
                "--target test_locomotion_regression_suite && "
                "HEXAPOD_WALK_TEST_CASE=forward_walk "
                "./build-tests/test_physics_sim_walk_distance "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--emit-metrics-json && "
                "./build-tests/test_locomotion_regression_suite "
                "--sim ../hexapod-physics-sim/build/hexapod-physics-sim "
                "--case aggressive_governor"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen cadence")
            print("note:", screen["note"])
            print("default_retains:", ", ".join(screen["default_retains"]))
            print("governor_retains:", ", ".join(screen["governor_retains"]))
            for case, meta in CADENCE_ENVELOPE_MATRIX.items():
                if meta["cadence_kind"] == "scheduler_default":
                    print(
                        f"- {case}: kind={meta['cadence_kind']} "
                        f"speed={meta['speed_mps']} "
                        f"mean_gait_hz={meta['mean_gait_frequency_hz']} "
                        f"mean_cadence_scale={meta['mean_governor_cadence_scale']}"
                    )
                else:
                    print(
                        f"- {case}: kind={meta['cadence_kind']} "
                        f"speed={meta['speed_mps']} "
                        f"min_cadence_scale={meta['min_cadence_scale']}"
                    )
            print("command:", screen["command"])
        return 0
    if args.screen == "independent-cadence":
        screen = {
            "screen": "independent-cadence",
            "blocker": INDEPENDENT_CADENCE_SWEEP_BLOCKER,
            "host_sweep": INDEPENDENT_CADENCE_HOST_SWEEP,
            "retains": list(INDEPENDENT_CADENCE_HOST_RETAINS),
            "points": [
                row
                for row in payload["points"]
                if row["id"] == "tripod-independent-cadence-host-sweep"
            ],
            "command": (
                "cd hexapod-server && cmake --build --preset tests -j2 "
                "--target test_gait_params && ./build-tests/test_gait_params"
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen independent-cadence")
            print("plant_sweep_possible:", screen["blocker"]["plant_sweep_possible"])
            print("blocker:", screen["blocker"]["reason"])
            print("substitute:", screen["blocker"]["substitute"])
            print("retains:", ", ".join(screen["retains"]))
            sweep = INDEPENDENT_CADENCE_HOST_SWEEP
            print(
                f"host_sweep: fixed_requested_speed_mps={sweep['fixed_requested_speed_mps']} "
                f"dir={sweep['direction']} gait={sweep['gait']}"
            )
            for row in sweep["points"]:
                print(
                    f"- cadence_scale={row['cadence_scale']} "
                    f"stride_phase_rate_hz={row['stride_phase_rate_hz']}"
                )
            print("command:", screen["command"])
        return 0
    if args.screen == "default-profile":
        by_id = {row["id"]: row for row in payload["points"]}
        missing = [
            pid
            for pid in DEFAULT_PROFILE_STUB["envelope_point_ids"]
            if pid not in by_id
        ]
        screen = {
            "screen": "default-profile",
            "default_profile_stub": DEFAULT_PROFILE_STUB,
            "rollback_profile_stub": ROLLBACK_PROFILE_STUB,
            "missing_envelope_point_ids": missing,
            "section3_readiness": payload["section3_readiness"],
            "note": (
                "Observation-only stubs. Defaults remain off. "
                "Not a release-ready profile table."
            ),
        }
        if args.json:
            print(json.dumps(screen, indent=2, allow_nan=False))
        else:
            print("# screen default-profile")
            print("note:", screen["note"])
            print("candidate:", DEFAULT_PROFILE_STUB["name"])
            print("rollback:", ROLLBACK_PROFILE_STUB["name"])
            print("release_ready:", DEFAULT_PROFILE_STUB["release_ready"])
            print("defaults_promoted:", DEFAULT_PROFILE_STUB["defaults_promoted"])
            print(
                "section3_pause_for_section5_ok:",
                payload["section3_readiness"]["section3_pause_for_section5_ok"],
            )
            print("supported:", json.dumps(DEFAULT_PROFILE_STUB["supported"]))
            print("known_limits:")
            for limit in DEFAULT_PROFILE_STUB["known_limits"]:
                print(f"- {limit}")
            print("rollback_supported:", json.dumps(ROLLBACK_PROFILE_STUB["supported"]))
            if missing:
                print("missing_envelope_point_ids:", ", ".join(missing))
        return 0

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
        points = [
            row
            for row in points
            if row["axes"].get("body_height_m") is not None
            or row["role"].startswith("height_")
        ]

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
