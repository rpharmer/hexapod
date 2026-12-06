#!/usr/bin/env python3
"""Batch 4 synthetic verdicts for the TRIPOD interruption scorer.

Positive ownership-complete stop/restart and seeded negatives that must not
pass when the expected path is never entered, evidence is stale, landing is
premature, a competing departure appears, or restart fails.
"""

from __future__ import annotations

import io
import json
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

from qualify_gait_handoffs import (  # noqa: E402
    BATCH5_ROUTE_MATRIX,
    WAVE_HEIGHT_ENVELOPE_MATRIX,
    WAVE_HEIGHT_ENVELOPE_RETAINS,
    FIRST_CONTROL_US,
    PERIOD_US,
    TRIPOD_INTERRUPTION_CASES,
    TRIPOD_INTERRUPTION_EXPECTATIONS,
    TRIPOD_MIXED_CASES,
    apply_interruption_expectations,
    audit_contact_wave_fallback,
    audit_serial_wave_lifts,
    audit_withheld_approach_slots,
    audit_measured_tripod_returns,
    audit_tripod_interruption,
    couple_live_alternate_loaded,
    loaded_owned_wave_landings,
    scenario_for,
)

CHANGE_MS = 49_430
RESTART_MS = 50_460
CHANGE = CHANGE_MS * 1000 // PERIOD_US + 1
RESTART = RESTART_MS * 1000 // PERIOD_US + 1
LAUNCH = CHANGE - 40
BOOK = LAUNCH - 20
DONORS = (0, 1, 2)
RECEIVERS = (3, 4, 5)
IMPULSE = PERIOD_US / 1e6 * 2


def time_us(sample: int) -> int:
    return FIRST_CONTROL_US + (sample - 1) * PERIOD_US


def foot(height=0.0, impulse=IMPULSE, contact=True):
    return (height, impulse, contact)


def loaded_feet(airborne=()):
    feet = [foot() for _ in range(6)]
    for leg in airborne:
        feet[leg] = foot(height=0.004, impulse=0.0, contact=False)
    return feet


def make_frames(airborne_until=CHANGE, six_loaded_from=None):
    frames = {}
    end = RESTART + 40
    six_loaded_from = CHANGE + 20 if six_loaded_from is None else six_loaded_from
    for seq in range(BOOK - 5, end + 1):
        airborne = DONORS if LAUNCH < seq < airborne_until else ()
        if seq >= six_loaded_from:
            airborne = ()
        frames[seq] = (0.05, loaded_feet(airborne))
    return frames


def make_reservations(outcome=1, end_sample=None):
    end_sample = CHANGE + 30 if end_sample is None else end_sample
    rows = []
    for leg in DONORS:
        rows.append({
            "leg": leg,
            "book_sample": BOOK,
            "launch_sample": LAUNCH,
            "receivers": list(RECEIVERS),
            "end_sample": end_sample,
            "outcome": outcome,
            "verified": outcome == 1,
        })
    return rows


def make_swings(*, resumed=True, competing=False, premature=False):
    swings = []
    for leg in DONORS:
        start = (LAUNCH - 1) * PERIOD_US / 1000
        swings.append({
            "leg": leg,
            "start_ms": start,
            "peak_middle_m": 0.01,
            "first_swing_command": {"elapsed_ms": 0.0, "safe_to_lift": True},
        })
    if competing:
        # Inside the settle window before six-loaded recovery (~30 ms).
        swings.append({
            "leg": 3,
            "start_ms": CHANGE_MS + 10,
            "peak_middle_m": 0.01,
            "first_swing_command": {"elapsed_ms": 0.0, "safe_to_lift": True},
        })
    if premature:
        # A "restart" swing before six-loaded recovery (~30 ms settle).
        swings.append({
            "leg": 4,
            "start_ms": CHANGE_MS + 15,
            "peak_middle_m": 0.01,
            "first_swing_command": {"elapsed_ms": 0.0, "safe_to_lift": True},
        })
    if resumed:
        swings.append({
            "leg": 5,
            "start_ms": RESTART_MS,
            "peak_middle_m": 0.01,
            "first_swing_command": {"elapsed_ms": 0.0, "safe_to_lift": True},
        })
    return swings


def make_log(*, retain=True, missing_exposure=False):
    lines = []
    if not missing_exposure and retain:
        for donor in DONORS:
            lines.append(
                f"[tripod-measured-stop-retain] time_us={time_us(CHANGE)} donor={donor}\n".encode())
    return io.BytesIO(b"".join(lines))


def score(*, missing_exposure=False, competing=False, premature=False, resumed=True,
          six_loaded=True, retain=True, outcome=1):
    six_from = CHANGE + 20 if six_loaded else RESTART + 100
    frames = make_frames(airborne_until=CHANGE + 5, six_loaded_from=six_from)
    reservations = make_reservations(outcome=outcome, end_sample=CHANGE + 30)
    swings = make_swings(resumed=resumed, competing=competing, premature=premature)
    log = make_log(retain=retain, missing_exposure=missing_exposure)
    evidence = audit_tripod_interruption(
        log, frames, swings, reservations, ("flight", CHANGE_MS, RESTART_MS))
    return apply_interruption_expectations(
        evidence, TRIPOD_INTERRUPTION_EXPECTATIONS["wave-tripod-stop-in-flight"])


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def test_positive_ownership_stop_restart():
    evidence = score()
    check(evidence["activation"], "positive fixture must enter the ownership path")
    check(evidence["interruption_verified"], "ownership-complete stop must verify interruption")
    check(evidence["ownership_complete"], "three owned landings + six feet")
    check(evidence["restart_verified"], "resumed swing after fresh load")
    check(evidence["fresh_load_at_handback"], "fresh load before handback")
    check(evidence["no_competing_departure"], "no competing departure while settling")
    check(evidence["verified"], "stop/restart needs both independent gates")
    check(not evidence["expectation_failures"], evidence["expectation_failures"])
    verdicts = evidence["verdicts"]
    check(verdicts["activation"] and verdicts["resumed_gait"] and verdicts["loaded_handback"],
          "verdict fields must expose activation, resume and loaded handback")


def test_negative_missing_exposure():
    evidence = score(missing_exposure=True, retain=False, resumed=False)
    check(not evidence["activation"] or not evidence["interruption_verified"],
          "missing retain exposure cannot verify the stop ownership path")
    check("tripod_interruption_path_not_entered" in evidence["expectation_failures"] or
          "tripod_interruption_expectation_unmet" in evidence["expectation_failures"],
          evidence["expectation_failures"])
    check(not evidence["verified"], "path never entered must not pass")


def test_negative_competing_departure():
    evidence = score(competing=True)
    check(evidence["interruption_verified"], "stop landings still count as interruption evidence")
    check(not evidence["no_competing_departure"], "competing departure must be visible")
    check("tripod_competing_departure" in evidence["expectation_failures"],
          evidence["expectation_failures"])
    check(not evidence["verified"], "competing departure must fail the case")


def test_negative_failed_restart():
    evidence = score(resumed=False)
    check(evidence["interruption_verified"], "completed stop stays positive without restart")
    check(evidence["ownership_complete"], "ownership-complete remains independent")
    check(not evidence["restart_verified"], "missing resumed gait fails restart gate")
    check("tripod_restart_unverified" not in evidence["expectation_failures"],
          "assess()-only failure code must not appear in expectation_failures")
    check("tripod_restart_expectation_unmet" in evidence["expectation_failures"],
          evidence["expectation_failures"])
    check(not evidence["verified"], "stop/restart case needs both verdicts")


def test_negative_premature_departure_before_load():
    evidence = score(premature=True, competing=False)
    # Premature swing is a competing departure inside the settle window.
    check(not evidence["no_competing_departure"] or not evidence["verified"],
          "premature departure before fresh load must not pass")


def test_batch5_route_matrix_contract():
    """Batch 5 catalogue: diagonal ±5 ms, stop neighbors, airborne reversal."""
    required_families = {"diagonal", "stop", "stop_handback", "airborne_reversal"}
    families = {row["family"] for row in BATCH5_ROUTE_MATRIX.values()}
    check(required_families <= families, f"missing families: {required_families - families}")
    for name, meta in BATCH5_ROUTE_MATRIX.items():
        if meta["family"] in {"stop", "stop_handback", "airborne_reversal"}:
            check(name in TRIPOD_INTERRUPTION_CASES, f"{name} missing interruption case")
            check(name in TRIPOD_INTERRUPTION_EXPECTATIONS, f"{name} missing expectations")
        elif meta["family"] == "diagonal":
            check(name in TRIPOD_MIXED_CASES, f"{name} missing mixed diagonal case")
    check(BATCH5_ROUTE_MATRIX["wave-tripod-stop-in-flight-5-early"]["neighbor_ms"] == -5,
          "stop early neighbor must be -5 ms")
    check(BATCH5_ROUTE_MATRIX["wave-tripod-repeated-diagonal-5-late"]["neighbor_ms"] == 5,
          "diagonal late neighbor must be +5 ms")


def test_qualification_catalogue_stages():
    """Roadmap §2 staged catalogue stays wired to qualify case names."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    payload = catalogue.catalogue()
    stages = {row["stage"] for row in payload["stages"]}
    required = {
        "fast-invariants",
        "controlled-replays",
        "level-floor-matrix",
        "disturbance-matrix",
        "release-checks",
    }
    check(required <= stages, f"missing stages: {required - stages}")
    controlled = next(row for row in payload["stages"] if row["stage"] == "controlled-replays")
    for name in BATCH5_ROUTE_MATRIX:
        check(name in controlled["cases"], f"{name} missing from controlled-replays catalogue")


def test_gait_operating_envelope_seeds():
    """Roadmap §3 envelope catalogue keeps WAVE/TRIPOD seeds and reverse expansion."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433

    payload = envelopes.catalogue()
    check(payload["defaults"] == "off", "envelope catalogue must remain defaults-off")
    check(set(payload["axes"]) == {"speed", "direction", "yaw", "cadence", "height"},
          "envelope axes must match roadmap §3")
    by_id = {row["id"]: row for row in payload["points"]}
    for required_id in (
        "wave-slow-forward-clearance",
        "wave-batch5-recovery-interruptions",
        "tripod-steady-forward-regression",
        "tripod-slow-forward-clearance",
        "tripod-forward-walk-distance",
        "tripod-reverse-walk-distance",
        "tripod-strafe-left-compass",
        "tripod-strafe-right-compass",
        "tripod-yaw-positive-regression",
        "tripod-yaw-negative-regression",
        "wave-height-level-qualify",
        "wave-height-rise-qualify",
        "wave-height-fall-qualify",
        "ripple-slow-forward-compare",
        "governor-refusal-aggressive-attenuation",
        "governor-refusal-command-timeout",
        "ripple-mixed-transition-only",
    ):
        check(required_id in by_id, f"missing envelope point {required_id}")
    check(by_id["wave-slow-forward-clearance"]["gait"] == "WAVE", "WAVE slow seed gait")
    check(by_id["wave-slow-forward-clearance"]["axes"]["speed_mps"] == 0.05, "WAVE slow speed")
    check(by_id["tripod-steady-forward-regression"]["axes"]["speed_mps"] == 0.08,
          "TRIPOD steady speed")
    check(by_id["tripod-reverse-walk-distance"]["status"] == "mapped",
          "TRIPOD reverse must be the catalogued direction-axis expansion")
    check(by_id["tripod-reverse-walk-distance"]["axes"]["direction"] == "-X",
          "TRIPOD reverse direction")
    check(by_id["tripod-yaw-positive-regression"]["axes"]["yaw_radps"] == 0.45,
          "TRIPOD +yaw rate")
    check(by_id["tripod-yaw-negative-regression"]["axes"]["yaw_radps"] == -0.45,
          "TRIPOD -yaw rate")
    check(by_id["tripod-yaw-positive-regression"]["status"] == "mapped", "+yaw mapped")
    check(by_id["tripod-yaw-negative-regression"]["status"] == "mapped", "-yaw mapped")
    check(by_id["tripod-yaw-positive-regression"]["limiting_mechanism"] ==
          "translation_and_path_bounds", "+yaw limiting mechanism")
    check(by_id["tripod-yaw-negative-regression"]["limiting_mechanism"] ==
          "translation_and_path_bounds", "-yaw limiting mechanism")
    check(by_id["tripod-yaw-negative-regression"]["case"] == "turn_in_place_negative",
          "-yaw harness case")
    ripple = {row["id"]: row for row in payload["points"] if row["gait"] == "RIPPLE"}
    check("ripple-slow-forward-compare" in ripple, "RIPPLE fixed-gait slow seed present")
    check(ripple["ripple-slow-forward-compare"]["status"] == "seed",
          "RIPPLE slow forward must be seed status")
    check(ripple["ripple-mixed-transition-only"]["status"] == "inventory",
          "mixed RIPPLE transition stays inventory")
    check(payload["next_axis_recommendation"], "next axis recommendation required")


def test_qualification_catalogue_includes_negative_yaw():
    """§2 level-floor catalogue lists both TRIPOD spot-yaw regression cases."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    level = next(row for row in catalogue.catalogue()["stages"]
                 if row["stage"] == "level-floor-matrix")
    check("turn_in_place" in level["cases"], "+yaw regression in level-floor")
    check("turn_in_place_negative" in level["cases"], "-yaw regression in level-floor")


def test_wave_height_envelope_retains():
    """§3 WAVE height ladder names retain fields and matches qualify matrix."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    check(set(WAVE_HEIGHT_ENVELOPE_MATRIX) == {
        "wave-tripod-height-level",
        "wave-tripod-height-rise",
        "wave-tripod-height-fall",
    }, "default-supported WAVE height envelope matrix")
    check(WAVE_HEIGHT_ENVELOPE_MATRIX["wave-tripod-height-level"]["body_height_m"] == 0.120,
          "level height 0.120")
    check(WAVE_HEIGHT_ENVELOPE_MATRIX["wave-tripod-height-rise"]["body_height_m"] == 0.155,
          "rise height 0.155")
    check(WAVE_HEIGHT_ENVELOPE_MATRIX["wave-tripod-height-fall"]["body_height_m"] == 0.110,
          "fall height 0.110")
    for field in (
        "swing_clearance",
        "peak_penetration_m",
        "command_progress",
        "loaded_owned_wave_landings_verified",
        "solver_status",
    ):
        check(field in WAVE_HEIGHT_ENVELOPE_RETAINS, f"missing retain {field}")

    payload = envelopes.catalogue()
    check(payload["wave_height_envelope_matrix"] == WAVE_HEIGHT_ENVELOPE_MATRIX,
          "envelope catalogue embeds height matrix")
    check(set(payload["wave_height_envelope_retains"]) == set(WAVE_HEIGHT_ENVELOPE_RETAINS),
          "envelope catalogue embeds height retains")
    for field in (
        "commanded_body_height_m",
        "max_body_undershoot_m",
        "min_foot_tip_world_z_m",
        "swing_contact_loss",
    ):
        check(field in payload["wave_slow_height_retains"], f"slow retain {field}")
        check(field in next(p for p in payload["points"]
                            if p["id"] == "wave-slow-forward-clearance")["margins"],
              f"slow seed margins include {field}")

    by_id = {row["id"]: row for row in payload["points"]}
    check(by_id["wave-height-level-qualify"]["axes"]["body_height_m"] == 0.120,
          "level point height")
    check(by_id["wave-height-rise-qualify"]["axes"]["body_height_m"] == 0.155,
          "rise point height")
    check(by_id["wave-height-fall-qualify"]["axes"]["body_height_m"] == 0.110,
          "fall point height")
    check(by_id["wave-height-level-qualify"]["status"] == "mapped", "level mapped")
    check("measured_tripod_return" in by_id["wave-height-level-qualify"]["margins"],
          "level requires measured tripod retain")
    check(by_id["wave-slow-forward-clearance"]["limiting_mechanism"] ==
          "body_undershoot_and_foot_clearance", "slow limiting mechanism")
    for row_id in ("wave-height-level-qualify", "wave-height-rise-qualify",
                   "wave-height-fall-qualify"):
        check(by_id[row_id]["limiting_mechanism"] == "swing_clearance_and_penetration",
              f"{row_id} limiting mechanism")
        for field in WAVE_HEIGHT_ENVELOPE_RETAINS:
            check(field in by_id[row_id]["margins"], f"{row_id} margins include {field}")

    cat = catalogue.catalogue()
    check(cat["wave_height_envelope_matrix"] == WAVE_HEIGHT_ENVELOPE_MATRIX,
          "§2 catalogue exposes WAVE height envelope matrix")


def test_tripod_joint_rate_envelope_retains():
    """§3 TRIPOD 0.20 m/s joint-rate margins name retain fields and cases."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    matrix = envelopes.TRIPOD_JOINT_RATE_ENVELOPE_MATRIX
    retains = envelopes.TRIPOD_JOINT_RATE_ENVELOPE_RETAINS
    check(set(matrix) == {"forward_walk", "reverse_walk"},
          "joint-rate matrix cases")
    check(matrix["forward_walk"]["speed_mps"] == 0.20, "forward speed 0.20")
    check(matrix["reverse_walk"]["speed_mps"] == 0.20, "reverse speed 0.20")
    check(matrix["forward_walk"]["direction"] == "+X", "forward direction")
    check(matrix["reverse_walk"]["direction"] == "-X", "reverse direction")
    for field in (
        "maximum_servo_target_rate_radps",
        "maximum_servo_target_rate_by_joint_radps",
        "servo_target_rate_above_no_load_samples",
        "servo_target_rate_samples",
    ):
        check(field in retains, f"missing joint-rate retain {field}")
    check(abs(envelopes.TRIPOD_JOINT_RATE_NO_LOAD_RADPS - 7.479982508547127) < 1e-12,
          "no-load constant matches dynamics header")

    payload = envelopes.catalogue()
    check(payload["tripod_joint_rate_envelope_matrix"] == matrix,
          "envelope catalogue embeds joint-rate matrix")
    check(set(payload["tripod_joint_rate_envelope_retains"]) == set(retains),
          "envelope catalogue embeds joint-rate retains")
    by_id = {row["id"]: row for row in payload["points"]}
    for row_id, case in (
        ("tripod-forward-walk-distance", "forward_walk"),
        ("tripod-reverse-walk-distance", "reverse_walk"),
    ):
        check(by_id[row_id]["status"] == "mapped", f"{row_id} mapped")
        check(by_id[row_id]["case"] == case, f"{row_id} case")
        check(by_id[row_id]["axes"]["speed_mps"] == 0.20, f"{row_id} speed")
        check(by_id[row_id]["limiting_mechanism"] == "workspace_reach",
              f"{row_id} limiting mechanism")
        for field in retains:
            check(field in by_id[row_id]["margins"], f"{row_id} margins include {field}")
        for field in envelopes.TRIPOD_JOINT_RATE_ROUTE_RETAINS:
            check(field in by_id[row_id]["margins"], f"{row_id} route retain {field}")
        for field in envelopes.LIMITING_LEG_ENVELOPE_RETAINS:
            check(field in by_id[row_id]["margins"], f"{row_id} limiting-leg retain {field}")

    cat = catalogue.catalogue()
    check(cat["tripod_joint_rate_envelope_matrix"] == matrix,
          "§2 catalogue exposes TRIPOD joint-rate envelope matrix")


def test_tripod_strafe_envelope_retains():
    """§3 TRIPOD ±Y strafe names retain fields and compass cases."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    matrix = envelopes.TRIPOD_STRAFE_ENVELOPE_MATRIX
    retains = envelopes.TRIPOD_STRAFE_ENVELOPE_RETAINS
    check(set(matrix) == {"compass_strafe_left", "compass_strafe_right"},
          "strafe matrix cases")
    check(matrix["compass_strafe_left"]["direction"] == "+Y", "+Y left")
    check(matrix["compass_strafe_right"]["direction"] == "-Y", "-Y right")
    check(matrix["compass_strafe_left"]["speed_mps"] == 0.05, "left speed")
    check(matrix["compass_strafe_right"]["speed_mps"] == 0.05, "right speed")
    check(abs(matrix["compass_strafe_left"]["heading_rad"] - 1.5707963267948966) < 1e-12,
          "+Y heading π/2")
    check(abs(matrix["compass_strafe_right"]["heading_rad"] + 1.5707963267948966) < 1e-12,
          "−Y heading −π/2")
    for field in (
        "max_commanded_tracking_error_m",
        "max_contact_anchor_max_drift_m",
        "max_contact_tracking_error_m",
        "min_fk_foot_tip_world_z_m",
        "fault_free",
    ):
        check(field in retains, f"missing strafe retain {field}")

    payload = envelopes.catalogue()
    check(payload["tripod_strafe_envelope_matrix"] == matrix,
          "envelope catalogue embeds strafe matrix")
    check(set(payload["tripod_strafe_envelope_retains"]) == set(retains),
          "envelope catalogue embeds strafe retains")
    by_id = {row["id"]: row for row in payload["points"]}
    for row_id, case, direction in (
        ("tripod-strafe-left-compass", "compass_strafe_left", "+Y"),
        ("tripod-strafe-right-compass", "compass_strafe_right", "-Y"),
    ):
        check(by_id[row_id]["status"] == "mapped", f"{row_id} mapped")
        check(by_id[row_id]["case"] == case, f"{row_id} case")
        check(by_id[row_id]["axes"]["direction"] == direction, f"{row_id} direction")
        check(by_id[row_id]["axes"]["speed_mps"] == 0.05, f"{row_id} speed")
        check(by_id[row_id]["limiting_mechanism"] == "lateral_tracking_and_clearance",
              f"{row_id} limiting mechanism")
        for field in retains:
            check(field in by_id[row_id]["margins"], f"{row_id} margins include {field}")

    cat = catalogue.catalogue()
    check(cat["tripod_strafe_envelope_matrix"] == matrix,
          "§2 catalogue exposes TRIPOD strafe envelope matrix")


def test_tripod_diagonal_envelope_retains():
    """§3 TRIPOD forward-diagonal names retain fields and compass cases."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    matrix = envelopes.TRIPOD_DIAGONAL_ENVELOPE_MATRIX
    retains = envelopes.TRIPOD_DIAGONAL_ENVELOPE_RETAINS
    check(set(matrix) == {"compass_diag_fwd_left", "compass_diag_fwd_right"},
          "diagonal matrix cases")
    check(matrix["compass_diag_fwd_left"]["direction"] == "+X+Y", "+X+Y left")
    check(matrix["compass_diag_fwd_right"]["direction"] == "+X-Y", "+X−Y right")
    check(matrix["compass_diag_fwd_left"]["speed_mps"] == 0.05, "left speed")
    check(matrix["compass_diag_fwd_right"]["speed_mps"] == 0.05, "right speed")
    check(abs(matrix["compass_diag_fwd_left"]["heading_rad"] - 0.7853981633974483) < 1e-12,
          "+X+Y heading π/4")
    check(abs(matrix["compass_diag_fwd_right"]["heading_rad"] + 0.7853981633974483) < 1e-12,
          "+X−Y heading −π/4")
    for field in (
        "max_commanded_tracking_error_m",
        "max_contact_anchor_max_drift_m",
        "max_contact_tracking_error_m",
        "min_fk_foot_tip_world_z_m",
        "fault_free",
    ):
        check(field in retains, f"missing diagonal retain {field}")

    payload = envelopes.catalogue()
    check(payload["tripod_diagonal_envelope_matrix"] == matrix,
          "envelope catalogue embeds diagonal matrix")
    check(set(payload["tripod_diagonal_envelope_retains"]) == set(retains),
          "envelope catalogue embeds diagonal retains")
    by_id = {row["id"]: row for row in payload["points"]}
    for row_id, case, direction in (
        ("tripod-diagonal-fwd-left-compass", "compass_diag_fwd_left", "+X+Y"),
        ("tripod-diagonal-fwd-right-compass", "compass_diag_fwd_right", "+X-Y"),
    ):
        check(by_id[row_id]["status"] == "mapped", f"{row_id} mapped")
        check(by_id[row_id]["case"] == case, f"{row_id} case")
        check(by_id[row_id]["axes"]["direction"] == direction, f"{row_id} direction")
        check(by_id[row_id]["axes"]["speed_mps"] == 0.05, f"{row_id} speed")
        check(by_id[row_id]["limiting_mechanism"] == "lateral_tracking_and_clearance",
              f"{row_id} limiting mechanism")
        for field in retains:
            check(field in by_id[row_id]["margins"], f"{row_id} margins include {field}")

    cat = catalogue.catalogue()
    check(cat["tripod_diagonal_envelope_matrix"] == matrix,
          "§2 catalogue exposes TRIPOD diagonal envelope matrix")


def test_tripod_reverse_diagonal_envelope_retains():
    """§3 TRIPOD reverse-diagonal names retain fields and compass cases."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    matrix = envelopes.TRIPOD_REVERSE_DIAGONAL_ENVELOPE_MATRIX
    retains = envelopes.TRIPOD_REVERSE_DIAGONAL_ENVELOPE_RETAINS
    check(set(matrix) == {"compass_diag_rev_left", "compass_diag_rev_right"},
          "reverse-diagonal matrix cases")
    check(matrix["compass_diag_rev_left"]["direction"] == "-X+Y", "−X+Y left")
    check(matrix["compass_diag_rev_right"]["direction"] == "-X-Y", "−X−Y right")
    check(matrix["compass_diag_rev_left"]["speed_mps"] == 0.05, "left speed")
    check(matrix["compass_diag_rev_right"]["speed_mps"] == 0.05, "right speed")
    check(abs(matrix["compass_diag_rev_left"]["heading_rad"] - 2.356194490192345) < 1e-12,
          "−X+Y heading 3π/4")
    check(abs(matrix["compass_diag_rev_right"]["heading_rad"] + 2.356194490192345) < 1e-12,
          "−X−Y heading −3π/4")
    for field in (
        "max_commanded_tracking_error_m",
        "max_contact_anchor_max_drift_m",
        "max_contact_tracking_error_m",
        "min_fk_foot_tip_world_z_m",
        "fault_free",
    ):
        check(field in retains, f"missing reverse-diagonal retain {field}")

    payload = envelopes.catalogue()
    check(payload["tripod_reverse_diagonal_envelope_matrix"] == matrix,
          "envelope catalogue embeds reverse-diagonal matrix")
    check(set(payload["tripod_reverse_diagonal_envelope_retains"]) == set(retains),
          "envelope catalogue embeds reverse-diagonal retains")
    by_id = {row["id"]: row for row in payload["points"]}
    for row_id, case, direction in (
        ("tripod-diagonal-rev-left-compass", "compass_diag_rev_left", "-X+Y"),
        ("tripod-diagonal-rev-right-compass", "compass_diag_rev_right", "-X-Y"),
    ):
        check(by_id[row_id]["status"] == "mapped", f"{row_id} mapped")
        check(by_id[row_id]["case"] == case, f"{row_id} case")
        check(by_id[row_id]["axes"]["direction"] == direction, f"{row_id} direction")
        check(by_id[row_id]["axes"]["speed_mps"] == 0.05, f"{row_id} speed")
        check(by_id[row_id]["limiting_mechanism"] == "lateral_tracking_and_clearance",
              f"{row_id} limiting mechanism")
        for field in retains:
            check(field in by_id[row_id]["margins"], f"{row_id} margins include {field}")

    cat = catalogue.catalogue()
    check(cat["tripod_reverse_diagonal_envelope_matrix"] == matrix,
          "§2 catalogue exposes TRIPOD reverse-diagonal envelope matrix")


def test_ripple_slow_envelope_retains():
    """§3 RIPPLE fixed-gait slow seed names retain fields and case."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    matrix = envelopes.RIPPLE_SLOW_ENVELOPE_MATRIX
    retains = envelopes.RIPPLE_SLOW_ENVELOPE_RETAINS
    check(set(matrix) == {"gait_compare_ripple"}, "ripple slow matrix case")
    check(matrix["gait_compare_ripple"]["speed_mps"] == 0.06, "ripple speed 0.06")
    check(matrix["gait_compare_ripple"]["direction"] == "+X", "ripple +X")
    check(matrix["gait_compare_ripple"]["body_height_m"] == 0.14, "ripple height")
    for field in (
        "max_commanded_tracking_error_m",
        "max_contact_anchor_max_drift_m",
        "max_contact_tracking_error_m",
        "min_fk_foot_tip_world_z_m",
        "fault_free",
    ):
        check(field in retains, f"missing ripple retain {field}")

    payload = envelopes.catalogue()
    check(payload["ripple_slow_envelope_matrix"] == matrix,
          "envelope catalogue embeds ripple slow matrix")
    check(set(payload["ripple_slow_envelope_retains"]) == set(retains),
          "envelope catalogue embeds ripple slow retains")
    by_id = {row["id"]: row for row in payload["points"]}
    row = by_id["ripple-slow-forward-compare"]
    check(row["status"] == "seed", "ripple slow is seed")
    check(row["case"] == "gait_compare_ripple", "ripple harness case")
    check(row["axes"]["speed_mps"] == 0.06, "ripple point speed")
    check(row["limiting_mechanism"] == "forward_tracking_and_clearance",
          "ripple limiting mechanism")
    for field in retains:
        check(field in row["margins"], f"ripple margins include {field}")

    cat = catalogue.catalogue()
    check(cat["ripple_slow_envelope_matrix"] == matrix,
          "§2 catalogue exposes RIPPLE slow envelope matrix")


def test_ripple_yaw_diagonal_envelope_retains():
    """§3 RIPPLE diagonals + spot ±yaw beyond reverse/strafe breadth."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    diag = envelopes.RIPPLE_DIAGONAL_ENVELOPE_MATRIX
    yaw = envelopes.RIPPLE_YAW_ENVELOPE_MATRIX
    check(set(diag) == {
        "compass_ripple_diag_fwd_left",
        "compass_ripple_diag_fwd_right",
        "compass_ripple_diag_rev_left",
        "compass_ripple_diag_rev_right",
    }, "ripple diagonal cases")
    check(set(yaw) == {"ripple_turn_in_place", "ripple_turn_in_place_negative"},
          "ripple yaw cases")
    check(diag["compass_ripple_diag_fwd_left"]["direction"] == "+X+Y", "fwd left")
    check(diag["compass_ripple_diag_fwd_right"]["direction"] == "+X-Y", "fwd right")
    check(diag["compass_ripple_diag_rev_left"]["direction"] == "-X+Y", "rev left")
    check(diag["compass_ripple_diag_rev_right"]["direction"] == "-X-Y", "rev right")
    check(yaw["ripple_turn_in_place"]["yaw_radps"] == 0.45, "+yaw")
    check(yaw["ripple_turn_in_place_negative"]["yaw_radps"] == -0.45, "−yaw")
    for field in envelopes.RIPPLE_DIAGONAL_ENVELOPE_RETAINS:
        check(field in envelopes.RIPPLE_DIAGONAL_ENVELOPE_RETAINS, f"diag {field}")
    for field in (
        "yaw_delta_abs_min_rad",
        "commanded_yaw_direction",
        "net_displacement_m_max",
        "path_length_m_max",
        "stride_count_min",
        "fault_free",
    ):
        check(field in envelopes.RIPPLE_YAW_ENVELOPE_RETAINS, f"yaw {field}")

    payload = envelopes.catalogue()
    check(payload["ripple_diagonal_envelope_matrix"] == diag, "embeds diag matrix")
    check(payload["ripple_yaw_envelope_matrix"] == yaw, "embeds yaw matrix")
    check(payload["default_profile_stub"]["ripple_role"] == "fixed_gait_breadth_not_default",
          "still not default")
    by_id = {row["id"]: row for row in payload["points"]}
    for row_id, case, direction in (
        ("ripple-diagonal-fwd-left-compass", "compass_ripple_diag_fwd_left", "+X+Y"),
        ("ripple-diagonal-fwd-right-compass", "compass_ripple_diag_fwd_right", "+X-Y"),
        ("ripple-diagonal-rev-left-compass", "compass_ripple_diag_rev_left", "-X+Y"),
        ("ripple-diagonal-rev-right-compass", "compass_ripple_diag_rev_right", "-X-Y"),
    ):
        check(by_id[row_id]["status"] == "mapped", f"{row_id} mapped")
        check(by_id[row_id]["case"] == case, f"{row_id} case")
        check(by_id[row_id]["axes"]["direction"] == direction, f"{row_id} dir")
        check(by_id[row_id]["limiting_mechanism"] == "lateral_tracking_and_clearance",
              f"{row_id} mech")
    for row_id, case, yaw_rate in (
        ("ripple-yaw-positive-regression", "ripple_turn_in_place", 0.45),
        ("ripple-yaw-negative-regression", "ripple_turn_in_place_negative", -0.45),
    ):
        check(by_id[row_id]["status"] == "mapped", f"{row_id} mapped")
        check(by_id[row_id]["case"] == case, f"{row_id} case")
        check(by_id[row_id]["axes"]["yaw_radps"] == yaw_rate, f"{row_id} yaw")
        check(by_id[row_id]["limiting_mechanism"] == "translation_and_path_bounds",
              f"{row_id} mech")

    cat = catalogue.catalogue()
    check(cat["ripple_diagonal_envelope_matrix"] == diag, "§2 exposes diag")
    check(cat["ripple_yaw_envelope_matrix"] == yaw, "§2 exposes yaw")


def test_wave_strafe_envelope_retains():
    """§3 WAVE ±Y strafe names retain fields and compass cases."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    matrix = envelopes.WAVE_STRAFE_ENVELOPE_MATRIX
    retains = envelopes.WAVE_STRAFE_ENVELOPE_RETAINS
    check(set(matrix) == {"compass_wave_strafe_left", "compass_wave_strafe_right"},
          "wave strafe matrix cases")
    check(matrix["compass_wave_strafe_left"]["direction"] == "+Y", "+Y left")
    check(matrix["compass_wave_strafe_right"]["direction"] == "-Y", "−Y right")
    check(matrix["compass_wave_strafe_left"]["speed_mps"] == 0.05, "left speed")
    check(matrix["compass_wave_strafe_right"]["speed_mps"] == 0.05, "right speed")
    check(abs(matrix["compass_wave_strafe_left"]["heading_rad"] - 1.5707963267948966) < 1e-12,
          "+Y heading π/2")
    check(abs(matrix["compass_wave_strafe_right"]["heading_rad"] + 1.5707963267948966) < 1e-12,
          "−Y heading −π/2")
    for field in (
        "max_commanded_tracking_error_m",
        "max_contact_anchor_max_drift_m",
        "max_contact_tracking_error_m",
        "min_fk_foot_tip_world_z_m",
        "fault_free",
    ):
        check(field in retains, f"missing wave-strafe retain {field}")

    payload = envelopes.catalogue()
    check(payload["wave_strafe_envelope_matrix"] == matrix,
          "envelope catalogue embeds wave strafe matrix")
    check(set(payload["wave_strafe_envelope_retains"]) == set(retains),
          "envelope catalogue embeds wave strafe retains")
    by_id = {row["id"]: row for row in payload["points"]}
    for row_id, case, direction in (
        ("wave-strafe-left-compass", "compass_wave_strafe_left", "+Y"),
        ("wave-strafe-right-compass", "compass_wave_strafe_right", "-Y"),
    ):
        check(by_id[row_id]["status"] == "mapped", f"{row_id} mapped")
        check(by_id[row_id]["case"] == case, f"{row_id} case")
        check(by_id[row_id]["axes"]["direction"] == direction, f"{row_id} direction")
        check(by_id[row_id]["axes"]["speed_mps"] == 0.05, f"{row_id} speed")
        check(by_id[row_id]["limiting_mechanism"] == "lateral_tracking_and_clearance",
              f"{row_id} limiting mechanism")
        for field in retains:
            check(field in by_id[row_id]["margins"], f"{row_id} margins include {field}")

    cat = catalogue.catalogue()
    check(cat["wave_strafe_envelope_matrix"] == matrix,
          "§2 catalogue exposes WAVE strafe envelope matrix")


def test_ripple_breadth_envelope_retains():
    """§3 RIPPLE reverse + ±Y strafe breadth beyond the slow +X seed."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    matrix = envelopes.RIPPLE_BREADTH_ENVELOPE_MATRIX
    retains = envelopes.RIPPLE_BREADTH_ENVELOPE_RETAINS
    check(set(matrix) == {
        "compass_ripple_backward",
        "compass_ripple_strafe_left",
        "compass_ripple_strafe_right",
    }, "ripple breadth matrix cases")
    check(matrix["compass_ripple_backward"]["direction"] == "-X", "reverse −X")
    check(matrix["compass_ripple_backward"]["speed_mps"] == 0.06, "reverse speed")
    check(matrix["compass_ripple_strafe_left"]["direction"] == "+Y", "+Y left")
    check(matrix["compass_ripple_strafe_right"]["direction"] == "-Y", "−Y right")
    check(matrix["compass_ripple_strafe_left"]["speed_mps"] == 0.05, "left speed")
    check(matrix["compass_ripple_strafe_right"]["speed_mps"] == 0.05, "right speed")
    check(abs(matrix["compass_ripple_backward"]["heading_rad"] - 3.141592653589793) < 1e-12,
          "reverse heading π")
    check(abs(matrix["compass_ripple_strafe_left"]["heading_rad"] - 1.5707963267948966) < 1e-12,
          "+Y heading π/2")
    check(abs(matrix["compass_ripple_strafe_right"]["heading_rad"] + 1.5707963267948966) < 1e-12,
          "−Y heading −π/2")
    for field in (
        "max_commanded_tracking_error_m",
        "max_contact_anchor_max_drift_m",
        "max_contact_tracking_error_m",
        "min_fk_foot_tip_world_z_m",
        "fault_free",
    ):
        check(field in retains, f"missing ripple-breadth retain {field}")

    payload = envelopes.catalogue()
    check(payload["ripple_breadth_envelope_matrix"] == matrix,
          "envelope catalogue embeds ripple breadth matrix")
    check(set(payload["ripple_breadth_envelope_retains"]) == set(retains),
          "envelope catalogue embeds ripple breadth retains")
    check(payload["default_profile_stub"]["ripple_role"] == "fixed_gait_breadth_not_default",
          "stub still not default")
    check(payload["default_profile_stub"]["defaults_promoted"] is False, "defaults off")
    by_id = {row["id"]: row for row in payload["points"]}
    for row_id, case, direction, mechanism in (
        ("ripple-slow-reverse-compass", "compass_ripple_backward", "-X",
         "forward_tracking_and_clearance"),
        ("ripple-strafe-left-compass", "compass_ripple_strafe_left", "+Y",
         "lateral_tracking_and_clearance"),
        ("ripple-strafe-right-compass", "compass_ripple_strafe_right", "-Y",
         "lateral_tracking_and_clearance"),
    ):
        check(by_id[row_id]["status"] == "mapped", f"{row_id} mapped")
        check(by_id[row_id]["case"] == case, f"{row_id} case")
        check(by_id[row_id]["axes"]["direction"] == direction, f"{row_id} direction")
        check(by_id[row_id]["limiting_mechanism"] == mechanism, f"{row_id} mechanism")
        for field in retains:
            check(field in by_id[row_id]["margins"], f"{row_id} margins include {field}")

    cat = catalogue.catalogue()
    check(cat["ripple_breadth_envelope_matrix"] == matrix,
          "§2 catalogue exposes RIPPLE breadth envelope matrix")


def test_governor_refusal_envelope_retains():
    """§3 governor refusal boundaries name retain fields and cases."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    matrix = envelopes.GOVERNOR_REFUSAL_ENVELOPE_MATRIX
    check(set(matrix) == {"aggressive_governor", "command_timeout_fallback"},
          "refusal matrix cases")
    check(matrix["aggressive_governor"]["refusal_kind"] == "soft_scale",
          "aggressive soft scale")
    check(matrix["command_timeout_fallback"]["refusal_kind"] == "hard_timeout",
          "timeout hard stop")
    check(matrix["aggressive_governor"]["speed_mps"] == 0.28, "aggressive speed")
    for field in (
        "min_command_scale",
        "min_cadence_scale",
        "max_governed_speed_mps",
        "stride_count",
        "fault_free",
    ):
        check(field in envelopes.GOVERNOR_REFUSAL_ATTENUATION_RETAINS,
              f"missing attenuation retain {field}")
    for field in (
        "COMMAND_TIMEOUT",
        "SAFE_IDLE",
        "first_fault_step",
        "path_length_m_max_after_fault",
        "net_displacement_m_max_after_fault",
    ):
        check(field in envelopes.GOVERNOR_REFUSAL_TIMEOUT_RETAINS,
              f"missing timeout retain {field}")

    payload = envelopes.catalogue()
    check(payload["governor_refusal_envelope_matrix"] == matrix,
          "envelope catalogue embeds refusal matrix")
    by_id = {row["id"]: row for row in payload["points"]}
    agg = by_id["governor-refusal-aggressive-attenuation"]
    check(agg["status"] == "mapped", "aggressive mapped")
    check(agg["case"] == "aggressive_governor", "aggressive case")
    check(agg["limiting_mechanism"] == "command_and_cadence_scale",
          "aggressive mechanism")
    for field in envelopes.GOVERNOR_REFUSAL_ATTENUATION_RETAINS:
        check(field in agg["margins"], f"aggressive margins include {field}")
    timeout = by_id["governor-refusal-command-timeout"]
    check(timeout["status"] == "mapped", "timeout mapped")
    check(timeout["case"] == "command_timeout_fallback", "timeout case")
    check(timeout["limiting_mechanism"] == "intent_freshness_timeout",
          "timeout mechanism")
    for field in envelopes.GOVERNOR_REFUSAL_TIMEOUT_RETAINS:
        check(field in timeout["margins"], f"timeout margins include {field}")

    cat = catalogue.catalogue()
    check(cat["governor_refusal_envelope_matrix"] == matrix,
          "§2 catalogue exposes governor refusal envelope matrix")


def test_limiting_leg_envelope_retains():
    """§3 limiting-leg retains are set where walk_distance evidence exists."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433

    check(envelopes.LIMITING_LEG_NAMES == ("R3", "L3", "R2", "L2", "R1", "L1"),
          "LegID name order")
    evidence = envelopes.LIMITING_LEG_EVIDENCE
    check(evidence["forward_walk"]["limiting_leg"] == 5, "forward L1 index")
    check(evidence["forward_walk"]["limiting_leg_name"] == "L1", "forward L1 name")
    check(evidence["reverse_walk"]["limiting_leg"] == 1, "reverse L3 index")
    check(evidence["reverse_walk"]["limiting_leg_name"] == "L3", "reverse L3 name")
    for field in (
        "limiting_leg_by_workspace_hits",
        "limiting_leg_name_by_workspace_hits",
        "loaded_stance_workspace_limited_samples",
        "loaded_stance_slew_limited_samples",
        "loaded_stance_stroke_limited_samples",
        "workspace_hit_reach_samples",
    ):
        check(field in envelopes.LIMITING_LEG_ENVELOPE_RETAINS, f"missing {field}")

    payload = envelopes.catalogue()
    check(payload["limiting_leg_evidence"] == evidence, "catalogue embeds evidence")
    check(payload["section3_readiness"]["default_profile_table_ready"] is False,
          "§3 not yet default-profile ready")
    by_id = {row["id"]: row for row in payload["points"]}
    fwd = by_id["tripod-forward-walk-distance"]
    rev = by_id["tripod-reverse-walk-distance"]
    check(fwd["limiting_leg"] == 5 and fwd["limiting_leg_name"] == "L1", "fwd leg")
    check(rev["limiting_leg"] == 1 and rev["limiting_leg_name"] == "L3", "rev leg")
    check(fwd["limiting_mechanism"] == "workspace_reach", "fwd mechanism")
    check(rev["limiting_mechanism"] == "workspace_reach", "rev mechanism")
    with_leg = [row for row in payload["points"] if row.get("limiting_leg") is not None]
    check(len(with_leg) == 2, "only evidence-backed points set limiting_leg")
    for row in with_leg:
        for field in envelopes.LIMITING_LEG_ENVELOPE_RETAINS:
            check(field in row["margins"], f"{row['id']} margins include {field}")


def test_cadence_envelope_retains():
    """§3 cadence axis maps speed-coupled default Hz plus governor-scaled boundary."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    matrix = envelopes.CADENCE_ENVELOPE_MATRIX
    check(set(matrix) == {"forward_walk", "reverse_walk", "aggressive_governor"},
          "cadence matrix cases")
    check(matrix["forward_walk"]["cadence_kind"] == "scheduler_default", "fwd kind")
    check(matrix["reverse_walk"]["cadence_kind"] == "scheduler_default", "rev kind")
    check(matrix["aggressive_governor"]["cadence_kind"] == "governor_scaled",
          "aggressive kind")
    check(abs(matrix["forward_walk"]["mean_gait_frequency_hz"] - 0.789904) < 1e-9,
          "fwd mean gait hz")
    check(abs(matrix["reverse_walk"]["mean_gait_frequency_hz"] - 0.789943) < 1e-9,
          "rev mean gait hz")
    check(abs(matrix["aggressive_governor"]["min_cadence_scale"] - 0.84996) < 1e-9,
          "aggressive min cadence")
    for field in ("mean_gait_frequency_hz", "mean_governor_cadence_scale"):
        check(field in envelopes.CADENCE_DEFAULT_ENVELOPE_RETAINS, f"default {field}")
    check("min_cadence_scale" in envelopes.CADENCE_GOVERNOR_ENVELOPE_RETAINS,
          "governor retain")

    payload = envelopes.catalogue()
    check(payload["cadence_envelope_matrix"] == matrix, "catalogue embeds cadence")
    check(payload["section3_readiness"]["default_profile_table_ready"] is False,
          "§3 still not default-profile ready")
    by_id = {row["id"]: row for row in payload["points"]}
    fwd = by_id["tripod-forward-walk-distance"]
    rev = by_id["tripod-reverse-walk-distance"]
    agg = by_id["governor-refusal-aggressive-attenuation"]
    check(fwd["axes"]["cadence"] == "scheduler_default", "fwd cadence label")
    check(rev["axes"]["cadence"] == "scheduler_default", "rev cadence label")
    check(abs(fwd["axes"]["cadence_hz"] - 0.789904) < 1e-9, "fwd cadence_hz")
    check(abs(rev["axes"]["cadence_hz"] - 0.789943) < 1e-9, "rev cadence_hz")
    for field in envelopes.CADENCE_DEFAULT_ENVELOPE_RETAINS:
        check(field in fwd["margins"], f"fwd margins include {field}")
        check(field in rev["margins"], f"rev margins include {field}")
    check(agg["axes"]["cadence"] == "governor_scaled", "aggressive cadence label")
    for field in envelopes.CADENCE_GOVERNOR_ENVELOPE_RETAINS:
        check(field in agg["margins"], f"aggressive margins include {field}")

    cat = catalogue.catalogue()
    check(cat["cadence_envelope_matrix"] == matrix,
          "§2 catalogue exposes cadence envelope matrix")


def test_independent_cadence_sweep_blocker_and_host_substitute():
    """§3 independent Hz plant sweep is blocked; host substitute is catalogued."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    blocker = envelopes.INDEPENDENT_CADENCE_SWEEP_BLOCKER
    check(blocker["plant_sweep_possible"] is False, "plant sweep blocked")
    check(blocker["substitute"] == "host_forced_cadence_scale_at_fixed_requested_speed",
          "substitute name")
    sweep = envelopes.INDEPENDENT_CADENCE_HOST_SWEEP
    check(sweep["fixed_requested_speed_mps"] == 0.20, "fixed requested speed")
    check(len(sweep["points"]) == 3, "three host sweep points")
    scales = [row["cadence_scale"] for row in sweep["points"]]
    hz = [row["stride_phase_rate_hz"] for row in sweep["points"]]
    check(scales == [1.0, 0.85, 0.60], "cadence_scale ladder")
    check(hz[0] > hz[1] > hz[2], "Hz falls with cadence_scale")
    check(abs(hz[0] - 0.965685) < 1e-6, "scale=1 Hz")
    check(abs(hz[1] - 0.820833) < 1e-6, "scale=0.85 Hz")
    check(abs(hz[2] - 0.579411) < 1e-6, "scale=0.60 Hz")
    for field in (
        "fixed_requested_speed_mps",
        "cadence_scale",
        "stride_phase_rate_hz",
        "requested_vx_mps",
    ):
        check(field in envelopes.INDEPENDENT_CADENCE_HOST_RETAINS, f"retain {field}")

    payload = envelopes.catalogue()
    check(payload["independent_cadence_sweep_blocker"] == blocker, "embeds blocker")
    check(payload["independent_cadence_host_sweep"] == sweep, "embeds host sweep")
    by_id = {row["id"]: row for row in payload["points"]}
    row = by_id["tripod-independent-cadence-host-sweep"]
    check(row["status"] == "inventory", "substitute is inventory not admit")
    check(row["case"] == "independent_cadence_host_sweep", "case id")
    check(row["limiting_mechanism"] == "no_independent_hz_knob", "mechanism")
    for field in envelopes.INDEPENDENT_CADENCE_HOST_RETAINS:
        check(field in row["margins"], f"margins include {field}")

    cat = catalogue.catalogue()
    check(cat["independent_cadence_sweep_blocker"] == blocker,
          "§2 catalogue exposes independent-cadence blocker")
    check(cat["independent_cadence_host_sweep"] == sweep,
          "§2 catalogue exposes independent-cadence host sweep")


def test_default_profile_and_rollback_stubs():
    """§3 observation-only default + rollback stubs name config without promoting."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import list_gait_operating_envelopes as envelopes  # noqa: WPS433
    import list_qualification_catalogue as catalogue  # noqa: WPS433

    default = envelopes.DEFAULT_PROFILE_STUB
    rollback = envelopes.ROLLBACK_PROFILE_STUB
    check(default["name"] == "level_floor_sim_candidate_v0", "default name")
    check(rollback["name"] == "level_floor_sim_rollback_v0", "rollback name")
    check(default["rollback_profile"] == rollback["name"], "rollback pointer")
    check(default["defaults_promoted"] is False, "default not promoted")
    check(default["release_ready"] is False, "default not release-ready")
    check(rollback["defaults_promoted"] is False, "rollback not promoted")
    check(rollback["release_ready"] is False, "rollback not release-ready")
    check(default["primary_gait"] == "TRIPOD", "default primary TRIPOD")
    check(rollback["primary_gait"] == "WAVE", "rollback primary WAVE")
    check(default["supported"]["tripod_forward_speed_mps_nominal"] == 0.08,
          "nominal forward")
    check(default["supported"]["tripod_forward_speed_mps_upper_mapped"] == 0.20,
          "upper mapped forward")
    check(rollback["supported"]["tripod_forward_speed_mps_max"] == 0.06,
          "rollback caps TRIPOD")

    payload = envelopes.catalogue()
    check(payload["default_profile_stub"] == default, "catalogue embeds default")
    check(payload["rollback_profile_stub"] == rollback, "catalogue embeds rollback")
    ready = payload["section3_readiness"]
    check(ready["default_profile_table_ready"] is False, "table not release-ready")
    check(ready["default_profile_stub_published"] is True, "stub published")
    check(ready["section3_pause_for_section5_ok"] is True, "may pause for §5")
    by_id = {row["id"]: row for row in payload["points"]}
    for pid in default["envelope_point_ids"]:
        check(pid in by_id, f"default cites existing point {pid}")
    for pid in rollback["envelope_point_ids"]:
        check(pid in by_id, f"rollback cites existing point {pid}")

    cat = catalogue.catalogue()
    check(cat["default_profile_stub"] == default, "§2 exposes default stub")
    check(cat["rollback_profile_stub"] == rollback, "§2 exposes rollback stub")


def test_couple_live_alternate_loaded():
    commits = [
        {"event": "commit", "leg": 1, "at_ms": 45810.0, "touchdown_applied": True},
        {"event": "commit", "leg": 2, "at_ms": 47000.0, "touchdown_applied": False},
    ]
    verified = {"leg": 1, "commit_ms": 45810.0, "deadline_ms": 46025.0,
                "end_ms": 46020.0, "verified": True}
    timeout = {"leg": 1, "commit_ms": 45810.0, "deadline_ms": 46025.0,
               "end_ms": 46025.0, "verified": False}
    applied, coupled = couple_live_alternate_loaded(commits, [verified])
    check(len(applied) == 1 and len(coupled) == 1, "verified landing couples to alternate commit")
    applied, coupled = couple_live_alternate_loaded(commits, [timeout])
    check(len(applied) == 1 and not coupled,
          "timeout landing must not couple as a positive score")
    applied, coupled = couple_live_alternate_loaded(
        [{"event": "commit", "leg": 1, "at_ms": 1.0, "touchdown_applied": False}],
        [verified])
    check(not applied and not coupled, "baseline-only commits stay uncoupled")


def test_loaded_rise_observations():
    commit = {"event": "commit", "leg": 4, "at_ms": 0.0, "slot_ms": 20.0, "loaded_window_ms": 50.0}
    end = {"event": "end", "leg": 4, "commit_ms": 0.0, "at_ms": 20.0, "outcome": "missed_lift"}
    grounded = (0.0001, 0.010, True)
    clear = (0.003, 0.0, False)
    frames = {sequence: (0.0, (grounded,) * 6) for sequence in range(2, 6)}

    proof, = loaded_owned_wave_landings([commit, end], frames)
    check(proof["rise_observation"] == {"kind": "clearance_unconfirmed_through", "elapsed_ms": 20.0}
          and not proof["verified"], "a supported but missed lift has a censored observation")

    end["outcome"] = "support_lost"
    proof, = loaded_owned_wave_landings([commit, end], frames)
    check(proof["rise_observation"] is None, "an interrupted lift cannot bound the supported trajectory")

    end["outcome"] = "landed"
    for sequence in (2, 3):
        feet = list(frames[sequence][1])
        feet[4] = clear
        frames[sequence] = 0.0, tuple(feet)
    proof, = loaded_owned_wave_landings([commit, end], frames)
    check(proof["verified"] and proof["rise_observation"] == {
        "kind": "observed_clearance", "elapsed_ms": 10.0},
        "record physical time to the second consecutive clearance sample")
    del frames[3]
    end["outcome"] = "missed_lift"
    proof, = loaded_owned_wave_landings([commit, end], frames)
    check(proof["rise_observation"] is None and not proof["verified"],
          "a missing physics observation cannot turn into a usable time bound")


def test_staged_departure_requires_clearance_at_cutoff():
    commit = {"event": "commit", "leg": 2, "at_ms": 0.0, "slot_ms": 25.0,
              "loaded_window_ms": 50.0, "staged_cutoff_ms": 15.0}
    end = {"event": "end", "leg": 2, "commit_ms": 0.0, "at_ms": 25.0, "outcome": "landed"}
    grounded = (.0001, .010, True)
    clear = (.003, 0.0, False)
    def frame(donor):
        return 0.0, (grounded, grounded, donor, grounded, grounded, grounded)
    frames = {k: frame(grounded) for k in range(2, 7)}
    frames[2] = frames[3] = frame(clear)
    proof, = loaded_owned_wave_landings([commit, end], frames)
    check(proof["clearance_confirmed_ms"] == 10.0 and proof["loaded_at_end"] and not proof["verified"],
          "transient clearance followed by contact cannot qualify a staged landing")
    check(proof["rise_observation"] == {"kind": "no_clearance_at_departure", "elapsed_ms": 15.0},
          "the cutoff failure must survive inspection of an earlier clearance")
    frames[2] = frame(grounded)
    frames[4] = frame(clear)
    proof, = loaded_owned_wave_landings([commit, end], frames)
    check(proof["verified"] and proof["rise_observation"] == {"kind": "observed_clearance", "elapsed_ms": 15.0},
          "two consecutive clear samples reaching the cutoff do qualify")
    del frames[3]
    proof, = loaded_owned_wave_landings([commit, end], frames)
    check(not proof["verified"] and proof["staged_departure"]["clear_at_cutoff"] is None,
          "missing pre-cutoff sample cannot confirm staged clearance")


def test_tripod_receiver_interval_and_overlap_are_observational():
    receiving = 56
    alternate = 52
    both_triangles = (1 << receiving) | (1 << alternate)
    frames = {seq: (0.0, loaded_feet()) for seq in range(2, 11)}

    def support(seq, loaded, triangles, interval_loaded, interval_triangles):
        return (f"[tripod-return-support] time_us={time_us(seq)} sample={seq} donor=0 "
                f"receiving={receiving} loaded={loaded} triangles={triangles} "
                f"interval_loaded={interval_loaded} interval_triangles={interval_triangles}")

    messages = [
        f"[tripod-measured-book] time_us={time_us(2)} donor=0",
        f"[tripod-measured-group] time_us={time_us(3)} donor=0 group=3,4,5",
        f"[tripod-measured-launch] time_us={time_us(4)} donor=0",
        support(5, 60, both_triangles, 60, both_triangles),
        support(6, 60, both_triangles, 60, both_triangles),
        support(7, 48, 0, 56, 1 << receiving),
        support(8, 48, 0, 48, 0),
        support(10, 60, both_triangles, 60, both_triangles),
        f"[tripod-measured-end] time_us={time_us(10)} donor=0 outcome=2",
    ]
    report, = audit_measured_tripod_returns(io.BytesIO("\n".join(messages).encode()), frames, [])
    geometry = report["receiver_geometry_continuity"]
    check(not report["verified"], "interval observations must preserve a failed departure verdict")
    check(geometry["unobserved_samples"] == 1 and geometry["no_triangle_samples"] == 2 and
          geometry["interval_only_samples"] == 1 and geometry["no_interval_triangle_samples"] == 1,
          "missing samples, endpoint gaps and absent interval support are distinct")
    check(geometry["two_sample_alternate_overlap_samples"] == 1 and
          geometry["first_alternate_overlap_sample"] == 6,
          "overlap needs the booked and same alternate triangles on two adjacent samples")


def test_wave_fallback_requires_achieved_motion_and_loaded_return():
    events = [
        {"at_ms": 0, "mode": "WALK", "gait": "TRIPOD", "speed_mps": .05, "heading_rad": 0.0},
        {"at_ms": 20, "mode": "STAND", "gait": "TRIPOD", "speed_mps": 0.0, "heading_rad": 0.0},
    ]
    frames = {seq: (0.0, loaded_feet()) for seq in range(1, 6)}
    progress = [{"start_ms": 0, "coverage": 1.0, "progress_ratio": .45}]
    swings = [{"start_ms": 5.0, "peak_middle_m": .003}]
    landing = {"commit_ms": 5.0, "end_ms": 15.0, "verified": True}
    support = 1 << 38
    rows = [{"kind": "contact_wave_fallback", "schema_version": 1, "sample_id": seq,
             "time_us": time_us(seq), "braking": seq == 1, "confirmed_support": support if seq > 1 else 0,
             "demand_scale": 0.0 if seq == 1 else .5, "walking": True}
            for seq in range(1, 5)]

    def assess(rows, landings):
        log = io.BytesIO("\n".join(json.dumps(row, separators=(",", ":")) for row in rows).encode())
        verdict, = audit_contact_wave_fallback(log, frames, events, progress, swings, landings)
        return verdict

    verdict = assess(rows, [landing])
    check(verdict["controlled_continuation"] and verdict["effective_gait"] == "WAVE",
          "loaded motion with a verified return must be scored as WAVE")
    check(not assess(rows, [])["controlled_continuation"],
          "translation in fallback must include a verified WAVE touchdown")
    check(not assess(rows[:2], [landing])["controlled_continuation"],
          "an aborted fallback cannot pass on a short high-progress prefix")
    rows[1].update(braking=True, demand_scale=0.0)
    check(assess(rows, [landing])["braking_departures"] == 1 and
          not assess(rows, [landing])["controlled_continuation"],
          "an unprotected departure during braking cannot qualify")
    for row in rows:
        row.update(braking=True, demand_scale=0.0, confirmed_support=0)
    check(not assess(rows, [landing])["controlled_continuation"],
          "holding through the segment must be distinguished from continuation")


def test_serial_wave_lifts_require_independent_raw_evidence():
    frames = {seq: (0.0, loaded_feet()) for seq in range(1, 48)}
    rows = []
    support = (1 << 1) | (1 << 3) | (1 << 4)
    for leg, start, end in ((0, 18, 23), (2, 42, 47)):
        for seq in (start - 1, start):
            frames[seq][1][leg] = foot(impulse=0.0)
        for seq in (start + 1, start + 2):
            frames[seq][1][leg] = foot(height=.004, impulse=0.0, contact=False)
        common = {"schema_version": 1, "leg": leg}
        rows.append(dict(kind="contact_wave_owned_start", **common, time_us=time_us(start),
                         sample_id=start, support_mask=support))
        rows.append(dict(kind="contact_wave_owned_end", **common, time_us=time_us(end),
                         sample_id=end, landed=True, outcome=1))
        for seq in range(start + 1, end + 1):
            rows.append(dict(kind="contact_wave_owned_clearance", **common, sample_id=seq,
                             clearance_m=frames[seq][1][leg][0]))
        for seq in range(start, end):
            for other in range(6):
                rows.append({"kind": "foothold_reach_trace", "schema_version": 1,
                             "sample_id": seq, "leg": other, "planned_stance": other != leg})

    def assess(*, require_reacquired_support=False, allow_receiver_dwell=False):
        log = io.BytesIO("\n".join(json.dumps(row, separators=(",", ":")) for row in rows).encode())
        return audit_serial_wave_lifts(log, frames, require_reacquired_support=require_reacquired_support,
                                       allow_receiver_dwell=allow_receiver_dwell)

    check(assess()["two_verified_lifts"], "two independent measured lifts must pass the probe")

    check(not assess(require_reacquired_support=True)["two_verified_lifts"],
          "a reacquired lift requires a certificate for its release sample")
    certificates = [
        {"kind": "pending_wave_capture", "schema_version": 1, "sample_id": seq, "time_us": time_us(seq),
         "stage": "brake", "sustained_triangles": (1 << support) if seq in (18, 42) else 0}
        for seq in range(1, 48)
    ]
    rows.extend(certificates)
    check(assess(require_reacquired_support=True)["two_verified_lifts"],
          "a fresh certificate and independent continuous load must admit the proof")
    frames[10][1][1] = foot(impulse=0.0)
    check(not assess(require_reacquired_support=True)["two_verified_lifts"],
          "a gap in the support dwell must invalidate the reacquired lift even if the certificate is emitted")
    frames[10][1][1] = foot()
    first_start = next(row for row in rows if row["kind"] == "contact_wave_owned_start")
    backup = (1 << 2) | (1 << 4) | (1 << 5)
    first_start["backup_mask"] = backup
    check(not assess(require_reacquired_support=True)["two_verified_lifts"],
          "a prepared backup must have its own same-sample certificate")
    certificates[17]["sustained_triangles"] |= 1 << backup
    check(assess(require_reacquired_support=True)["two_verified_lifts"],
          "a prepared backup with independently measured dwell must qualify")
    frames[10][1][5] = foot(impulse=0.0)
    backed = assess(require_reacquired_support=True)
    check(not backed["two_verified_lifts"] and backed["steps"][0]["reacquired_support_verified"] and
          not backed["steps"][0]["backup_support_verified"],
          "primary load alone cannot cover a missing backup load sample")
    frames[10][1][5] = foot()
    second_start = next(row for row in rows if row["kind"] == "contact_wave_owned_start" and row["leg"] == 2)
    second_start["receiver_dwell"] = True
    held = [{"kind": "foothold_reach_trace", "schema_version": 1, "sample_id": seq,
             "leg": leg, "planned_stance": True, "stance_kinematics": True}
            for seq in range(25, 42) for leg in range(6)]
    rows.extend(held)

    def receiver_proof():
        return assess(require_reacquired_support=True, allow_receiver_dwell=True)["two_verified_lifts"]

    frames[31][1][5] = foot(height=.0005, impulse=0.0, contact=False)
    check(receiver_proof(), "a held, near-plane non-receiver can lack an intermediate endpoint")
    for seq, leg, sample in (
        (31, 5, foot(height=.0011, impulse=0.0, contact=False)),
        (31, 1, foot(height=.0005, impulse=0.0, contact=False)),
        (42, 5, foot(height=.0005, impulse=0.0, contact=False)),
        (41, 2, foot(height=.0005, impulse=0.0, contact=False)),
    ):
        previous = frames[seq][1][leg]
        frames[seq][1][leg] = sample
        check(not receiver_proof(), "receiver contact, plane band, and release endpoints must be checked")
        frames[seq][1][leg] = previous
    held[0]["stance_kinematics"] = False
    check(not receiver_proof(), "missing issued stance invalidates receiver dwell")
    for row in held:
        rows.remove(row)
    frames[31][1][5] = foot()
    second_start.pop("receiver_dwell")
    first_start.pop("backup_mask")
    certificates[17]["sustained_triangles"] = 0
    certificates[16]["sustained_triangles"] = 1 << support
    check(not assess(require_reacquired_support=True)["two_verified_lifts"],
          "a prior certificate cannot authorize the current release")
    for row in certificates:
        rows.remove(row)
    frames[47][1][2] = foot(impulse=0.0)
    check(not assess()["two_verified_lifts"], "reported landing must have two loaded raw samples")
    frames[47][1][2] = foot()
    clearance = next(row for row in rows if row["kind"] == "contact_wave_owned_clearance")
    matched_gap = clearance["clearance_m"]
    clearance["clearance_m"] += .0005
    check(not assess()["two_verified_lifts"], "clearance used by the owner must agree with the physics trace")
    clearance["clearance_m"] = matched_gap
    rows.remove(clearance)
    check(not assess()["two_verified_lifts"], "a missing clearance sample invalidates verification")
    rows.append(clearance)
    next(row for row in rows if row["kind"] == "foothold_reach_trace" and row["leg"] == 1)["planned_stance"] = False
    check(not assess()["two_verified_lifts"], "a competing departure invalidates ownership")


def test_withheld_approach_requires_issued_stance_and_raw_load():
    frames = {seq: (0.0, loaded_feet()) for seq in range(2, 8)}
    rows = []
    for seq in range(2, 8):
        rows.append({"kind": "foothold_reach_trace", "schema_version": 1, "leg": 4,
                     "sample_id": seq, "time_us": time_us(seq), "stance_kinematics": True,
                     "liftoff_safe": False, "planned_stance": seq in (2, 7)})
    for seq in range(3, 7):
        rows.append({"kind": "pending_wave_capture", "schema_version": 1,
                     "sample_id": seq, "time_us": time_us(seq), "stage": "approach", "approach_scale": 0.0})
    miss = {"leg": 4, "start_ms": 10.0, "end_ms": 30.0, "first_swing_command": None, "stance_kinematics_ms": 20.0}

    def assess():
        log = io.BytesIO("\n".join(json.dumps(r, separators=(",", ":")) for r in rows).encode())
        return audit_withheld_approach_slots(log, frames, [miss])

    frames[5][1][4] = foot(height=.0001, contact=False)
    check(assess()[0]["intervals_without_endpoint"] == 1,
          "a grounded load interval can explain one missing endpoint on a held foot")
    frames[4][1][4] = foot(contact=False)
    check(not assess(), "consecutive missing endpoints cannot prove a withheld slot")
    frames[4][1][4] = foot()
    frames[5][1][4] = foot(impulse=0.0, contact=False)
    check(not assess(), "missing interval load cannot prove a withheld slot")
    frames[5][1][4] = foot()
    miss["first_swing_command"] = {}
    check(not assess(), "an actual issued swing cannot be classified as held")
    miss["first_swing_command"] = None
    rows[2]["liftoff_safe"] = True
    check(not assess(), "a scheduled departure needs a recorded safety hold")


def test_owned_wave_timing_neighbors_shift_only_the_gait_change():
    nominal = tomllib.loads(scenario_for("wave-tripod-owned-steps"))
    requests = [event for event in nominal["events"] if event["at_ms"] == 39_000]
    check(len(requests) == 1, "nominal probe must have one request at 39 seconds")
    request = requests[0]
    check(request["gait"] == "TRIPOD", "the shifted event must be the TRIPOD request")
    for case, offset in (("wave-tripod-owned-steps-5-early", -5),
                         ("wave-tripod-owned-steps-5-late", 5)):
        expected = {**nominal, "events": [
            {**event, "at_ms": event["at_ms"] + offset} if event is request else event
            for event in nominal["events"]
        ]}
        actual = tomllib.loads(scenario_for(case))
        check(actual == expected, f"{case} must change only the request timing")


def main():
    test_positive_ownership_stop_restart()
    test_negative_missing_exposure()
    test_negative_competing_departure()
    test_negative_failed_restart()
    test_negative_premature_departure_before_load()
    test_batch5_route_matrix_contract()
    test_qualification_catalogue_stages()
    test_gait_operating_envelope_seeds()
    test_qualification_catalogue_includes_negative_yaw()
    test_wave_height_envelope_retains()
    test_tripod_joint_rate_envelope_retains()
    test_tripod_strafe_envelope_retains()
    test_tripod_diagonal_envelope_retains()
    test_tripod_reverse_diagonal_envelope_retains()
    test_ripple_slow_envelope_retains()
    test_ripple_breadth_envelope_retains()
    test_ripple_yaw_diagonal_envelope_retains()
    test_wave_strafe_envelope_retains()
    test_governor_refusal_envelope_retains()
    test_limiting_leg_envelope_retains()
    test_cadence_envelope_retains()
    test_independent_cadence_sweep_blocker_and_host_substitute()
    test_default_profile_and_rollback_stubs()
    test_couple_live_alternate_loaded()
    test_loaded_rise_observations()
    test_staged_departure_requires_clearance_at_cutoff()
    test_tripod_receiver_interval_and_overlap_are_observational()
    test_wave_fallback_requires_achieved_motion_and_loaded_return()
    test_serial_wave_lifts_require_independent_raw_evidence()
    test_withheld_approach_requires_issued_stance_and_raw_load()
    test_owned_wave_timing_neighbors_shift_only_the_gait_change()
    print("ok")


if __name__ == "__main__":
    main()
