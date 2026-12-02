#!/usr/bin/env python3
"""Host checks for the §5 stride / capacity observation catalogue."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))


def check(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def run_analyzer(*extra: str) -> dict:
    fixture = (
        ROOT
        / "hexapod-server/tests/fixtures/walk_capacity_trace_completed_strides.jsonl"
    )
    analyzer = ROOT / "scripts/analyze_completed_strides.py"
    proc = subprocess.run(
        [sys.executable, str(analyzer), *extra],
        input=fixture.read_text(encoding="utf-8"),
        capture_output=True,
        text=True,
        check=False,
    )
    check(proc.returncode == 0, f"analyzer failed ({extra}): {proc.stderr}")
    return json.loads(proc.stdout)


def test_catalogue() -> None:
    import list_stride_capacity_observation as catalogue  # noqa: WPS433

    payload = catalogue.catalogue()
    check(payload["defaults"] == "off", "defaults remain off")
    check(payload["physical"] == "deferred", "physical deferred")
    check(payload["leg_names"] == ["R3", "L3", "R2", "L2", "R1", "L1"], "LegID order")
    ids = {row["id"] for row in payload["accounting_categories"]}
    for required in (
        "commanded_stroke",
        "useful_stroke",
        "slip",
        "unload_wait_settle",
        "limiting_leg_mechanism",
        "limiting_joint_rate",
        "torque_headroom",
        "completed_stride_events",
        "limiter_ranking",
    ):
        check(required in ids, f"missing category {required}")
    for field in (
        "mean_loaded_stance_latched_length_m",
        "mean_loaded_stance_used_length_m",
        "loaded_stance_hold_samples",
        "mean_loaded_stance_pre_slew_sweep_mps",
    ):
        check(field in payload["walk_distance_stroke_fields"], f"missing field {field}")
    screens = {row["id"] for row in payload["screens"]}
    check("walk_distance_forward_metrics" in screens, "forward screen")
    check("opt_in_completed_stride_table" in screens, "completed-stride screen")
    check("opt_in_stride_servo_capacity_join" in screens, "servo join screen")
    check(
        "opt_in_actual_contact_boundary_strides" in screens,
        "actual-contact screen",
    )
    check("opt_in_servo_capacity" in screens, "servo capacity screen")
    check("opt_in_stride_limiter_ranking" in screens, "limiter ranking screen")
    check("opt_in_next_limiter_ab" in screens, "next-limiter A/B screen")
    check("opt_in_sustained_clearance_ab" in screens, "sustained/clearance A/B screen")
    useful = next(
        row for row in payload["accounting_categories"] if row["id"] == "useful_stroke"
    )
    check(useful["status"] == "available", "useful stroke available")
    check(
        "mean_loaded_stance_used_length_m" in useful["fields"],
        "useful stroke field",
    )
    completed = next(
        row
        for row in payload["accounting_categories"]
        if row["id"] == "completed_stride_events"
    )
    check(completed["status"] == "opt_in_available", "completed-stride available")
    check(
        completed["analyzer"] == "scripts/analyze_completed_strides.py",
        "completed-stride analyzer",
    )
    check(
        "torque_limiting_joint_name" in completed["fields"],
        "torque limiting joint field",
    )
    check(
        "planned_stance_fraction" in completed["fields"],
        "planned fraction field",
    )
    torque = next(
        row for row in payload["accounting_categories"] if row["id"] == "torque_headroom"
    )
    check(torque["status"] == "opt_in_available", "torque headroom joined")
    candidate = payload["intervention_candidate_v0"]
    check(
        candidate["name"] == "tripod_forward_workspace_stance_shift_v0",
        "candidate name",
    )
    check(candidate["defaults_promoted"] is False, "candidate not promoted")
    check(
        candidate["opt_in_flag"] == "HEXAPOD_NOMINAL_STANCE_SHIFT_SCREEN=1",
        "candidate flag",
    )
    check(
        payload["next_slice_recommendation"]
        == "physical-supply-deferred-keep-workspace-stance-shift-opt-in-frozen",
        "next slice",
    )
    next_limiters = {row["limiter"] for row in payload["next_limiter_candidates"]}
    check({"hold_wait", "stroke_clamp", "unload_delay"} <= next_limiters, "next limiters")
    hold = next(
        row for row in payload["next_limiter_candidates"] if row["limiter"] == "hold_wait"
    )
    check(hold["verdict"] == "diagnostic_only_not_intervention", "hold verdict")
    unload = next(
        row
        for row in payload["next_limiter_candidates"]
        if row["limiter"] == "unload_delay"
    )
    check(unload["verdict"] == "reject_for_unload_keep_default_off", "unload verdict")
    check(
        payload["workspace_candidate_broader_score"]["verdict"]
        == "keep_opt_in_only_tripod_pm_x",
        "workspace broader verdict",
    )
    check(
        payload["workspace_candidate_sustained_clearance_score"]["verdict"]
        == "keep_opt_in_only_after_sustained_clearance",
        "sustained/clearance verdict",
    )
    gap_ids = {row["id"] for row in payload["gaps"]}
    check("actual_contact_boundary_strides" not in gap_ids, "contact-boundary gap closed")
    check(
        "stance_shift_sustained_clearance" not in gap_ids,
        "sustained clearance gap closed",
    )
    check("physical_supply" in gap_ids, "physical supply remains")
    check("stance_shift_wave_risk" in gap_ids, "WAVE risk gap remains")


def test_completed_stride_fixture() -> None:
    payload = run_analyzer()
    check(payload["kind"] == "completed_stride_table", "kind")
    check(payload["boundary"] == "planned", "default boundary planned")
    check(payload["completed_strides"] == 2, "two completed strides")
    check(payload["by_leg"]["5"]["stride_count"] == 2, "L1 has two strides")
    check(payload["servo_capacity_samples"] > 0, "servo samples parsed")
    summary = payload["summary"]
    check(summary["mean_commanded_stroke_xy_m"] > 0.0, "commanded stroke")
    check(summary["mean_propulsion_stroke_m"] > 0.0, "propulsion stroke")
    check(0.0 < summary["mean_useful_over_commanded"] <= 1.0 + 1e-9, "useful ratio")
    check(summary["mean_unload_time_s"] is not None, "unload time present")
    check(summary["servo_joined_stride_count"] == 2, "both strides joined")
    first, second = payload["strides"]
    check(first["leg_name"] == "L1", "first stride leg")
    check(first["limiting_joint_name"] in ("coxa", "femur", "tibia"), "rate joint name")
    check(first["servo_capacity_joined"] is True, "first joined")
    check(first["torque_limiting_joint_name"] == "femur", "first torque limiter")
    check(first["torque_limiting_metric"] == "requested_over_available", "util metric")
    check(abs(first["peak_requested_over_available"] - 0.7) < 1e-9, "first util")
    check(first["torque_saturation_fraction"] == 0.0, "first unsaturated")
    check(second["torque_limiting_joint_name"] == "tibia", "second torque limiter")
    check(second["torque_limiting_metric"] == "saturation", "sat metric")
    check(second["peak_requested_over_available"] > 1.0, "second saturated util")


def test_limiter_ranking_snapshot() -> None:
    ranker = ROOT / "scripts/rank_stride_limiters.py"
    snapshot = (
        ROOT / "docs/contact-snapshots/completed-stride-table-forward-walk-20261202.json"
    )
    proc = subprocess.run(
        [sys.executable, str(ranker), str(snapshot)],
        capture_output=True,
        text=True,
        check=False,
    )
    check(proc.returncode == 0, f"ranker failed: {proc.stderr}")
    payload = json.loads(proc.stdout)
    check(payload["kind"] == "stride_limiter_ranking", "ranking kind")
    check(payload["defaults"] == "off", "ranking defaults off")
    check(payload["physical"] == "deferred", "physical deferred")
    check(payload["primary_limiter"] == "workspace_reach", "primary workspace")
    check(payload["ranked_limit_time"][0]["id"] == "workspace_reach", "limit-time #1")
    check(
        payload["intervention_candidate"]["selection"] == "selected",
        "candidate selected",
    )
    check(
        payload["intervention_candidate"]["defaults_promoted"] is False,
        "candidate not promoted",
    )
    check(len(payload["next_limiter_candidates"]) >= 3, "next limiter candidates")
    check(
        payload["workspace_candidate_broader_score"]["verdict"]
        == "keep_opt_in_only_tripod_pm_x",
        "broader workspace score",
    )
    check(
        payload["workspace_candidate_sustained_clearance_score"]["verdict"]
        == "keep_opt_in_only_after_sustained_clearance",
        "sustained/clearance score",
    )
    ab = (
        ROOT
        / "docs/contact-snapshots/stride-next-limiter-ab-forward-reverse-20261202.json"
    )
    check(ab.is_file(), "next-limiter A/B snapshot exists")
    ab_payload = json.loads(ab.read_text(encoding="utf-8"))
    check(ab_payload["kind"] == "stride_next_limiter_ab_snapshot", "ab kind")
    check(ab_payload["defaults"] == "off", "ab defaults off")
    check(len(ab_payload["experiments"]) >= 3, "ab experiments")
    sust = (
        ROOT
        / "docs/contact-snapshots/stride-sustained-clearance-ab-stance-shift-20261202.json"
    )
    check(sust.is_file(), "sustained/clearance A/B snapshot exists")
    sust_payload = json.loads(sust.read_text(encoding="utf-8"))
    check(
        sust_payload["kind"] == "stride_sustained_clearance_ab_snapshot",
        "sustained kind",
    )
    check(sust_payload["defaults"] == "off", "sustained defaults off")
    check(sust_payload["clearance"]["retain_ok"] is True, "clearance retain")
    check(
        sust_payload["sustained"]["forward_walk"]["retain_ok"] is True,
        "sustained forward retain",
    )
    check(
        sust_payload["sustained"]["reverse_walk"]["retain_ok"] is True,
        "sustained reverse retain",
    )
    check(
        sust_payload["verdict"] == "keep_opt_in_only_after_sustained_clearance",
        "sustained verdict",
    )


def test_actual_contact_boundary_fixture() -> None:
    payload = run_analyzer("--boundary", "actual_contact")
    check(payload["boundary"] == "actual_contact", "actual boundary")
    check(payload["contact_signal"] == "raw_contact", "raw contact signal")
    check(payload["min_airborne_samples"] == 3, "default airborne debounce")
    check(payload["min_contact_samples"] == 2, "default contact debounce")
    check(payload["completed_strides"] == 2, "two actual-contact strides")
    first, second = payload["strides"]
    check(first["boundary"] == "actual_contact", "first row boundary")
    check(first["unload_time_s"] == 0.0, "actual unload is zero by definition")
    check(first["stance_start_step"] == 0, "first actual stance start")
    check(first["touchdown_step"] == 9, "first actual touchdown")
    check(first["planned_stance_fraction"] < 1.0, "includes late contact beyond plan")
    check(second["touchdown_step"] == 18, "second actual touchdown")
    check(second["torque_limiting_joint_name"] == "tibia", "torque join still works")

    compare = run_analyzer("--boundary", "compare", "--summary-only")
    check(compare["kind"] == "completed_stride_boundary_compare", "compare kind")
    check(compare["planned"]["completed_strides"] == 2, "compare planned count")
    check(
        compare["actual_contact"]["completed_strides"] == 2,
        "compare actual count",
    )
    check("delta_actual_minus_planned" in compare, "delta present")


def main() -> None:
    test_catalogue()
    test_completed_stride_fixture()
    test_actual_contact_boundary_fixture()
    test_limiter_ranking_snapshot()
    print("ok")


if __name__ == "__main__":
    main()
