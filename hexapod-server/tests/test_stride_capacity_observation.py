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
    check("opt_in_servo_capacity" in screens, "servo capacity screen")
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
        payload["next_slice_recommendation"] == "servo-capacity-limiting-joint-join",
        "next slice",
    )


def test_completed_stride_fixture() -> None:
    fixture = (
        ROOT
        / "hexapod-server/tests/fixtures/walk_capacity_trace_completed_strides.jsonl"
    )
    analyzer = ROOT / "scripts/analyze_completed_strides.py"
    check(fixture.is_file(), "fixture exists")
    proc = subprocess.run(
        [sys.executable, str(analyzer)],
        input=fixture.read_text(encoding="utf-8"),
        capture_output=True,
        text=True,
        check=False,
    )
    check(proc.returncode == 0, f"analyzer failed: {proc.stderr}")
    payload = json.loads(proc.stdout)
    check(payload["kind"] == "completed_stride_table", "kind")
    check(payload["completed_strides"] == 2, "two completed strides")
    check(payload["by_leg"]["5"]["stride_count"] == 2, "L1 has two strides")
    summary = payload["summary"]
    check(summary["mean_commanded_stroke_xy_m"] > 0.0, "commanded stroke")
    check(summary["mean_propulsion_stroke_m"] > 0.0, "propulsion stroke")
    check(0.0 < summary["mean_useful_over_commanded"] <= 1.0 + 1e-9, "useful ratio")
    check(summary["mean_unload_time_s"] is not None, "unload time present")
    first = payload["strides"][0]
    check(first["leg_name"] == "L1", "first stride leg")
    check(first["limiting_joint_name"] in ("coxa", "femur", "tibia"), "joint name")


def main() -> None:
    test_catalogue()
    test_completed_stride_fixture()
    print("ok")


if __name__ == "__main__":
    main()