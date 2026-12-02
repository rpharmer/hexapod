#!/usr/bin/env python3
"""Host checks for the §5 stride / capacity observation catalogue."""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))


def check(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def main() -> None:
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
    check("opt_in_servo_capacity" in screens, "servo capacity screen")
    useful = next(
        row for row in payload["accounting_categories"] if row["id"] == "useful_stroke"
    )
    check(useful["status"] == "available", "useful stroke available")
    check(
        "mean_loaded_stance_used_length_m" in useful["fields"],
        "useful stroke field",
    )
    print("ok")


if __name__ == "__main__":
    main()
