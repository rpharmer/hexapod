#!/usr/bin/env python3
"""E19 test-only acquisition semantics screen, NOT a Yahboom capability claim.

Use the exact E18 motions to compare instantaneous samples with explicitly
hypothetical boxcar-mean acceleration measurements. Changing semantics is a
different observation model, never a reinterpretation of existing packets.
"""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import sys

import audit_native_periodic_alias as alias
from audit_native_rotation_graph import digest, require


def experiment():
    error = F(1, 100)  # Illustrative NEW-model allowance, not live calibration.
    sample_us = 5000
    rows = []
    for window_us in (0, 1000, 2500, 5000, 10000, 20000, 40000):
        separation = []
        for end_us in range(80000, 160000, sample_us):
            end = F(end_us, 1000000)
            if window_us:
                width = F(window_us, 1000000)
                values = [(alias.state(end, sign)[1]-alias.state(end-width, sign)[1])/width for sign in (1, -1)]
            else:
                values = [alias.state(end, sign)[2] for sign in (1, -1)]
            separation.append(abs(values[0]-values[1]))
        # For constant attitude and any fixed nonzero IMU origin, the rigid
        # rotational lever terms vanish, so mean specific-force X equals
        # delta body velocity / exposure. The vertical gravity is common.
        rows.append({"acquisition": "instantaneous" if window_us == 0 else "hypothetical_boxcar_mean",
            "exposure_us": window_us, "exact_min_row_separation_mps2": str(min(separation)),
            "exact_max_row_separation_mps2": str(max(separation)),
            "max_row_separation_mps2": float(max(separation)),
            "any_measurement_intervals_disjoint": max(separation) > 2*error,
            "every_measurement_intervals_disjoint": min(separation) > 2*error})
    return {"kind": "E19_hypothetical_acquisition_observability_not_qualification", "schema_version": 1,
        "sensor_sample_period_us": sample_us, "flow_exposure_us": 20000,
        "illustrative_mean_accel_error_mps2": str(error), "mean_error_is_physically_calibrated": False,
        "exact_acquisition_timing_assumed": True, "unknown_filter_delay_or_kernel_qualified": False,
        "rows": rows, "same_periodic_alias_family_only": True,
        "absence_of_alias_is_global_observability_proof": False,
        "existing_packets_reinterpreted_as_integrals": False, "Yahboom_mean_or_delta_velocity_output_verified": False,
        "device_settings_changed": False, "runtime_selection_changed": False,
        "control_admission": False, "physical_operations": False}


def self_test():
    result = experiment()
    rows = {row["exposure_us"]: row for row in result["rows"]}
    require(rows[0]["exact_max_row_separation_mps2"] == "0", "instantaneous alias unexpectedly observed")
    require(rows[5000]["exact_max_row_separation_mps2"] == "38/3" and rows[5000]["every_measurement_intervals_disjoint"],
            "sample-period mean did not distinguish alias")
    require(rows[40000]["exact_max_row_separation_mps2"] == "0" and not rows[40000]["any_measurement_intervals_disjoint"],
            "whole-period averaging falsely claimed to remove alias")
    print("E19 exact hypothetical-acquisition tests passed; no sensor semantics changed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
    else:
        paths = [Path(__file__), Path(alias.__file__)]
        before = {str(p): digest(p.read_bytes()) for p in paths}
        result = experiment()
        require(all(digest(Path(p).read_bytes()) == value for p, value in before.items()), "acquisition audit source changed during execution")
        result["source_sha256"] = before
        print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OverflowError, OSError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(2)
