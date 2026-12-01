#!/usr/bin/env python3
"""Read-only interpolation-independent kinematic necessity census.

For every C2 position curve matching p0,v0,p1,v1 over dt:
 D=(p1-p0)/dt-(v0+v1)/2 = integral[(1/2-t/dt)*a(t)]dt.
Thus max|a_i| >= max(|dv_i|/dt, 4|D_i|/dt). The vector-norm analogue
holds by the triangle inequality. These are necessary LOWER bounds, not
sufficient motion envelopes or proof of a timestamp/simulator defect.
"""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import sys

import audit_native_position_enclosure as p
import audit_native_motion_enclosure as m


def census(knots):
    p.require(len(knots) >= 2, "at least two source knots required")
    maxima = [F(0)]*3
    worst = [None]*3
    norm_lower = F(0)
    residual_sq = {key: [F(0)]*3 for key in ("left_endpoint", "right_endpoint", "trapezoid")}
    residual_max = {key: [F(0)]*3 for key in residual_sq}
    for index, (a, b) in enumerate(zip(knots, knots[1:]), 1):
        p.require(type(a["time_us"]) is int and type(b["time_us"]) is int, "invalid time identity")
        dt = F(b["time_us"]-a["time_us"], 1000000)
        p.require(dt > 0, "reordered/duplicate source knots")
        pa, pb, va, vb = [list(map(p.fraction, p.vector(k, key))) for k, key in
                          ((a, "position"), (b, "position"), (a, "velocity"), (b, "velocity"))]
        average = [(y-x)/dt for x, y in zip(pa, pb)]
        dv = [y-x for x, y in zip(va, vb)]
        defect = [z-(x+y)/2 for x, y, z in zip(va, vb, average)]
        for axis in range(3):
            lower = max(abs(dv[axis])/dt, 4*abs(defect[axis])/dt)
            if lower > maxima[axis]:
                maxima[axis] = lower
                worst[axis] = {"segment": index, "start_us": a["time_us"], "end_us": b["time_us"],
                    "mean_velocity_minus_trapezoid_mps": float(defect[axis]),
                    "endpoint_velocity_change_mps": float(dv[axis]),
                    "displacement_m": float(pb[axis]-pa[axis])}
        norm_lower = max(norm_lower, m.sqrt_endpoint(sum((x*x for x in dv[:2]), F(0)), False)/dt,
                         4*m.sqrt_endpoint(sum((x*x for x in defect[:2]), F(0)), False)/dt)
        for key, values in (("left_endpoint", va), ("right_endpoint", vb), ("trapezoid", [(x+y)/2 for x, y in zip(va, vb)])):
            for axis in range(3):
                error = average[axis]-values[axis]
                residual_sq[key][axis] += error*error
                residual_max[key][axis] = max(residual_max[key][axis], abs(error))
    count = len(knots)-1
    return {"segment_count": count,
        "necessary_acceleration_component_lower_mps2": [m.down(x) for x in maxima],
        "necessary_planar_component_acceleration_lower_mps2": m.down(max(maxima[:2])),
        "necessary_planar_norm_acceleration_lower_mps2": m.down(norm_lower),
        "worst_components": worst,
        "pose_increment_vs_endpoint_velocity": {key: {
            "component_rms_mps": [p.up(m.sqrt_endpoint(x/count, True)) for x in residual_sq[key]],
            "component_max_abs_mps": list(map(p.up, residual_max[key]))} for key in residual_sq}}


def audit(source):
    rows = [json.loads(line) for line in source.splitlines()]
    h = rows[0]
    p.require(h["kind"] == "C5_plant_truth_not_native_packets" and h["schema_version"] == 1
              and h["point_velocity_frame"] == "body" and type(h["dt_us"]) is int and h["dt_us"] > 0,
              "unsupported source schema")
    knots = []
    for row in rows[1:]:
        p.require(row["imu_valid"] is True and type(row["time_us"]) is int and type(row["sequence"]) is int,
                  "invalid source identity")
        if knots:
            p.require(row["time_us"]-knots[-1]["time_us"] == h["dt_us"] and row["sequence"] > knots[-1]["sequence"],
                      "nonuniform/reordered source")
        knots.append({"time_us": row["time_us"], "sequence": row["sequence"],
                      "position": p.vector(row, "position_world_m"), "velocity": p.vector(row, "velocity_world_mps")})
    return {"kind": "E12c_interpolation_independent_knot_necessity_not_qualification", "schema_version": 1,
        "source_trace_sha256": p.digest(source), "auditor_source_sha256": p.digest(Path(__file__).read_bytes()),
        **census(knots), "bound_direction": "necessary_lower_not_sufficient_upper",
        "timestamp_or_simulator_defect_proven": False, "reference_curve_or_inputs_changed": False,
        "observer_invoked": False, "control_admission": False, "physical_operations": False}


def self_test():
    def knot(t, x, v):
        return {"time_us": t, "position": [x, 0, .14], "velocity": [v, 0, 0]}
    constant = census([knot(1000000, 0, 1), knot(2000000, 1, 1)])
    p.require(constant["necessary_acceleration_component_lower_mps2"][0] == 0, "constant velocity")
    accel = census([knot(1000000, 0, 0), knot(2000000, .5, 1)])
    p.require(accel["necessary_acceleration_component_lower_mps2"][0] == 1, "constant acceleration")
    # A=4, +A for half the interval and -A thereafter gives v0=v1=0,p1=1.
    # The general trapezoid-defect inequality is attained by this C1 curve.
    pulse = census([knot(1000000, 0, 0), knot(2000000, 1, 0)])
    p.require(pulse["necessary_acceleration_component_lower_mps2"][0] == 4, "interior pulse lower bound")
    reverse = census([knot(1000000, 0, 0), knot(2000000, -1, 0)])
    p.require(reverse["necessary_acceleration_component_lower_mps2"][0] == 4, "signed pulse lower bound")
    shorter = census([knot(1000000, 0, 0), knot(1500000, 1, 0)])
    p.require(shorter["necessary_acceleration_component_lower_mps2"][0] == 16, "time scaling")
    try:
        census([knot(1, 0, 0), knot(1, 0, 0)])
    except ValueError:
        pass
    else:
        raise ValueError("duplicate time accepted")
    print("knot necessity self-test passed; no motion-envelope/control admission")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", nargs="?", type=Path)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        p.require(args.source is None, "self-test takes no trace")
        self_test()
    else:
        p.require(args.source is not None, "source trace required")
        print(json.dumps(audit(args.source.read_bytes()), allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OverflowError, OSError) as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(2)
