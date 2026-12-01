#!/usr/bin/env python3
"""Construct a conservative full-retained-history Galilean witness pair.

This is a seed, NOT an optimizer or a proof that the large LP width is real.
For the declared infinite horizontal plane, p+/-=p +/- e*(t-t0),
v+/-=v +/- e, q+/-=q. All force, gyro, attitude and range functions,
including hypothetical sensor-axis force integrals, are IDENTICAL to the
original continuous source. Only optical flow changes. A global analytic
bound pays that change from the ORIGINAL remaining optical error budget.
No observations, hypotheses or difficult queries are removed.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path

import native_acquisition_contract as ac
import audit_native_source_closure as closure

p, m = closure.p, closure.m


def shifted_power(power, dt, elapsed, axis, velocity):
    result = [list(row) for row in power]
    result[0][axis] += velocity*elapsed
    result[1][axis] += velocity*dt
    return result


def certificate(height_lo, origin, exposure, budgets, residuals):
    # A proper rigid rotation cannot lower camera origin by more than |r|.
    # A unit principal ray has |beam_z|<=1, hence depth>=camera height.
    radius = m.sqrt_endpoint(sum((x*x for x in origin), F(0)), True)
    depth_lo = height_lo-radius
    ac.need(depth_lo > 0 and exposure > 0 and len(budgets) == len(residuals) == 2,
            "no positive global camera-depth lower bound")
    remaining = [b-r for b, r in zip(budgets, residuals)]
    ac.need(min(remaining) > 0, "source already consumes optical error budget")
    # Half the available budget is a deliberate conservative witness, not a
    # fitted parameter or an upper bound on possible ambiguity. For any axis,
    # |delta angle| <= exposure*|delta world velocity|/depth_lo.
    epsilon = min(remaining)*depth_lo/(2*exposure)
    extra = exposure*epsilon/depth_lo
    ac.need(all(r+extra <= b for b, r in zip(budgets, residuals)), "witness violates unchanged optical bound")
    return epsilon, depth_lo, extra


def audit(export, trace, packets, report, policy):
    header, knots, _, footer = m.load_verified_motion(export, trace)
    ph, *rows = [ac.load(line) for line in packets.splitlines()]
    proof, gates = ac.load(report), ac.load(policy)
    sha = lambda data: hashlib.sha256(data).hexdigest()
    ac.need(proof["kind"] == "E12c_continuous_source_and_numeric_residual_not_qualification"
            and proof["full_packet_motion_contract_certified"] is True
            and proof["flow_quadrature_error_certified"] is True
            and proof["normalized_reference_C2_verified"] is True
            and proof["numeric_witness_scoring"]["all_numeric_witnesses_pass"] is True,
            "missing certified original continuous-source parent")
    ac.need(proof["observer_invoked"] is False and proof["control_admission"] is False
            and proof["physical_operations"] is False and proof["zero_injected_noise_point_source_only"] is True
            and proof["initial_contract_checks"] == {"height": True, "vertical_speed": True},
            "unsupported source authority/noise/initial-prior proof")
    ac.need(proof["source_trace_sha256"] == header["source_trace_sha256"] == ph["source_trace_sha256"] == sha(trace)
            and proof["numeric_witness_scoring"]["packets_sha256"] == sha(packets)
            and proof["export_payload_sha256"] == footer["payload_sha256"]
            and proof["unchanged_policy_sha256"] == sha(policy), "crossed original source/packet/proof binding")
    for key, path in (("auditor_source_sha256", Path(closure.__file__)),
                      ("motion_auditor_source_sha256", Path(m.__file__)),
                      ("position_auditor_source_sha256", Path(p.__file__)),
                      ("quadrature_source_sha256", Path(closure.quadrature.__file__)),
                      ("forward_source_sha256", p.HERE/"support/native_gait_forward.hpp"),
                      ("generator_source_sha256", p.HERE/"generate_native_gait_packets.cpp")):
        ac.need(proof[key] == sha(path.read_bytes()), "stale source proof implementation")
    ac.need(ph["geometry"] == header["geometry"] and ph["imu_sample_semantics"] == "instantaneous_reconstructed_trajectory_not_physical_IMU"
            and ph["control_admission"] is False and ph["physical_calibration"] is False,
            "changed original packet source contract")
    ac.need(gates["purpose"] == "development_not_qualification" and gates["acquisition_uncertainty_us"] == 0
            and gates["flow_exposure_us"] == 20000 and gates["raw_and_attitude_period_us"] == 5000,
            "unsupported original timing/prior contract")
    ac.need(not any("initial" in key and ("planar" in key or "horizontal" in key or "position" in key)
                    for key in gates), "additional initial prior needs a new witness check")
    origin = list(map(p.fraction, header["geometry"]["camera_origin_body_m"]))
    epsilon, depth, extra = certificate(p.fraction(proof["reference_height_enclosure_m"][0]), origin,
        F(gates["flow_exposure_us"], 1000000), list(map(p.fraction, gates["flow_integral_error_rad"])),
        list(map(p.fraction, proof["flow_quadrature"]["total_error_bound_rad"])))
    source_start, source_end = knots[0]["time_us"], knots[-1]["time_us"]
    counts = {}
    previous = {}
    for row in rows:
        role = row["role"];counts[role] = counts.get(role, 0)+1
        ac.need(role in ("sonar", "imu_raw", "imu_quaternion", "flow") and row["sequence"] == counts[role],
                "missing/duplicate/reordered source acquisition")
        ac.need(row["earliest_end_us"] == row["latest_end_us"] == row["acquired_us"]
                and source_start <= row["acquired_us"] <= source_end
                and row["arrival_us"] == row["acquired_us"]+gates["delivery_delay_us"], "retimed source packet")
        expected_period = gates["raw_and_attitude_period_us"] if role.startswith("imu_") else gates[role+"_period_us"] if role == "flow" else gates["range_period_us"]
        if role in previous: ac.need(row["acquired_us"]-previous[role] == expected_period, "missing source history")
        previous[role] = row["acquired_us"]
    # Validate the two full C2 curves analytically, not by fitting LP values.
    identities = 0
    for a, b in zip(knots, knots[1:]):
        pc, _, dt = closure.reference_segment(a, b)
        for axis in (0, 1):
            for sign in (-1, 1):
                changed = shifted_power(pc, dt, F(a["time_us"]-source_start, 1000000), axis, sign*epsilon)
                ac.need(changed[2:] == pc[2:], "acceleration/jerk polynomial changed")
                for side in (False, True):
                    v = closure.endpoint_value(changed, dt, 1, side)
                    old = closure.endpoint_value(pc, dt, 1, side)
                    ac.need(all(v[j]-old[j] == (sign*epsilon if j == axis else 0) for j in range(3)),
                            "velocity pair not a constant world translation")
                    ac.need(closure.endpoint_value(changed, dt, 2, side) == closure.endpoint_value(pc, dt, 2, side),
                            "C2 join/point acceleration changed")
                    identities += 1
    return {"kind": "original_history_constant_translation_witness_not_qualification", "schema_version": 1,
        "source_trace_sha256": sha(trace), "packets_sha256": sha(packets), "closure_sha256": sha(report),
        "source_interval_us": [source_start, source_end], "packet_counts": counts,
        "exact_endpoint_checks": identities, "world_velocity_shift_mps_exact": str(epsilon),
        "pair_velocity_separation_mps_lower_bound": m.down(2*epsilon),
        "global_camera_depth_m_lower_bound": m.down(depth), "additional_flow_error_rad_upper_bound": p.up(extra),
        "trajectory_formula": "p_plus_minus(t)=p(t)+/-epsilon*(t-t0)*world_axis; q unchanged",
        "point_force_gyro_attitude_range_identical": True,
        "hypothetical_sensor_axis_force_integrals_identical": True,
        "original_history_changed_or_downsampled": False,
        "initial_height_and_vertical_velocity_unchanged": True,
        "physical_full_body_feasibility": "unresolved_no_joint_command_contact_history",
        "witness_family": "conservative_constant_world_velocity_only_not_general_nonlinear_search",
        "upper_bound_on_ambiguity_claimed": False, "large_E38_width_proved_attainable": False,
        "sensor_model_witness_not_articulated_robot_witness": True,
        "control_admission": False, "physical_operations": False}


def self_test():
    velocity, depth, extra = certificate(F(1, 5), [F(0)]*3, F(1, 50), [F(3, 10**6)]*2, [F(0)]*2)
    ac.need(velocity == F(15, 10**6) and depth == F(1, 5) and extra == F(15, 10**7), "analytic witness arithmetic")
    power = [[F(i+j, 17) for j in range(3)] for i in range(6)]
    for axis in (0, 1):
        for sign in (-1, 1):
            shifted = shifted_power(power, F(1, 200), F(3, 2), axis, sign*velocity)
            ac.need(shifted[2:] == power[2:] and all(shifted[k][2] == power[k][2] for k in range(6)),
                    "vertical/force invariance failed")
    for height, residual in ((F(0), F(0)), (F(1, 5), F(4, 10**6))):
        try: certificate(height, [F(0)]*3, F(1, 50), [F(3, 10**6)]*2, [residual]*2)
        except ValueError: pass
        else: raise ValueError("unsupported source/budget accepted")
    return {"kind": "retained_velocity_witness_self_test_not_qualification", "exact_Galilean_invariants": True,
            "control_admission": False, "physical_operations": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    for name in ("export", "trace", "packets", "closure", "policy", "manifest"):
        parser.add_argument("--"+name, type=Path)
    args = parser.parse_args()
    if args.self_test: return self_test()
    paths = [getattr(args, name) for name in ("export", "trace", "packets", "closure", "policy")]
    ac.need(all(paths) and args.manifest, "all explicit original inputs and checksum manifest required")
    raw = [path.read_bytes() for path in paths]
    manifest_bytes = args.manifest.read_bytes();manifest = ac.load(manifest_bytes)
    sha = lambda data: hashlib.sha256(data).hexdigest()
    ac.need(all(manifest.get(str(path.resolve())) == sha(data) for path, data in zip(paths, raw)), "input checksum mismatch")
    sources = [Path(__file__), Path(ac.__file__), *closure._SOURCE_PATHS]
    guards = {str(path.resolve()): sha(path.read_bytes()) for path in sources}
    result = audit(*raw)
    ac.need(raw == [path.read_bytes() for path in paths] and args.manifest.read_bytes() == manifest_bytes,
            "input changed during witness construction")
    ac.need(guards == {str(path.resolve()): sha(path.read_bytes()) for path in sources}, "source changed during witness")
    result["source_and_input_sha256"] = dict(guards, **{str(path.resolve()): sha(data) for path, data in zip(paths, raw)})
    return result


if __name__ == "__main__":
    print(json.dumps(main(), allow_nan=False))
