#!/usr/bin/env python3
"""E18 exact-rational periodic alias under the estimator's declared bounds.

Two C2 motions have identical indefinitely repeated stationary IMU/range/
attitude/20ms integrated-flow observations but different current velocity.
This is a model-class counterexample, NOT a fit to retained gait packets or
proof that their entire observed interval width is unavoidable.
"""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import sys

from audit_native_rotation_graph import require, digest, unique


def state(time, sign=1, period=F(1, 200), peak=F(19, 2), exposure=F(1, 50)):
    require(time >= 0 and sign in (-1, 1) and exposure % period == 0, "invalid alias time/period")
    block = time//exposure
    local = time-block*exposure
    amplitude = peak*sign*(-1 if block % 2 else 1)
    position, velocity, acceleration = F(0), -amplitude*exposure/3, F(0)
    while local > 0:
        u = min(local/period, F(1))
        position += velocity*u*period+amplitude*period**2*(2*u**3/3-u**4/3)
        velocity += amplitude*period*(2*u**2-4*u**3/3)
        acceleration = amplitude*4*u*(1-u)
        local -= period
    return position, velocity, acceleration


def audit(bounds, hz=200):
    require(type(hz) is int and hz > 0 and hz % 50 == 0, "cadence must divide the 20ms exposure")
    peak, period, exposure, delay = F(19, 2), F(1, hz), F(1, 50), F(1, 500)
    acceleration_cap = F(bounds["planar_component_acceleration_mps2"])
    force_rate = F(bounds["force_rate_mps3"])
    # 4*u*(1-u) lies in [0,1]; |d/du| <= 4, with no samples
    # or numerical extrema needed. Acceleration is zero at every knot, so
    # position is globally C2; finite one-sided jerk bounds imply Lipschitz
    # specific force, including pulse/exposure boundaries.
    require(peak <= acceleration_cap and 4*peak/period <= force_rate, "alias exceeds declared motion bounds")
    samples, exposures = 0, 100
    for k in range(exposures*(hz//50)+1):
        t = k*period
        require(state(t, 1, period)[2] == state(t, -1, period)[2] == 0, "IMU samples distinguish alias")
        samples += 1
    for k in range(exposures+1):
        require(state(k*exposure, 1, period)[0] == state(k*exposure, -1, period)[0] == 0, "integrated flow distinguishes alias")
    # Algebraic whole-exposure displacement, not merely a finite simulation:
    # a(t)=a(T-t), integral(a)=2*A*T/3, v(0)=-A*T/3,
    # integral(v)=v(0)*T+T/2*integral(a)=0. The next block has
    # opposite sign, hence the state and observations repeat indefinitely.
    require((-peak*exposure/3)*exposure+(exposure/2)*(2*peak*exposure/3) == 0, "exposure displacement identity")
    require(state(2*exposure, 1, period) == state(F(0), 1, period), "periodic state identity")
    plus, minus = state(exposure+delay, 1, period), state(exposure+delay, -1, period)
    gap = abs(plus[1]-minus[1])
    return {"kind": "E18_periodic_alias_estimator_model_class_not_qualification", "schema_version": 1,
        "peak_acceleration_mps2": float(peak), "force_rate_required_mps3": float(4*peak/period),
        "imu_hz": hz, "flow_exposure_us": 20000, "query_delay_us": 2000,
        "hypothetical_cadence_not_a_hardware_capability_claim": True, "device_rate_changed": False,
        "same_gyro_attitude_range_and_every_raw_IMU_sample": True,
        "every_complete_flow_exposure_integral_equal": True, "nonzero_sensor_origins_retained": True,
        "constant_attitude_and_flat_ground_case": True, "initial_planar_velocity_prior": "none in the estimator model",
        "exact_indistinguishable_velocity_gap": str(gap), "velocity_gap_mps": float(gap),
        "minimax_point_error_lower_bound_mps": float(gap/2),
        "identities": {"sensor_sample_checks": samples, "complete_exposure_checks": exposures,
                       "periodicity_and_displacement_proved_algebraically": True},
        "model_class_counterexample": True, "matches_retained_gait_packets": False,
        "member_of_specific_source_Hermite_endpoint_reconstruction_family_proved": False,
        "explains_entire_retained_gait_width": False,
        "observer_invoked": False, "runtime_selection_changed": False, "control_admission": False, "physical_operations": False}


def self_test():
    bounds = {"planar_component_acceleration_mps2": 9.6, "force_rate_mps3": 31234}
    result = audit(bounds)
    require(result["exact_indistinguishable_velocity_gap"] == "1957/18750", "exact periodic-alias separation")
    require(result["velocity_gap_mps"] > .10, "counterexample did not show persistent nontrivial gap")
    audit(bounds, 400)
    for wrong in ({**bounds, "planar_component_acceleration_mps2": 9}, {**bounds, "force_rate_mps3": 7000}):
        try:
            audit(wrong)
        except ValueError:
            pass
        else:
            raise ValueError("out-of-model alias accepted")
    print("E18 exact periodic-alias self-test passed; model-class limitation, not retained-gait impossibility")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--imu-rate", type=int, default=200)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        require(args.replay is None, "self-test takes no replay")
        self_test()
        return
    require(args.replay is not None, "declared reference-model replay required")
    data = args.replay.read_bytes()
    replay = json.loads(data, object_pairs_hook=unique)
    declaration = replay["continuous_source_declaration"]
    require(declaration["model_profile_revision"] == 1205 and declaration["control_admission"] is False and
            declaration["original_model_bound"] is False and replay["truth_passed_to_observer"] is False, "unsupported replay model/scope")
    result = audit(declaration["reference_motion"]["effective_bounds"], args.imu_rate)
    result.update(replay_sha256=digest(data), auditor_sha256=digest(Path(__file__).read_bytes()),
                  source_trace_sha256=replay["source_trace_sha256"], declared_profile_revision=1205)
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OverflowError, OSError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(2)
