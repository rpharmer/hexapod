#!/usr/bin/env python3
"""Exact point-IMU / finite-flow-exposure ambiguity, not a robot trajectory claim.

No optimizer or precision integral measurements. Two C2 position histories
have identical point IMU, attitude, gyro, range and complete flow exposures.
"""
from fractions import Fraction as Q
import json


def state(segment, at_us):
    left, right, x, v, a, jerk = segment
    if not left <= at_us <= right:
        raise ValueError("query outside segment")
    t = Q(at_us-left, 1000000)
    return (x+v*t+a*t*t/2+jerk*t*t*t/6,
            v+a*t+jerk*t*t/2, a+jerk*t)


def history(sign, exposures=9, initial_rest=False):
    if sign not in (-1, 1) or type(exposures) is not int or exposures < 2:
        raise ValueError("unsupported history")
    peak, period, ramp, exposure = Q(9), 5000, 500, 20000
    impulse = 4*peak*Q(period-ramp, 1000000)
    x, v = Q(0), Q(0) if initial_rest else -sign*impulse/2
    segments = []
    for frame in range(exposures):
        direction = sign*(-1)**frame
        peaks = [direction*peak]*4
        if initial_rest:
            if frame == 0:
                # Zero initial x/v AND zero first-exposure displacement.
                peaks = [-sign*peak, sign*Q(27, 5), sign*peak, sign*peak]
            else:
                # Integral of one symmetric cell has centroid at its midpoint.
                # Select ONLY its first peak to make exposure displacement 0;
                # the other three use the opposite-direction bounded peak.
                area_per_peak = Q(period-ramp, 1000000)
                weights = [Q(exposure-cell*period-period//2, 1000000) for cell in range(4)]
                peaks[0] = (-v*Q(exposure, 1000000)-area_per_peak*sum(peaks[k]*weights[k] for k in range(1, 4)))/(area_per_peak*weights[0])
            if any(abs(a) > peak for a in peaks):
                raise ValueError("rest-start construction exceeded the unchanged peak")
        for cell in range(4):
            start = frame*exposure+cell*period
            cell_peak = peaks[cell]
            for lo, hi, a, jerk in ((start, start+ramp, Q(0), cell_peak/Q(ramp, 1000000)),
                                    (start+ramp, start+period-ramp, cell_peak, Q(0)),
                                    (start+period-ramp, start+period, cell_peak, -cell_peak/Q(ramp, 1000000))):
                segment = (lo, hi, x, v, a, jerk);segments.append(segment)
                x, v, _ = state(segment, hi)
    return segments


def at(segments, time_us):
    matches = [s for s in segments if s[0] <= time_us <= s[1]]
    if not matches:
        raise ValueError("no source extension")
    values = [state(s, time_us) for s in matches]
    if any(v != values[0] for v in values):
        raise ValueError("position/velocity/acceleration discontinuity")
    return values[0]


def audit():
    paths = [history(sign) for sign in (-1, 1)]
    rest_paths = [history(sign, initial_rest=True) for sign in (-1, 1)]
    body_cap = Q("9.661997937244799");force_cap = Q(45)
    force_rate = Q("61003.89807785808");gravity = Q("9.80665")
    acquired_end, query = 160000, 162000
    checked_segments = 0
    for path in paths+rest_paths:
        for segment in path:
            checked_segments += 1
            left, right, _, _, _, slope = segment
            if abs(slope) > force_rate:
                raise ValueError("force-rate cap exceeded")
            for t in (left, right):
                _, _, acceleration = state(segment, t)
                if abs(acceleration) > body_cap or acceleration**2+gravity**2 > force_cap**2:
                    raise ValueError("motion/force cap exceeded")
                at(path, t) # Exact C2 continuity at every shared boundary.
    # Every available 200 Hz point acquisition is identical. No later packet
    # (165 ms or beyond) has arrived by the 162 ms query.
    points = []
    for t in range(0, acquired_end+1, 5000):
        if any(at(path, t)[2] != 0 for path in paths+rest_paths):
            raise ValueError("point IMU distinguishes the pair")
        points.append({"acquired_us": t, "horizontal_force_mps2": 0,
                       "vertical_force_mps2": str(gravity), "gyro_radps": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]})
    flow = []
    for end in range(20000, acquired_end+1, 20000):
        if any(at(path, end)[0]-at(path, end-20000)[0] != 0 for path in paths+rest_paths):
            raise ValueError("integrated image flow distinguishes the pair")
        flow.append({"end_us": end, "duration_us": 20000, "normalized_image_integral_rad": [0, 0]})
    velocities = [at(path, query)[1] for path in paths]
    rest_velocities = [at(path, query)[1] for path in rest_paths]
    separation = abs(velocities[1]-velocities[0]);gate = Q(".12")
    if separation <= gate:
        raise ValueError("counterexample did not exceed the unchanged width gate")
    rest_separation = abs(rest_velocities[1]-rest_velocities[0])
    if any(at(path, 0) != (0, 0, 0) for path in rest_paths) or rest_separation <= gate:
        raise ValueError("known-rest-start counterexample failed")
    exact = lambda value: [str(value.numerator), str(value.denominator)]
    encoded = lambda path: [{"start_us": s[0], "end_us": s[1],
                            "x_v_a_jerk_exact": [exact(value) for value in s[2:]]} for s in path]
    return {"schema_version": 1, "kind": "exact_point_and_exposure_alias_not_physical_robot_qualification",
        "histories": {"free_initial_negative": encoded(paths[0]), "free_initial_positive": encoded(paths[1]),
                      "known_rest_negative": encoded(rest_paths[0]), "known_rest_positive": encoded(rest_paths[1])},
        "body_height_m": ".174", "sonar_range_with_declared_origin_and_bias_m": ".194", "camera_depth_m": ".214",
        "peak_body_acceleration_mps2": 9, "peak_specific_force_rate_mps3": 18000,
        "declared_body_cap_mps2": str(body_cap), "declared_force_cap_mps2": str(force_cap), "declared_force_rate_mps3": str(force_rate),
        "point_period_us": 5000, "flow_exposure_us": 20000, "point_arrival_delay_us": 2000,
        "logical_query_us": query, "latest_available_acquisition_us": acquired_end,
        "current_velocity_exact_mps": [exact(v) for v in velocities], "current_separation_exact_mps": exact(separation),
        "current_separation_display_mps": float(separation), "unchanged_full_width_gate_mps": .12,
        "known_rest_start_pair": {"initial_position_velocity_acceleration_exact": [0, 0, 0],
            "current_velocity_exact_mps": [exact(v) for v in rest_velocities],
            "current_separation_exact_mps": exact(rest_separation), "current_separation_display_mps": float(rest_separation),
            "same_all_available_point_range_attitude_and_flow_observations": True},
        "checked_continuous_segments": checked_segments, "identical_point_samples": points, "identical_flow_exposures": flow,
        "constant_attitude_and_height": True, "first_pair_initial_horizontal_velocity_is_not_known": True,
        "second_pair_shares_exact_known_rest_initial_state": True,
        "contact_kinematics_servo_load_and_whole_robot_constraints_not_modeled": True,
        "additional_constant_height_and_attitude_channels_do_not_separate_this_pair": True,
        "initial_height_and_vertical_velocity_priors_satisfied": True,
        "all_observation_errors_can_be_zero": True, "point_force_noise_or_calibration_is_not_the_cause": True,
        "there_is_no_precise_force_integral_observation": True,
        "scalar_trajectory_obeys_declared_sensor_motion_model": True,
        "full_robot_dynamics_or_specific_turn_fixture_feasibility_proved": False,
        "universal_width_guarantee_impossible_for_this_declared_input_model": True,
        "physical_MTF_temporal_response_proved": False, "production_or_control_changed": False}


if __name__ == "__main__":print(json.dumps(audit(), indent=2))
