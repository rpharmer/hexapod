"""Offline B0 contract/source inventory. Validation is not qualification."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess


CONTRACT = Path("docs/testing-baselines/gates/practical-probabilistic-v1.json")
SOURCES = {
    "hexapod-server/src/control/robot_runtime.cpp": "active_estimator_then_optional_aids_not_practical_session",
    "hexapod-server/src/control/state_fusion.cpp": "existing_body_contact_fusion_not_joint_statistical_filter",
    "hexapod-server/src/control/native_set_control_aid.cpp": "separate_simulation_bounded_only_consumer",
    "hexapod-server/include/control/control_config.hpp": "distinct_optional_observation_and_native_control_sources",
    "hexapod-server/include/control/native_set_control_settings.hpp": "old_native_width_gate_preserved",
    "hexapod-server/src/sensors/flow_velocity_aid.cpp": "optional_two_state_velocity_error_aid_not_full_covariance",
    "hexapod-server/src/sensors/sonar_height_aid.cpp": "optional_height_aid_not_statistical_candidate",
    "hexapod-server/include/observation/practical_v1/practical_multirate_height.hpp": "reusable_height_comparator_100ms_lag_16_events_not_new_200Hz_profile",
    "hexapod-server/include/observation/practical_v1/practical_body_flow.hpp": "exposure_projection_with_shared_input_covariance_not_current_velocity",
    "hexapod-server/include/observation/practical_v1/practical_joint_geometry.hpp": "geometry_and_covariance_comparator",
    "hexapod-server/include/observation/practical_v1/practical_body_flow_worker.hpp": "bounded_synthetic_exact_timing_worker_not_physical_adapter",
    "hexapod-server/include/observation/practical_v1/source.hpp": "synthetic_block_observe_only_session",
    "hexapod-server/include/observation/practical_v1/continuous_source.hpp": "separate_unqualified_synthetic_continuous_session",
    "hexapod-server/include/utils/observation_worker.hpp": "bounded_queue_lifecycle_clock_infrastructure",
    "hexapod-common/include/body_imu_observation.hpp": "HXI2_raw_channels_receipt_age_not_acquisition_operator",
    "hexapod-common/include/optical_flow_observation.hpp": "HXF1_raw_motion_not_declared_integral_duration",
    "hexapod-common/include/sonar_observation.hpp": "sonar_pulse_range_mount_age_not_ground_truth",
    "hexapod-server/tests/test_practical_local_v1_baseline.cpp": "legacy_baseline_scoring_not_new_contract_pass",
    "hexapod-server/tests/support/native_qualification_adapter.hpp": "protected_research_adapter_no_change",
    "hexapod-server/tools/score_native_source_declaration.py": "protected_research_scorer_no_change",
    "hexapod-server/tests/fixtures/hexapod-commands-v16.txt": "protected_v16_no_recapture",
    "hexapod-server/tools/audit_practical_probabilistic_contract.py": "B0_executable_contract_validator_and_inventory",
    "hexapod-server/tests/test_practical_probabilistic_contract.py": "B0_contract_negative_controls",
}


def _pairs(items):
    out = {}
    for key, value in items:
        if key in out:
            raise ValueError(f"duplicate field: {key}")
        out[key] = value
    return out


def read_json(path):
    def bad_constant(value):
        raise ValueError(f"nonfinite JSON: {value}")
    return json.loads(Path(path).read_text(), object_pairs_hook=_pairs,
                      parse_constant=bad_constant)


def _keys(value, fields, name):
    if type(value) is not dict or set(value) != set(fields.split()):
        raise ValueError(f"{name}: missing/unknown fields")


def _equal(value, expected, name):
    if type(value) is not type(expected) or value != expected:
        raise ValueError(f"{name}: expected {expected!r}")


def _number(value, lower, upper, name, integer=False):
    if type(value) not in ((int,) if integer else (int, float)):
        raise ValueError(f"{name}: numeric type")
    if not math.isfinite(value) or not lower <= value <= upper:
        raise ValueError(f"{name}: finite value outside [{lower}, {upper}]")


def _strings(value, expected, name):
    if type(value) is not list or any(type(x) is not str for x in value):
        raise ValueError(f"{name}: string list")
    if len(value) != len(set(value)) or set(value) != set(expected.split()):
        raise ValueError(f"{name}: required distinct entries")


def validate(c):
    """Validate the frozen prospective score and its explicit authority boundary."""
    _keys(c, "schema_version contract_id status qualification_state scope candidate frames envelope timing resources targets useful_uncertainty coverage startup profiles scenarios regimes fault_policy authority", "contract")
    for key, expected in {"schema_version": 1, "contract_id": "practical-probabilistic-v1",
                          "status": "frozen_prospective_software_contract",
                          "qualification_state": "not_scored", "scope": "software_only"}.items():
        _equal(c[key], expected, key)
    specifications = {
        "candidate": {
            "choice": "reduced_height_planar_filter_with_declared_attitude",
            "implementation_state": "planned",
            "attitude_path": "declared_external_attitude_with_shared_uncertainty",
            "raw_imu_and_onboard_attitude_independent": False,
            "baseline": "versioned_practical_v1_exposure_projection",
            "baseline_is_current_velocity": False,
            "process_noise_settings": "freeze_after_development_before_qualification"},
        "frames": {
            "navigation": "local_gravity_aligned_initial_heading",
            "body": "server_x_forward_y_left_z_up",
            "height": "chassis_reference_above_fixed_local_ground",
            "velocity": "chassis_reference_at_estimate_time",
            "displacement": "relative_navigation_xy_with_epoch_reset", "absolute_yaw_claim": False},
        "envelope": {
            "max_planar_speed_mps": .20, "max_yaw_rate_radps": 1.0, "max_tilt_deg": 15.0,
            "min_chassis_height_m": .10, "max_chassis_height_m": .20,
            "ground": "stationary_locally_flat", "texture_light_and_unobstructed_range_required": True,
            "physical_capability_claim": False},
        "timing": {
            "imu_period_us": 5000, "flow_exposure_us": 20000, "range_period_us": 100000,
            "query_period_us": 5000, "max_nominal_delivery_delay_us": 20000,
            "retained_lag_us": 200000, "fast_evidence_max_age_us": 50000,
            "range_evidence_max_age_us": 150000, "completion_deadline_us": 50000,
            "delayed_observation_is_current_velocity": False, "receipt_time_is_acquisition_time": False},
        "resources": {
            "max_imu_knots": 64, "max_flow_observations": 32, "max_range_observations": 8,
            "max_buffered_events": 256, "max_event_applications_per_update": 256,
            "overflow_policy": "affected_output_unavailable",
            "peak_memory_bytes": "measure_candidate_before_qualification"},
        "targets": {
            "height_rmse_m": .010, "height_abs_error_p95_m": .020,
            "planar_vector_rmse_mps": .030, "planar_error_norm_p95_mps": .060,
            "tilt_error_p95_deg": 2.0, "displacement_window_us": 10000000,
            "displacement_base_m": .050, "displacement_path_fraction": .10,
            "minimum_nominal_availability": .95, "worker_completion_p99_us": 50000,
            "invalid_publication_count": 0},
        "useful_uncertainty": {
            "region_probability": .95, "height_region_half_width_max_m": .040,
            "planar_joint_region_major_radius_max_mps": .120, "tilt_region_radius_max_deg": 5.0,
            "basis": "publication_caps_twice_error_p95_for_height_velocity_not_hard_bounds",
            "old_native_width_gate_is_required": False},
        "coverage": {
            "unit": "independent_trajectory_preselected_query", "minimum_trajectories_per_regime": 400,
            "nominal_region_probability": .95, "wilson_one_sided_confidence": .95,
            "wilson_lower_bound_minimum": .90, "one_sided_normal_quantile": 1.6448536269514722,
            "unavailable_counts_as_success": False, "correlated_ticks_are_independent_trials": False,
            "joint_velocity_region_dimension": 2,
            "time_selection": "before_candidate_run_balanced_post_startup_time_strata",
            "truth_access": "independent_scorer_only"},
        "startup": {
            "allowance_us": 2000000, "trial_duration_us": 12000000,
            "discard_startup_records": False, "moving_start_required": True,
            "zero_commands_prove_rest": False, "closed_contacts_prove_zero_velocity": False},
    }
    for section, expected in specifications.items():
        _keys(c[section], " ".join(expected), section)
        for key, value in expected.items():
            _equal(c[section][key], value, f"{section}.{key}")
    _keys(c["profiles"], "software physical", "profiles")
    sw = c["profiles"]["software"]
    expected = {
        "id": "declared_point_imu_integrated_flow_range_v1",
        "acquisition": "explicit_synthetic_host_monotonic_epoch",
        "imu_operator": "declared_point_not_manufacturer_timing_claim",
        "flow_operator": "angular_integral_over_explicit_exposure",
        "nominal_range_noise_sd_m": .005, "twice_variance_range_noise": "required_supported_regime",
        "persistent_errors_redrawn_each_tick": False,
        "generator_distributions": "freeze_before_qualification_after_development"}
    _keys(sw, " ".join(expected), "software profile")
    for key, value in expected.items():
        _equal(sw[key], value, "software." + key)
    ph = c["profiles"]["physical"]
    _keys(ph, "admitted imu_temporal_response flow_exposure_and_clock_registration calibrated_noise_and_mount_covariance", "physical")
    for key, value in ph.items():
        _equal(value, False if key == "admitted" else "unknown", "physical." + key)
    _strings(c["scenarios"], "stationary forward reverse strafe_left strafe_right diagonal turn_in_place changing_velocity heave_tilt moving_start", "scenarios")
    _strings(c["regimes"], "nominal twice_variance_range persistent_shared_errors", "regimes")
    fault = c["fault_policy"]
    _keys(fault, "integrity_faults invalidate_integrity_at_next_query late_completion_is_fresh recovery_requires_new_distinct_evidence recovery_fresh_imu_samples recovery_distinct_flow_exposures recovery_distinct_range_samples recovery_stable_us indistinguishable_flow_bias_detection_guaranteed broad_consistent_native_interval_vetoes_statistics", "fault_policy")
    _strings(fault["integrity_faults"], "nonfinite invalid_covariance conflicting_identity wrong_epoch invalid_geometry unsupported_timing", "integrity_faults")
    for key, expected in {"invalidate_integrity_at_next_query": True, "late_completion_is_fresh": False,
                          "recovery_requires_new_distinct_evidence": True, "recovery_fresh_imu_samples": 2,
                          "recovery_distinct_flow_exposures": 2, "recovery_distinct_range_samples": 3,
                          "recovery_stable_us": 250000, "indistinguishable_flow_bias_detection_guaranteed": False,
                          "broad_consistent_native_interval_vetoes_statistics": False}.items():
        _equal(fault[key], expected, "fault." + key)
    _keys(c["authority"], "production_default_changed runtime_selected software_qualified uncertainty_qualified hardware_qualified control_authority old_native_flags_satisfied physical_work_authorized research_f_opened v16_recaptured", "authority")
    for key, value in c["authority"].items():
        _equal(value, False, "authority." + key)
    # Full retained-lag capacity, including exposure boundary points and delay.
    timing, r = c["timing"], c["resources"]
    for period, capacity in (("imu_period_us", "max_imu_knots"), ("flow_exposure_us", "max_flow_observations"),
                             ("range_period_us", "max_range_observations")):
        needed = math.ceil(timing["retained_lag_us"] / timing[period]) + 2
        if r[capacity] < needed:
            raise ValueError("capacity does not cover retained lag")
    if sum(r[k] for k in ("max_imu_knots", "max_flow_observations", "max_range_observations")) > r["max_buffered_events"]:
        raise ValueError("aggregate capacity too small")
    return c


def wilson_lower(successes, trials, z=1.6448536269514722):
    _number(trials, 1, 10**9, "trials", integer=True)
    _number(successes, 0, trials, "successes", integer=True)
    _number(z, 0.000001, 10, "z")
    p = successes / trials
    return max(0., (p + z*z/(2*trials) - z*math.sqrt(p*(1-p)/trials + z*z/(4*trials*trials))) / (1 + z*z/trials))


def inventory(root, contract_path):
    root = Path(root).resolve()
    validate(read_json(contract_path))
    return {
        "schema_version": 1, "contract_id": "practical-probabilistic-v1", "batch": "B0",
        "scope": "software_only_source_inventory_not_qualification",
        "tree_revision": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip(),
        "contract_sha256": hashlib.sha256(Path(contract_path).read_bytes()).hexdigest(),
        "sources": [{"path": path, "role": role, "sha256": hashlib.sha256((root/path).read_bytes()).hexdigest()}
                    for path, role in SOURCES.items()],
        "software_qualified": False, "hardware_qualified": False, "control_authority": False,
    }


def verify_inventory(record, root, contract_path):
    expected = inventory(root, contract_path)
    _keys(record, " ".join(expected), "inventory")
    # Python equality alone accepts False == 0 and True == 1.
    if json.dumps(record, sort_keys=True, allow_nan=False) != json.dumps(expected, sort_keys=True, allow_nan=False):
        raise ValueError("source/revision/contract inventory differs; audit new tree, do not reuse old freeze")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--contract", type=Path)
    parser.add_argument("--verify-inventory", type=Path)
    args = parser.parse_args()
    contract = args.contract or args.repo_root / CONTRACT
    try:
        if args.verify_inventory:
            verify_inventory(read_json(args.verify_inventory), args.repo_root, contract)
        print(json.dumps(inventory(args.repo_root, contract), indent=2, allow_nan=False))
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        parser.exit(2, f"contract/inventory rejected: {error}\n")


if __name__ == "__main__":
    main()
