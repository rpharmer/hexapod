#!/usr/bin/env python3
"""S0/W0/C1/D0 input inventory: no estimator, calibration change or admission."""
import argparse
import hashlib
import json
from pathlib import Path

from audit_native_robot_feasibility import need, unique, validate

ROOT = Path(__file__).resolve().parents[2]


def sha(data):
    return hashlib.sha256(data).hexdigest()


def missing_history(fields):
    mapping = {"configuration_q": "full-body configuration", "generalized_velocity_v": "joint/generalized velocities",
               "joint_targets_rad": "joint target history", "servo_torques_nm": "servo torque history",
               "servo_voltage_v": "rail voltage history", "servo_current_a": "rail current history"}
    return [label for key, label in mapping.items() if key not in fields]


def audit(contract, robot, trace, packets, dependency, graph):
    need(contract["kind"] == "C1_compiled_synthetic_candidate_inventory_not_qualification" and contract["schema_version"] == 1,
         "wrong compiled contract inventory")
    need(contract["candidate_source_sha256"] == sha((ROOT/"hexapod-server/tests/support/native_qualification_adapter.hpp").read_bytes()),
         "compiled candidate helper changed")
    for flag in ("physical_calibration", "observer_invoked", "control_admission", "physical_operations"):
        need(contract[flag] is False, "contract authority changed")
    validate(robot)
    need(trace[0]["kind"] == "C5_plant_truth_not_native_packets" and len(trace) > 1, "wrong source truth trace")
    need(packets[0]["source_trace_sha256"] == dependency["source_trace_sha256"], "dependency/packet source mismatch")
    need(graph[0]["kind"] == "E16_shared_rotation_motion_graph_not_qualification" and
         graph[0]["source_trace_sha256"] == dependency["source_trace_sha256"], "graph/source context mismatch")
    first = graph[1]
    need(dependency["model_identical_with_and_without_instrumentation"] is True and dependency["exact_group_sum_checks"] is True,
         "unverified certificate provenance")
    need(all(sha(Path(p).read_bytes()) == digest for p, digest in dependency["source_sha256"].items()), "dependency auditor sources changed")
    fields = set.intersection(*(set(row) for row in trace[1:]))
    needed = {"position_world_m", "velocity_world_mps", "rpy_rad", "gyro_body_radps", "specific_force_body_mps2", "contacts"}
    need(needed <= fields, "source trace lacks required body/contact fields")
    acquisition_spans = [row["latest_end_us"]-row["earliest_end_us"] for row in packets[1:]]
    need(acquisition_spans and min(acquisition_spans) >= 0, "invalid packet acquisition bounds")
    need(set(contract["errors"]) >= {"attitude_base_error_rad", "reference_angle_error_rad", "gyro_base_error_radps", "force_base_error_mps2"},
         "incomplete error inventory")
    budget = {}
    for key in ("current", "exposure_endpoint"):
        budget[key] = [{"axis": axis, "width_mps": row["enclosure"][1]-row["enclosure"][0],
                       "top_grouped_contributions": row["rows"][:5]} for axis, row in enumerate(dependency[key])]
    return {"schema_version": 1, "kind": "S0_W0_C1_D0_inventory_not_qualification",
            "candidate_errors": contract["errors"], "nominal_sensor_geometry": contract["geometry"],
            "effective_motion_not_candidate_defaults": True,
            "retained_effective_motion_example": {"angular_acceleration_bound_radps2": first["angular_acceleration_bound_radps2"],
                "body_component_acceleration_mps2": first["edges"][0]["body_a"],
                "exposure_us": first["integration_us"], "query_delay_us": first["evaluated_us"]-first["latest_end_us"]},
            "acquisition_uncertainty_us": [min(acquisition_spans), max(acquisition_spans)],
            "query_delay_is_not_clock_error": True,
            "flow_scale_uncertainty_parameter_present": contract["explicit_flow_scale_uncertainty_parameter"],
            "unrepresented_acquisition_details": ["physical device internal kernel/bandwidth and delay", "separate gyro scale-factor uncertainty"],
            "cross_time_bias_and_reference_sharing_not_added_by_inventory": True,
            "source_truth_fields": sorted(fields), "source_rows": len(trace)-1,
            "truth_contacts_are_not_physical_sensor_evidence": True,
            "missing_full_body_history": missing_history(fields),
            "simulated_joint_state_would_not_be_physical_encoder_evidence": True,
            "whole_body_data_must_not_be_invented_from_body_trace": True,
            "nominal_robot_mass_kg": robot["total_mass_kg"],
            "nominal_candidate_body_height_m": robot["chassis_position_sim_m"][1],
            "synthetic_E36_body_height_is_not_nominal_rest_pose": True,
            "actual_robot_joint_position_limits_exported": robot["joint_position_limits_available"],
            "dependency_budget": budget,
            "D0_scope": "grouped family provenance; exact acquisition/component selection remains pending",
            "E36_full_body_classification": "unresolved_not_disproved_by_missing_data",
            "observer_invoked": False, "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    for key in ("contract", "robot", "trace", "packets", "dependency", "graph"):
        parser.add_argument("--"+key, type=Path)
    args = parser.parse_args()
    if args.self_test:
        need(len(missing_history(set())) == 6 and len(missing_history({"configuration_q", "joint_targets_rad"})) == 4,
             "history availability inventory lost fields")
        print("Campaign inventory field-availability checks pass; no authority or hardware")
        raise SystemExit(0)
    paths = [getattr(args, key) for key in ("contract", "robot", "trace", "packets", "dependency", "graph")]
    need(all(p is not None for p in paths), "explicit contract, robot, trace, packets, dependency and graph required")
    paths += [Path(__file__), ROOT/"hexapod-server/tools/audit_native_robot_feasibility.py"]
    paths += [ROOT/"hexapod-server/tests/support/native_qualification_adapter.hpp"]
    guard = {str(p.resolve()): sha(p.read_bytes()) for p in paths}
    def read(p):
        return json.loads(p.read_bytes(), object_pairs_hook=unique)
    need(read(args.dependency)["source_trace_sha256"] == sha(args.trace.read_bytes()), "truth source checksum mismatch")
    result = audit(read(args.contract), read(args.robot),
                   [json.loads(row, object_pairs_hook=unique) for row in args.trace.read_bytes().splitlines()],
                   [json.loads(row, object_pairs_hook=unique) for row in args.packets.read_bytes().splitlines()], read(args.dependency),
                   [json.loads(row, object_pairs_hook=unique) for row in args.graph.read_bytes().splitlines()])
    need(guard == {str(p.resolve()): sha(p.read_bytes()) for p in paths}, "inventory input/source changed")
    result["source_and_input_sha256"] = guard
    print(json.dumps(result, allow_nan=False))
