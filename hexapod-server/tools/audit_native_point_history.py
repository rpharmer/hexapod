#!/usr/bin/env python3
"""Offline E16 shared-history audit with NO extra force-integral observations.

This is the separately declared E16 graph context, not a rescore of either
the direct replay model or the original native/current gate. Optional HiGHS.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import sys
from unittest.mock import patch

import audit_native_rotation_graph as rotation
from support import native_historical_conditioning as history
from support import native_shared_angular_graph as angular
from support import native_small_angle_lift as lift


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def point_graph(context, frames, attitudes, model, factory):
    # Empty raw/projected arrays are deliberate. The frozen builder retains
    # original point-force edges, gyro/rotation, camera and equal-time rows.
    forces = {f["sequence"]: {"raw": [], "projected": []} for f in frames}
    captured = []
    original = angular.AngularHook

    class Capture(original):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.endpoint = None
            captured.append(self)

        def __call__(self, p, state):
            super().__call__(p, state)
            self.endpoint = tuple(state["endpoint"])

    # Only this audit's capture hook changes; equations and bounds are the
    # original implementation, and the hook is restored on every exit path.
    with patch.object(angular, "AngularHook", Capture):
        p, current, info = history.build(context, frames, attitudes, model, forces, 45, factory)
    lift.require(len(captured) == len(frames) and all(not c.force for c in captured), "unexpected force observations")
    return p, tuple(captured[-1].endpoint), current, info


def exact_bound(bounds, rows, objective, sign, dual):
    lift.require(len(dual) == len(rows), "certificate row count")
    residual = [F(objective.get(k, 0))*sign for k in range(len(bounds))]
    lower = F(0)
    for y, (row, box) in zip(map(F, dual), rows):
        lower += min(y*F(box[0]), y*F(box[1]))
        for k, value in row.items():
            residual[k] -= y*F(value)
    return lower+sum((min(c*F(box[0]), c*F(box[1])) for c, box in zip(residual, bounds)), F(0))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("graph", "packets", "point-replay"):
        parser.add_argument("--"+key, type=Path, required=True)
        parser.add_argument("--"+key+"-sha256", required=True)
    parser.add_argument("--sequence", type=int, required=True)
    parser.add_argument("--count", type=int, choices=range(1, 9), required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    for name in ("graph", "packets", "point_replay"):
        lift.require(sha(getattr(args, name)) == getattr(args, name+"_sha256"), "input checksum mismatch")
    source = [json.loads(line) for line in args.graph.read_text().splitlines()]
    packets = [json.loads(line) for line in args.packets.read_text().splitlines()]
    replay = json.loads(args.point_replay.read_bytes())
    lift.require(replay["kind"] == "declared_point_delayed_replay_not_native_qualification" and replay["precise_force_span_observations"] is False and
                 replay["truth_read"] is False and replay["control_authority"] is False, "wrong model/scope source")
    adapter = Path(__file__).resolve().parents[1]/"tests/support/native_qualification_adapter.hpp"
    lift.require(sha(adapter) == "5adb63fcfed7cf85161beb51d0e3cd1b716bb8628f197d6b65689e3c19da0aa9", "frozen expanded adapter changed")
    expected = {"attitude_base_error_rad": .004, "reference_angle_error_rad": .001,
        "imu_mount_angle_error_rad": .001, "camera_mount_angle_error_rad": .001,
        "imu_origin_body_m": [.04, -.025, .04], "imu_origin_error_m": .0005,
        "camera_origin_body_m": [.035, .01, .04], "camera_origin_error_m": .0005,
        "body_from_imu_wxyz": [1, 0, 0, 0], "body_from_camera_wxyz": [0, 1, 0, 0],
        "accelerometer_bias_sensor": [0, 0, 0], "bias_norm_error_mps2": .002,
        "gravity_magnitude_mps2": [9.80565, 9.80765]}
    lift.require(all(replay["angular_model"][key] == value for key, value in expected.items()), "original angular/geometry errors changed")
    lift.require(source[0]["packets_sha256"] == args.packets_sha256 == replay["packets_sha256"] and
                 source[0]["source_trace_sha256"] == replay["source_trace_sha256"], "cross-source inputs")
    frames = [f for f in source[1:-1] if args.sequence-args.count < f["sequence"] <= args.sequence]
    lift.require(len(frames) == args.count, "missing requested original frames")
    admissions = history.packet_admissions(history.canonical(source[0], frames), packets)
    attitudes = angular.source_index(packets)
    p, endpoint, current, info = point_graph(source[0], frames, attitudes, replay["angular_model"], rotation.h.HorizonProgram)
    results, certs = {}, []
    for name, variables in (("endpoint", endpoint), ("current", current)):
        result = []
        for variable in variables:
            pair = []
            for sign in (1, -1):
                bound, solve_info = p.solve({variable: 1}, sign)
                dual = list(p.h.getSolution().row_dual)
                exact = exact_bound(p.bounds, p.rows, {variable: 1}, sign, dual)
                lift.require((F(bound) <= exact if sign == 1 else F(bound) >= -exact), "outward certificate failure")
                pair.append(bound)
                certs.append({"objective": variable, "sign": sign, "bound": bound,
                    "exact_lower": [str(exact.numerator), str(exact.denominator)], "row_dual": dual, "solver": solve_info})
            result.append(pair)
        results[name] = result
    model = {"bounds": p.bounds, "rows": [[[[int(k), value] for k, value in row.items()], box] for row, box in p.rows], "certificates": certs}
    report = {"schema_version": 1, "kind": "E16_point_only_shared_history_not_native_or_direct_replay_score",
        "sequence": args.sequence, "frames": args.count, "source_trace_sha256": replay["source_trace_sha256"],
        "estimate_time_us": frames[-1]["latest_end_us"], "analysis_time_us": frames[-1]["evaluated_us"],
        "enclosures_mps": results, "full_widths_mps": {name: rotation.h.rounded(max(F(hi)-F(lo) for lo, hi in pairs), True) for name, pairs in results.items()},
        "objective_variables": {"endpoint": list(endpoint), "current": list(current)},
        "metadata": info, "admissions": admissions, "model": model, "extra_force_observations": 0,
        "force_cap_in_hook_not_used_as_a_measurement": 45, "direct_replay_body_cap_not_substituted_for_E16_edges": True,
        "truth_read": False, "control_authority": False, "physical_input_contract_satisfied": False,
        "inputs_sha256": {str(getattr(args, key)): sha(getattr(args, key)) for key in ("graph", "packets", "point_replay")},
        "source_sha256": {str(path): sha(path) for path in {adapter, *(
            Path(module.__file__).resolve() for module in tuple(sys.modules.values())
            if getattr(module, "__file__", None) and Path(module.__file__).resolve().is_relative_to(Path(__file__).resolve().parent))}},
        "audit_sha256": sha(__file__)}
    args.output.write_text(json.dumps(report, allow_nan=False))
    print(json.dumps({k: v for k, v in report.items() if k not in ("model", "metadata")}, allow_nan=False))


if __name__ == "__main__":
    main()
