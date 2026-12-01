#!/usr/bin/env python3
"""E14 offline derivative enclosure on the exact E12c continuous reference.

No transfer between rounded and exact curves is needed: rational Hermite
coefficients and integer-us time intervals are enclosed directly. The existing
E12c numerical/flow proof still pays for packet generation error. This audit
does not fit per-window caps, invoke an estimator, or qualify physical motion.
"""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import audit_native_source_closure as c
import audit_native_motion_enclosure as m
import audit_native_position_enclosure as p

POLICY = p.HERE / "../../docs/testing-baselines/gates/native-source-closure-development-v1.json"
REFERENCE = "exact_rational_Hermite_integer_us_knots_shared_binary64_endpoint_datums_normalized_quaternion"
SOURCE_PATHS = [Path(__file__), *c._SOURCE_PATHS]
SOURCE_HASHES = {str(x): p.digest(x.read_bytes()) for x in SOURCE_PATHS}


def unique(items):
    result = {}
    for key, value in items:
        p.require(key not in result, "duplicate JSON key")
        result[key] = value
    return result


def checked_closure(data, header, policy):
    proof = json.loads(data, object_pairs_hook=unique)
    declaration = json.loads(policy, object_pairs_hook=unique)
    p.require(declaration["purpose"] == "development_not_qualification" and
              declaration["control_admission"] is False and declaration["physical_operations"] is False,
              "wrong source declaration scope")
    p.require(any(row["source_trace_sha256"] == header["source_trace_sha256"] and
                  row["report_sha256"] == p.digest(data) for row in declaration["approved_source_reports"]),
              "source closure is not pinned by declaration")
    p.require(proof["kind"] == "E12c_continuous_source_and_numeric_residual_not_qualification" and
              proof["schema_version"] == 1 and proof["reference"] == REFERENCE, "wrong continuous reference")
    for key in ("source_trace_sha256", "forward_source_sha256", "generator_source_sha256"):
        p.require(proof[key] == header[key], "reference motion source identity mismatch")
    for key in ("reference_raw_position_and_quaternion_C2_verified", "normalized_reference_C2_verified",
                "full_packet_motion_contract_certified", "all_instantaneous_sensor_numeric_budgets_pass",
                "flow_quadrature_error_certified", "zero_injected_noise_point_source_only"):
        p.require(proof[key] is True, "incomplete continuous source proof")
    for key in ("control_admission", "physical_operations", "runtime_selection_changed", "original_limits_changed",
                "reference_is_unrecorded_physical_truth"):
        p.require(proof[key] is False, "invalid source proof scope")
    witness = proof["numeric_witness_scoring"]
    p.require(witness["all_numeric_witnesses_pass"] is True and witness["misses"] == [] and
              witness["witnesses_used_to_form_enclosures"] is False, "invalid source witness scope")
    return proof


def audit(data, source, closure_data, declaration, depth):
    p.require(type(depth) is int and 0 <= depth <= 6, "reference motion depth must be 0..6")
    started = time.monotonic()
    h, knots, segments, footer = m.load_verified_motion(data, source)
    closure = checked_closure(closure_data, h, declaration)
    p.require(closure["export_payload_sha256"] == footer["payload_sha256"], "reference export identity mismatch")
    geometry = h["geometry"]
    maxima, worst = {}, {}
    lower_norm = F(2)
    for segment, _, _, _ in segments:
        index = segment["index"]
        pc, qc, dt = c.reference_segment(*knots[index-1:index+1])
        for panel, (pos, ori) in enumerate(zip(m.panel_ranges(pc, dt, depth), m.panel_ranges(qc, dt, depth))):
            bounds = m.analytic_panel(pos, ori, geometry)
            lower_norm = min(lower_norm, bounds.pop("minimum_raw_quaternion_norm"))
            bounds["planar_component_acceleration_mps2"] = max(x.abs_max() for x in pos[2][:2])
            for key, value in bounds.items():
                if value > maxima.get(key, F(-1)):
                    maxima[key] = value
                    worst[key] = {"segment": index, "panel": panel}
    c.verify_sources_unchanged()
    p.require(all(p.digest(Path(path).read_bytes()) == expected for path, expected in SOURCE_HASHES.items()),
              "reference motion audit source changed during execution")
    return {"kind": "E14_exact_reference_motion_enclosure_not_qualification", "schema_version": 1,
        "reference": REFERENCE, "source_trace_sha256": h["source_trace_sha256"],
        "forward_source_sha256": h["forward_source_sha256"], "generator_source_sha256": h["generator_source_sha256"],
        "export_payload_sha256": footer["payload_sha256"], "source_closure_report_sha256": p.digest(closure_data),
        "source_declaration_sha256": p.digest(declaration),
        "proof_source_sha256": {Path(path).name: value for path, value in SOURCE_HASHES.items()},
        "subdivision_depth": depth, "segment_count": len(segments), "panel_count": len(segments)*2**depth,
        "exact_endpoint_identities_checked": len(segments)*12, "minimum_raw_quaternion_norm": m.down(lower_norm),
        "continuous_reference_bounds": {key: p.up(value) for key, value in maxima.items()}, "worst_panels": worst,
        "exact_reference_coefficients_enclosed_directly": True, "normalized_reference_C2_verified": True,
        "all_noncommuting_lever_derivative_terms_retained": True,
        "numeric_packet_budgets_reused_without_widening": True,
        "proof_scope": "global_derivative_bounds_on_same_exact_C2_reference_as_pinned_source_closure",
        "per_window_truth_fitted_bounds": False, "witnesses_used_to_form_enclosures": False,
        "observer_invoked": False, "control_admission": False, "physical_operations": False,
        "runtime_selection_changed": False, "original_model_bound": False,
        "physical_motion_qualified": False, "audit_elapsed_s": time.monotonic()-started}


def self_test(generator):
    # Retain independent known noncommuting/lever, singular norm, horizontal
    # ray and tampered-polynomial tests from the shared derivative kernel.
    m.self_test(generator)
    with tempfile.TemporaryDirectory(prefix="native-e14-") as temporary:
        source = Path(temporary)/"trace.jsonl"
        rows = [{"schema_version": 1, "kind": "C5_plant_truth_not_native_packets", "point_velocity_frame": "body", "dt_us": 5000}]
        for i in range(5):
            rows.append({"time_us": 1000000+i*5000, "sequence": i+1, "imu_valid": True,
                "position_world_m": [.001*i, .0001*i*i, .14], "velocity_world_mps": [.2, .04*i, 0],
                "gyro_body_radps": [.01*i, .02, .1], "rpy_rad": [.00005*i*i, .0001*i, .0005*i],
                "specific_force_body_mps2": [0, 0, 9.8]})
        source.write_text("".join(json.dumps(row)+"\n" for row in rows))
        data = subprocess.check_output([str(generator), "--export-motion-polynomials", str(source), "--development-only"])
        h, _, segments, footer = m.load_verified_motion(data, source.read_bytes())
        proof = {"kind": "E12c_continuous_source_and_numeric_residual_not_qualification", "schema_version": 1,
                 "reference": REFERENCE, "export_payload_sha256": footer["payload_sha256"],
                 "numeric_witness_scoring": {"all_numeric_witnesses_pass": True, "misses": [], "witnesses_used_to_form_enclosures": False}}
        for key in ("source_trace_sha256", "forward_source_sha256", "generator_source_sha256"):
            proof[key] = h[key]
        for key in ("reference_raw_position_and_quaternion_C2_verified", "normalized_reference_C2_verified",
                    "full_packet_motion_contract_certified", "all_instantaneous_sensor_numeric_budgets_pass",
                    "flow_quadrature_error_certified", "zero_injected_noise_point_source_only"):
            proof[key] = True
        for key in ("control_admission", "physical_operations", "runtime_selection_changed", "original_limits_changed",
                    "reference_is_unrecorded_physical_truth"):
            proof[key] = False
        def policy_for(payload):
            return json.dumps({"purpose": "development_not_qualification", "control_admission": False, "physical_operations": False,
                "approved_source_reports": [{"source_trace_sha256": h["source_trace_sha256"], "report_sha256": p.digest(payload)}]}).encode()
        payload = json.dumps(proof).encode()
        coarse = audit(data, source.read_bytes(), payload, policy_for(payload), 0)
        fine = audit(data, source.read_bytes(), payload, policy_for(payload), 2)
        p.require(fine["panel_count"] == len(segments)*4 and fine["exact_endpoint_identities_checked"] == len(segments)*12,
                  "incomplete exact reference coverage")
        for key, bound in fine["continuous_reference_bounds"].items():
            p.require(bound <= coarse["continuous_reference_bounds"][key]*(1+1e-12), "subdivision worsened known example")
        for key, value in (("source_trace_sha256", "wrong"), ("reference", "rounded curve"),
                           ("normalized_reference_C2_verified", False), ("control_admission", True),
                           ("export_payload_sha256", "wrong")):
            changed = dict(proof)
            changed[key] = value
            bad = json.dumps(changed).encode()
            try:
                audit(data, source.read_bytes(), bad, policy_for(bad), 0)
            except ValueError:
                pass
            else:
                raise ValueError("invalid reference motion identity/scope accepted")
        try:
            checked_closure(payload+b" ", h, policy_for(payload))
        except ValueError:
            pass
        else:
            raise ValueError("unpinned closure accepted")
    print("E14 exact-reference motion audit self-test passed; no control admission")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("export", nargs="?", type=Path)
    parser.add_argument("--source-trace", type=Path)
    parser.add_argument("--source-closure", type=Path)
    parser.add_argument("--depth", type=int, default=2, choices=range(7))
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--generator", type=Path)
    args = parser.parse_args()
    if args.self_test:
        p.require(args.generator is not None and not any((args.export, args.source_trace, args.source_closure)), "self-test requires generator only")
        self_test(args.generator)
    else:
        p.require(all((args.export, args.source_trace, args.source_closure)) and args.generator is None, "export, source and closure required")
        print(json.dumps(audit(args.export.read_bytes(), args.source_trace.read_bytes(), args.source_closure.read_bytes(),
                               POLICY.read_bytes(), args.depth), allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OverflowError, OSError, subprocess.SubprocessError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(2)
