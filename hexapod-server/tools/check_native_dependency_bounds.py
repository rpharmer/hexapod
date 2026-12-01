#!/usr/bin/env python3
"""Independent exact-source containment for necessary dependency-bound pilots."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path

import check_native_calibrated_history as reference

KINDS = {"projected_same_error_ball_products_pilot_not_qualification":
         "certified_projected_product_outer_bounds_only",
         "two_sided_force_transport_pilot_not_qualification":
         "certified_two_sided_transport_outer_bounds_only",
         "same_gyro_acceleration_norm_pilot_not_qualification":
         "certified_same_gyro_norm_outer_bounds_only",
         "combined_same_contract_dependencies_pilot_not_qualification":
         "certified_combined_dependency_outer_bounds_only"}


def local_velocity_at(knots,time_us):
    """Fixed gravity-aligned LOCAL velocity, NOT rotating body-frame velocity.

    The pinned replay uses identity local_from_vendor; the source position
    polynomial and this local frame have identical fixed axes. No R^T*v.
    """
    return reference.local_velocity_at(knots,time_us)


def contains(intervals,actual):
    reference.need(len(intervals) == 2,"planar enclosure dimension")
    return all(F(lo) <= actual[axis] <= F(hi) for axis,(lo,hi) in enumerate(intervals))


def check(report,export,trace,closure):
    need = reference.need
    calibrated = report["kind"] == "calibrated_historical_conditioning_pilot_not_qualification"
    need((report["kind"] in KINDS or calibrated) and report["control_admission"] is False and
         report["physical_operations"] is False,
         "wrong dependency pilot/scope")
    header,knots,_,footer = reference.motion.load_verified_motion(export,trace)
    need(header["source_trace_sha256"] == report["source_trace_sha256"] == closure["source_trace_sha256"] and
         footer["payload_sha256"] == closure["export_payload_sha256"],"source/proof identity mismatch")
    actual = local_velocity_at(knots,report["query_us_unchanged"])
    if calibrated:
        rows = [row for row in report["results"] if row["status"] == "hypothetical_conditional_outer_bound_not_qualification"]
    else:
        need(report["baseline_exactly_reproduced"] is True and report["status"] == KINDS[report["kind"]],
             "no new certified dependency bound to check")
        rows = [report]
    for row in rows:
        need(row["original_source_compatible"] is True and contains(row["combined_enclosure"],actual),
             "exact fixed-local-frame source excluded by dependency pilot")
    return {"kind":"dependency_bound_exact_source_containment_not_qualification",
        "sequence":report["sequence"],"pilot_kind":report["kind"],"axes_contained_without_epsilon":2*len(rows),
        "reference_local_velocity_exact":[[str(x.numerator),str(x.denominator)] for x in actual[:2]],
        "velocity_frame":"fixed_local_gravity_frame_identity_local_from_vendor_not_body",
        "reference_used_only_after_solve":True,"control_admission":False,"physical_operations":False}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("report","export","trace","source-closure"):
        p.add_argument("--"+name,required=True,type=Path);p.add_argument("--"+name+"-sha256",required=True)
    args = p.parse_args();guard = {}
    for name in ("report","export","trace","source_closure"):
        path = getattr(args,name).resolve();data = path.read_bytes()
        reference.need(hashlib.sha256(data).hexdigest() == getattr(args,name+"_sha256"),name+" checksum mismatch")
        guard[path] = data
    report = json.loads(guard[args.report.resolve()])
    for name,digest in report["source_and_input_sha256"].items():
        path = Path(name);data = path.read_bytes()
        reference.need(path.is_absolute() and hashlib.sha256(data).hexdigest() == digest,"pilot source/input changed")
        guard[path] = data
    reference.need(report["source_and_input_sha256"].get(str(args.source_closure.resolve())) == args.source_closure_sha256,
                   "unbound compatibility proof")
    # Bind the fixed-frame convention to the actual declaration, not a label
    # inferred from the source's rotating quaternion.
    tools = Path(__file__).resolve().parent
    adapter = tools.parent/"tests/support/native_qualification_adapter.hpp"
    reference.need(hashlib.sha256(adapter.read_bytes()).hexdigest() ==
        "5adb63fcfed7cf85161beb51d0e3cd1b716bb8628f197d6b65689e3c19da0aa9","fixed-frame candidate declaration changed")
    for path in (adapter,tools/"replay_native_gait_packets.cpp",tools/"score_native_source_declaration.py",
                 tools.parent/"include/observation/native_geometry.hpp"):
        guard[path.resolve()] = path.read_bytes()
    for module in (reference,reference.motion,reference.motion.p,reference.reference):
        path = Path(module.__file__).resolve();guard[path] = path.read_bytes()
    guard[Path(__file__).resolve()] = Path(__file__).read_bytes()
    result = check(report,guard[args.export.resolve()],guard[args.trace.resolve()],json.loads(guard[args.source_closure.resolve()]))
    reference.need(all(path.read_bytes() == data for path,data in guard.items()),"source/input changed during check")
    result["source_and_input_sha256"] = {str(path):hashlib.sha256(data).hexdigest() for path,data in guard.items()}
    return result


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
