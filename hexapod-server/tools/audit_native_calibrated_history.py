#!/usr/bin/env python3
"""C3 history/attitude interaction pilot: changed hypothetical accuracy only.

No calibration algorithm, new physical bound, freshness change or admission.
Every original packet and possible explanation under the DECLARED tighter
synthetic contract is retained in the necessary outer graph. The old broad
contract is not claimed to be solved by these results.
"""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import time

import audit_native_calibration_sensitivity as calibration
import audit_native_historical_conditioning as old

force,norm,angular,history = old.force,old.norm,old.angular,old.history


def hypothesis(model, factor):
    force.a.require(factor in (F(1,2),F(1,4)),"pilot factors must be predeclared half/quarter")
    return calibration.hypothesis(model,factor,"attitude")


def nested_intervals(new, previous):
    return [list(force.a.intersection(row["enclosure"],old_interval))
            for row,old_interval in zip(new["axes"],previous)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    names = ("history","sensitivity","parent","graph","packets","force-report",
             "motion-report","force-norm-report","source-closure")
    for name in names:parser.add_argument("--"+name,required=True,type=Path)
    parser.add_argument("--history-sha256",required=True)
    parser.add_argument("--sequence",required=True,type=int)
    args = parser.parse_args()
    paths = [getattr(args,name.replace("-","_")) for name in names]
    guard = {str(path.resolve()):old.sha(path) for path in paths}
    guard.update(old.source_guard())
    force.a.require(old.sha(args.history) == args.history_sha256,"history checksum mismatch")
    previous = force.load(args.history.read_bytes())
    force.a.require(previous["kind"] == "historical_conditioning_v1_development_not_qualification" and
                    previous["sequence"] == args.sequence and previous["control_admission"] is False,
                    "wrong historical baseline")
    old.verify(previous["source_and_input_sha256"])
    for path in paths[1:-1]:
        force.a.require(previous["source_and_input_sha256"].get(str(path.resolve())) == old.sha(path),
                        "historical baseline did not pin this input")
    sensitivity = force.load(args.sensitivity.read_bytes())
    old.verify(sensitivity["source_and_input_sha256"])
    force.a.require(sensitivity["family"] == "attitude" and sensitivity["sequence"] == args.sequence and
                    sensitivity["source_and_input_sha256"].get(str(args.source_closure.resolve())) == old.sha(args.source_closure),
                    "calibration compatibility proof not bound to this source")
    parent = force.load(args.parent.read_bytes());old.verify(parent["source_and_input_sha256"])
    context,frames = force.a.validate([force.load(row) for row in args.graph.read_bytes().splitlines()])
    force.a.require(context["source_trace_sha256"] == previous["source_trace_sha256"],"history source mismatch")
    index = next(k for k,frame in enumerate(frames) if frame["sequence"] == args.sequence)
    baseline = next(row for row in previous["results"] if row["depth"] == 8)
    force.a.require(baseline["status"] == "certified_stored_relaxation_outer_bounds_only" and index >= 7,
                    "missing eight-exposure certified baseline")
    selected = history.canonical(context,frames[index-7:index+1])
    packets = [force.load(row) for row in args.packets.read_bytes().splitlines()]
    force.a.require(old.sha(args.packets) == context["packets_sha256"],"original packet checksum mismatch")
    receipt = history.packet_admissions(selected,packets)
    inputs = force.refine_inputs(force.force_inputs(force.load(args.force_report.read_bytes()),
        args.force_report.read_bytes(),args.packets.read_bytes(),args.motion_report.read_bytes(),context),
        args.force_norm_report.read_bytes())
    raw = {row["start_us"]:row for row in inputs["observations"]}
    projected = {row["start_us"]:row for row in parent["projection"]["rows"]}
    forces = {}
    for frame in selected:
        chosen = force.selected(frame,projected)
        forces[frame["sequence"]] = {"projected":chosen,"raw":[raw[row["start_us"]] for row in chosen]}
    attitudes = angular.source_index(packets)
    model = parent["projection"]["lift_model"]
    closure = force.load(args.source_closure.read_bytes())
    force.a.require(closure["source_trace_sha256"] == previous["source_trace_sha256"],"compatibility source mismatch")
    combined = baseline["combined_enclosure"]
    rows = [];started = time.perf_counter()
    for factor in (F(1,2),F(1,4)):
        changed = hypothesis(model,factor)
        compatible = calibration.compatible(closure,changed["attitude_base_error_rad"])
        row = {"attitude_error_factor":str(factor),"attitude_error_rad":changed["attitude_base_error_rad"],
               "original_source_compatible":compatible,"changed_model":changed}
        if not compatible:
            row["status"] = "incompatible_not_scored";rows.append(row);continue
        try:
            tick = time.perf_counter()
            program,current,diagnostics = history.build(context,selected,attitudes,changed,forces,
                inputs["force_norm_bound_mps2"],norm.NormProgram)
            solved = force.solve_program(program,current,tick)
            combined = nested_intervals(solved,combined)
            row.update(status="hypothetical_conditional_outer_bound_not_qualification",
                       solve=solved,diagnostics=diagnostics)
        except (ValueError,RuntimeError) as error:
            row.update(status="unresolved_retain_broader_hypothesis_interval",error=str(error))
        row.update(combined_enclosure=combined,max_full_width_mps=max(hi-lo for lo,hi in combined))
        rows.append(row)
    old.verify(guard);old.verify(previous["source_and_input_sha256"])
    old.verify(parent["source_and_input_sha256"]);old.verify(sensitivity["source_and_input_sha256"])
    return {"schema_version":1,"kind":"calibrated_historical_conditioning_pilot_not_qualification",
        "sequence":args.sequence,"depth":8,"source_trace_sha256":previous["source_trace_sha256"],
        "original_eight_exposure_interval":baseline["combined_enclosure"],"results":rows,
        "original_receipts":receipt,"query_us_unchanged":frames[index]["evaluated_us"],
        "source_and_input_sha256":guard,"elapsed_s":time.perf_counter()-started,
        "only_changed_assumption":"hypothetically reduced base attitude error; original history retention diagnostic",
        "projected_original_outer_inputs_retained":True,"sensor_accuracy_physically_demonstrated":False,
        "all_continuous_nonlinear_constraints_represented":False,"E36_reaudited":False,
        "native_qualification":False,"control_admission":False,"physical_operations":False}


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
