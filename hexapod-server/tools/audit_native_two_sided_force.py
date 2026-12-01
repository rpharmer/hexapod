#!/usr/bin/env python3
"""Two-sided force transport, original limits and arbitrary force covariance."""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import sys
import time

import audit_native_calibrated_history as c
from support import native_two_sided_force_transport as transport


def main():
    p = argparse.ArgumentParser(description=__doc__)
    names = ("history","parent","graph","packets","force-report","motion-report","force-norm-report","source-closure")
    for name in names:p.add_argument("--"+name,required=True,type=Path)
    p.add_argument("--history-sha256",required=True);p.add_argument("--sequence",required=True,type=int)
    p.add_argument("--calibrated-history",type=Path);p.add_argument("--calibrated-history-sha256")
    args = p.parse_args();a,old = c.force,c.old
    paths = [getattr(args,name.replace("-","_")) for name in names]
    if args.calibrated_history:paths.append(args.calibrated_history)
    a.a.require(bool(args.calibrated_history) == bool(args.calibrated_history_sha256),"conditional report requires checksum")
    guard = {str(path.resolve()):old.sha(path) for path in paths};guard.update(old.source_guard())
    a.a.require(old.sha(args.history) == args.history_sha256,"history checksum mismatch")
    baseline = a.load(args.history.read_bytes())
    a.a.require(baseline["kind"] == "historical_conditioning_v1_development_not_qualification" and
                baseline["sequence"] == args.sequence and baseline["control_admission"] is False,"wrong historical baseline")
    old.verify(baseline["source_and_input_sha256"])
    for path in paths[1:7]:
        a.a.require(baseline["source_and_input_sha256"].get(str(path.resolve())) == old.sha(path),"unbound original input")
    parent = a.load(args.parent.read_bytes());old.verify(parent["source_and_input_sha256"])
    context,frames = a.a.validate([a.load(row) for row in args.graph.read_bytes().splitlines()])
    index = next(k for k,frame in enumerate(frames) if frame["sequence"] == args.sequence)
    a.a.require(index >= 7 and context["source_trace_sha256"] == baseline["source_trace_sha256"],"history source mismatch")
    selected = c.history.canonical(context,frames[index-7:index+1])
    packets = [a.load(row) for row in args.packets.read_bytes().splitlines()]
    a.a.require(old.sha(args.packets) == context["packets_sha256"],"packet checksum mismatch")
    receipt = c.history.packet_admissions(selected,packets)
    inputs = a.refine_inputs(a.force_inputs(a.load(args.force_report.read_bytes()),args.force_report.read_bytes(),
             args.packets.read_bytes(),args.motion_report.read_bytes(),context),args.force_norm_report.read_bytes())
    raw = {row["start_us"]:row for row in inputs["observations"]};projected = {row["start_us"]:row for row in parent["projection"]["rows"]}
    forces = {}
    for frame in selected:
        chosen = a.selected(frame,projected)
        forces[frame["sequence"]] = {"projected":chosen,"raw":[raw[row["start_us"]] for row in chosen]}
    model = parent["projection"]["lift_model"]
    expected = next(row for row in baseline["results"] if row["depth"] == 8)
    a.a.require(expected["status"] == "certified_stored_relaxation_outer_bounds_only","missing eight-exposure score")
    broad = expected["combined_enclosure"];factor = "1"
    if args.calibrated_history:
        a.a.require(old.sha(args.calibrated_history) == args.calibrated_history_sha256,"conditional report checksum mismatch")
        conditional = a.load(args.calibrated_history.read_bytes());old.verify(conditional["source_and_input_sha256"])
        a.a.require(conditional["kind"] == "calibrated_historical_conditioning_pilot_not_qualification" and
                    conditional["sequence"] == args.sequence and conditional["source_trace_sha256"] == context["source_trace_sha256"] and
                    conditional["source_and_input_sha256"].get(str(args.history.resolve())) == args.history_sha256,"conditional source mismatch")
        expected = next(row for row in conditional["results"] if row["attitude_error_factor"] == "1/4")
        a.a.require(expected["status"] == "hypothetical_conditional_outer_bound_not_qualification" and
                    expected["original_source_compatible"] is True,"conditional score unavailable")
        model = c.hypothesis(model,F(1,4));a.a.require(model == expected["changed_model"],"unrelated model change")
        broad = expected["combined_enclosure"];factor = "1/4"
    closure = a.load(args.source_closure.read_bytes())
    a.a.require(closure["source_trace_sha256"] == context["source_trace_sha256"] and
                c.calibration.compatible(closure,model["attitude_base_error_rad"]),"source incompatible with declared bounds")
    attitudes = c.angular.source_index(packets)
    build = lambda:c.history.build(context,selected,attitudes,model,forces,inputs["force_norm_bound_mps2"],c.norm.NormProgram)
    started = time.perf_counter();normal,current,_ = build()
    # Recompute the pinned original score before adding any relation.
    before = a.solve_program(normal,current,time.perf_counter())
    a.a.require([row["enclosure"] for row in before["axes"]] == [row["enclosure"] for row in expected["solve"]["axes"]],
                "exact pinned baseline not reproduced")
    print(json.dumps({"stage":"exact_baseline_reproduced","elapsed_s":time.perf_counter()-started}),file=sys.stderr,flush=True)
    program,current,diagnostics = transport.build_augmented(build)
    try:
        after = a.solve_program(program,current,time.perf_counter())
        combined = c.nested_intervals(after,broad);status = "certified_two_sided_transport_outer_bounds_only"
    except (ValueError,RuntimeError) as error:
        after = {"error":str(error)};combined = broad;status = "unresolved_retain_prior_outer_bound"
    old.verify(guard);old.verify(baseline["source_and_input_sha256"]);old.verify(parent["source_and_input_sha256"])
    if args.calibrated_history:old.verify(conditional["source_and_input_sha256"])
    return {"schema_version":1,"kind":"two_sided_force_transport_pilot_not_qualification",
        "sequence":args.sequence,"source_trace_sha256":context["source_trace_sha256"],"depth":8,
        "attitude_error_factor":factor,"status":status,"original_eight_exposure_interval":broad,
        "baseline_exactly_reproduced":True,"graph":diagnostics,"solve":after,"combined_enclosure":combined,
        "max_full_width_mps":max(hi-lo for lo,hi in combined),"original_receipts":receipt,
        "query_us_unchanged":frames[index]["evaluated_us"],"original_source_compatible":True,
        "original_allowances_changed_in_this_continuation":False,"force_density_assumed_constant":False,
        "source_and_input_sha256":guard,"elapsed_s":time.perf_counter()-started,
        "nonlinear_feasibility_proved":False,"native_qualification":False,"control_admission":False,"physical_operations":False}


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
