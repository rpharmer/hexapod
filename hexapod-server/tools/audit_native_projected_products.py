#!/usr/bin/env python3
"""Bounded shared-angle/product continuation on original or conditional history.

No new sensor accuracy assumption by default. Optional quarter accuracy is
explicitly bound to the separately scored C3 changed-contract report.
"""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import sys
import time

import audit_native_calibrated_history as c
from support import native_projected_product_cuts as cuts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    names = ("history","parent","graph","packets","force-report","motion-report","force-norm-report","source-closure")
    for name in names:parser.add_argument("--"+name,required=True,type=Path)
    parser.add_argument("--history-sha256",required=True)
    parser.add_argument("--sequence",required=True,type=int)
    parser.add_argument("--directions",choices=("pairs","mixed"),default="pairs")
    parser.add_argument("--calibrated-history",type=Path);parser.add_argument("--calibrated-history-sha256")
    args = parser.parse_args()
    a,old = c.force,c.old
    paths = [getattr(args,name.replace("-","_")) for name in names]
    if args.calibrated_history:paths.append(args.calibrated_history)
    a.a.require(bool(args.calibrated_history) == bool(args.calibrated_history_sha256),"calibration report requires checksum")
    guard = {str(path.resolve()):old.sha(path) for path in paths};guard.update(old.source_guard())
    a.a.require(old.sha(args.history) == args.history_sha256,"history checksum mismatch")
    baseline = a.load(args.history.read_bytes())
    a.a.require(baseline["kind"] == "historical_conditioning_v1_development_not_qualification" and
                baseline["sequence"] == args.sequence and baseline["control_admission"] is False,"wrong historical baseline")
    old.verify(baseline["source_and_input_sha256"])
    for path in paths[1:7]:
        a.a.require(baseline["source_and_input_sha256"].get(str(path.resolve())) == old.sha(path),"unbound historical input")
    parent = a.load(args.parent.read_bytes());old.verify(parent["source_and_input_sha256"])
    context,frames = a.a.validate([a.load(row) for row in args.graph.read_bytes().splitlines()])
    index = next(k for k,frame in enumerate(frames) if frame["sequence"] == args.sequence)
    a.a.require(index >= 7 and context["source_trace_sha256"] == baseline["source_trace_sha256"],"source/history mismatch")
    selected = c.history.canonical(context,frames[index-7:index+1])
    packets = [a.load(row) for row in args.packets.read_bytes().splitlines()]
    a.a.require(old.sha(args.packets) == context["packets_sha256"],"original packet mismatch")
    receipt = c.history.packet_admissions(selected,packets)
    inputs = a.refine_inputs(a.force_inputs(a.load(args.force_report.read_bytes()),args.force_report.read_bytes(),
             args.packets.read_bytes(),args.motion_report.read_bytes(),context),args.force_norm_report.read_bytes())
    raw = {row["start_us"]:row for row in inputs["observations"]}
    projected = {row["start_us"]:row for row in parent["projection"]["rows"]}
    forces = {}
    for frame in selected:
        chosen = a.selected(frame,projected)
        forces[frame["sequence"]] = {"projected":chosen,"raw":[raw[row["start_us"]] for row in chosen]}
    model = parent["projection"]["lift_model"]
    expected = next(row for row in baseline["results"] if row["depth"] == 8)
    a.a.require(expected["status"] == "certified_stored_relaxation_outer_bounds_only","unscored eight-exposure baseline")
    broad = expected["combined_enclosure"];factor = "1"
    if args.calibrated_history:
        a.a.require(old.sha(args.calibrated_history) == args.calibrated_history_sha256,"conditional report checksum")
        conditional = a.load(args.calibrated_history.read_bytes());old.verify(conditional["source_and_input_sha256"])
        a.a.require(conditional["kind"] == "calibrated_historical_conditioning_pilot_not_qualification" and
                    conditional["sequence"] == args.sequence and conditional["source_trace_sha256"] == context["source_trace_sha256"] and
                    conditional["source_and_input_sha256"].get(str(args.history.resolve())) == args.history_sha256,
                    "conditional history identity mismatch")
        expected = next(row for row in conditional["results"] if row["attitude_error_factor"] == "1/4")
        a.a.require(expected["status"] == "hypothetical_conditional_outer_bound_not_qualification" and
                    expected["original_source_compatible"] is True,"unsupported conditional baseline")
        model = c.hypothesis(model,F(1,4))
        a.a.require(model == expected["changed_model"],"unrelated model assumption changed")
        broad = expected["combined_enclosure"];factor = "1/4"
    attitudes = c.angular.source_index(packets)
    closure = a.load(args.source_closure.read_bytes())
    a.a.require(closure["source_trace_sha256"] == context["source_trace_sha256"] and
                c.calibration.compatible(closure,model["attitude_base_error_rad"]),
                "original source is not compatible with the declared model")
    build = lambda:c.history.build(context,selected,attitudes,model,forces,
                                   inputs["force_norm_bound_mps2"],c.norm.NormProgram)
    started = time.perf_counter()
    normal,normal_current,_ = build()
    (program,current,diagnostics),products = cuts.build_recorded(build)
    a.a.require(normal.bounds == program.bounds and normal.rows == program.rows and normal_current == current,
                "product recording changed original graph")
    program.apply_cuts();all_cuts = cuts.rows(program,products,args.directions)
    a.a.require(all_cuts,"no original point products available")
    print(json.dumps({"stage":"recorded_graph_identical","families":len(cuts.families(program,products)),
                      "proposed_rows":len(all_cuts)}),file=sys.stderr,flush=True)
    before = [];primal_census = []
    for variable in current:
        pair = []
        for sign in (1,-1):
            value,info = program.solve({variable:1},sign)
            pair.append(value);primal_census.append(cuts.census(all_cuts,program.h.getSolution().col_value))
        before.append(list(a.a.intersection(pair,program.bounds[variable])))
    a.a.require(before == [row["enclosure"] for row in expected["solve"]["axes"]],
                "exact pinned baseline not reproduced")
    print(json.dumps({"stage":"exact_baseline_reproduced","elapsed_s":time.perf_counter()-started}),
          file=sys.stderr,flush=True)
    added = cuts.apply(program,all_cuts)
    try:
        after = a.solve_program(program,current,time.perf_counter())
        combined = c.nested_intervals(after,broad);status = "certified_projected_product_outer_bounds_only"
    except (ValueError,RuntimeError) as error:
        after = {"error":str(error)};combined = broad;status = "unresolved_retain_prior_outer_bound"
    old.verify(guard);old.verify(baseline["source_and_input_sha256"]);old.verify(parent["source_and_input_sha256"])
    if args.calibrated_history:old.verify(conditional["source_and_input_sha256"])
    return {"schema_version":1,"kind":"projected_same_error_ball_products_pilot_not_qualification",
        "sequence":args.sequence,"source_trace_sha256":context["source_trace_sha256"],"depth":8,
        "attitude_error_factor":factor,"directions":args.directions,"status":status,
        "original_eight_exposure_interval":broad,"baseline_exactly_reproduced":True,
        "recording_preserves_all_equations":True,"numerical_extremum_census":primal_census,
        "product_families":len(cuts.families(program,products)),"point_products_recorded":len(products),
        "added":added,"graph":diagnostics,"solve":after,"combined_enclosure":combined,
        "max_full_width_mps":max(hi-lo for lo,hi in combined),"original_receipts":receipt,
        "query_us_unchanged":frames[index]["evaluated_us"],"original_source_compatible":True,
        "original_allowances_changed_in_this_continuation":False,"elapsed_s":time.perf_counter()-started,
        "source_and_input_sha256":guard,"nonlinear_feasibility_proved":False,
        "native_qualification":False,"control_admission":False,"physical_operations":False}


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
