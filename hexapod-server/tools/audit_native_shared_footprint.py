#!/usr/bin/env python3
"""Bounded shared-state footprint/geometry continuation. Offline, never control."""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import sys
import time

import audit_native_whole_window as old
from support import native_shared_footprint as graph
from support import native_shared_moment_conic as conic
# These original graph dependencies are normally imported lazily by a hook.
# Import them before capturing the source closure, not after the solve.
from support import native_endpoint_gyro_lift, native_linked_gyro_graph


def prepare(report_path,digest):
    old.frozen.need(old.frozen.sha(report_path) == digest,"whole-window prior checksum")
    prior = old.frozen.load(report_path)
    old.frozen.need(prior["kind"] == "whole_window_ground_footprint_outer_bound_not_qualification" and
        prior["status"] in ("certified_interval_intersection","no_gain_retain_prior") and
        prior["analysis"] is not None and prior["control_admission"] is False,"unscored/wrong whole-window prior")
    for name,value in prior["source_and_input_sha256"].items():old.frozen.need(old.frozen.sha(name) == value,"whole-window prior input/source changed")
    paths = {k:Path(v) for k,v in prior["input_paths"].items()}
    context,limits,_,receipts = old.prepare(paths,prior["bundle_sha256"],prior["prior_sha256"])
    old.frozen.need(prior["query_us_unchanged"] == context["query_us"] and prior["declared_limits"] == limits and
        prior["attitude_error_factor"] == context["attitude_error_factor"],"retimed/changed whole-window prior")
    return prior,paths,context,limits,receipts


def build(report_path,digest,link_point_depth=False):
    prior,paths,context,limits,receipts = prepare(report_path,digest)
    bundle = old.frozen.load(paths["bundle"])
    p,current,records,blocks,bindings = graph.reconstruct(context,paths,bundle)
    old_bounds,old_rows = list(p.bounds),list(p.rows)
    # Certified projected bounds are necessary constraints on these SAME
    # current variables, not a substitute for the new shared equations.
    for var,bounds in zip(current,prior["combined_enclosure_mps"]):p.row({var:1},bounds)
    added = graph.append_closure(p,context,limits,records,prior,link_point_depth)
    old.frozen.need(p.bounds[:len(old_bounds)] == old_bounds and p.rows[:len(old_rows)] == old_rows,"new closure changed old graph")
    return p,current,blocks,bindings,added,prior,paths,context,receipts


def guards(paths,report_path):
    root = Path(__file__).resolve().parent;files = {Path(report_path).resolve(),*paths.values()}
    for module in tuple(sys.modules.values()):
        name = getattr(module,"__file__",None)
        if name and Path(name).resolve().is_relative_to(root) and Path(name).name != "check_native_shared_footprint.py":files.add(Path(name).resolve())
    return {str(path.resolve()):old.frozen.sha(path) for path in sorted(files)}


def stored_rows(rows):return [[[k,float(v)] for k,v in sorted(entries.items())]+[["box",list(bounds)]] for entries,bounds in rows]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prior-report",required=True,type=Path);parser.add_argument("--prior-sha256",required=True)
    parser.add_argument("--bundle-output",required=True,type=Path);parser.add_argument("--build-only",action="store_true")
    parser.add_argument("--link-point-depth",action="store_true",help="additional necessary point-depth / existing inverse-depth-integral links")
    args = parser.parse_args();old.frozen.need(not args.bundle_output.exists(),"refuse to overwrite shared-graph evidence")
    started = time.monotonic()
    _,initial_paths,_,_,_ = prepare(args.prior_report,args.prior_sha256)
    guard = guards(initial_paths,args.prior_report)
    p,current,blocks,bindings,added,prior,paths,context,receipts = build(args.prior_report,args.prior_sha256,args.link_point_depth)
    print(json.dumps({"stage":"baseline_identical_and_shared_closure_added","bindings":len(bindings["nodes"]),"added":added["new_rows"]}),file=sys.stderr,flush=True)
    certs,steps,values = [],[],[];combined = prior["combined_enclosure_mps"];failure = None
    if not args.build_only:
        try:
            oracle = conic.Oracle(p,blocks)
            for var in current:
                pair = []
                for sign in (1,-1):
                    bound,info,_,cert = oracle.solve({var:1},sign)
                    pair.append(bound);steps.append(info);certs.append(cert)
                    print(json.dumps({"stage":"shared_closure_objective","axis":len(values),"sign":sign,"bound":bound,"solver_status":info["numerical_status"]}),file=sys.stderr,flush=True)
                values.append(pair)
            combined = [list(old.forces.a.intersection(a,b)) for a,b in zip(values,combined)]
            status = "certified_shared_closure_outer_bound"
        except (ValueError,RuntimeError) as error:failure = str(error);status = "unresolved_retain_prior"
    else:status = "build_only_not_scored"
    after_guard = guards(paths,args.prior_report)
    if after_guard != guard:
        print(json.dumps({"stage":"guard_mismatch","new_paths":sorted(set(after_guard)-set(guard)),
            "missing_paths":sorted(set(guard)-set(after_guard)),
            "changed_paths":[k for k in guard if k in after_guard and guard[k] != after_guard[k]]}),file=sys.stderr,flush=True)
    old.frozen.need(after_guard == guard,"shared-graph source/input changed")
    artifact = {"schema_version":1,"kind":"shared_footprint_graph_and_certificates_not_qualification",
        "bindings":bindings,"new_constraints":added,"bounds":p.bounds,"rows":stored_rows(p.rows),
        "rows_sha256":graph.psd.row_digest(p.rows),"blocks":[{"variables":b["variables"],"products":[[i,j,k] for (i,j),k in b["products"].items()]} for b in blocks],
        "certificates":certs,"source_and_input_sha256":guard,"prior_report":str(args.prior_report.resolve()),"prior_sha256":args.prior_sha256,
        "experiment":{"link_point_depth":args.link_point_depth},
        "control_admission":False,"physical_operations":False}
    data = json.dumps(artifact,allow_nan=False,separators=(",",":")).encode()
    with args.bundle_output.open("xb") as stream:stream.write(data)
    print(json.dumps({"schema_version":1,"kind":"shared_whole_window_footprint_pilot_not_qualification",
        "status":status,"failure":failure,"sequence":context["sequence"],"source_trace_sha256":context["source_trace_sha256"],
        "attitude_error_factor":context["attitude_error_factor"],"query_us_unchanged":context["query_us"],
        "prior_enclosure_mps":prior["combined_enclosure_mps"],"combined_enclosure_mps":combined,
        "max_full_width_mps":graph.w.m.p.up(max(F(b)-F(a) for a,b in combined)),"objective_results":steps,
        "new_constraints":added,"original_receipts":receipts,"baseline_binding_rows_sha256":bindings["baseline_rows_sha256"],
        "experiment":{"link_point_depth":args.link_point_depth},
        "baseline_exactly_reproduced":True,"same_original_moment_blocks":True,"full_PSD_subsumes_previous_derived_PSD_planes":True,
        "artifact":{"path":str(args.bundle_output.resolve()),"sha256":old.frozen.sha(args.bundle_output)},
        "source_and_input_sha256":guard,"elapsed_s":time.monotonic()-started,
        "old_model_rows_replaced":False,"truth_trajectory_read":False,"nonlinear_feasibility_proved":False,
        "uncertainty_qualified":False,"control_admission":False,"physical_operations":False},allow_nan=False))


if __name__ == "__main__":main()
