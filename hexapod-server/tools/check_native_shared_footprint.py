#!/usr/bin/env python3
"""Rebuild shared-state bindings/equations; replay rational Gram certificates.

No numerical solve is invoked. HiGHS is used only as the existing graph's
assembly backend. Optional source motion is read strictly after verification.
"""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path

import audit_native_shared_footprint as driver
import check_native_shared_moment_conic as independent


def verify(report,artifact,p,current,blocks,bindings,added,prior):
    need = driver.old.frozen.need
    need(report["kind"] == "shared_whole_window_footprint_pilot_not_qualification" and
         report["status"] == "certified_shared_closure_outer_bound" and report["control_admission"] is False and
         report["uncertainty_qualified"] is False and report["nonlinear_feasibility_proved"] is False,"no certified shared-closure result")
    need(json.loads(json.dumps(bindings)) == artifact["bindings"],"original state/acquisition bindings differ")
    need(added == artifact["new_constraints"] == report["new_constraints"],"shared geometry or derived closure changed")
    need(p.bounds == [tuple(x) for x in artifact["bounds"]] and driver.stored_rows(p.rows) == artifact["rows"] and
         driver.graph.psd.row_digest(p.rows) == artifact["rows_sha256"],"stored equations not exactly reproduced")
    expected_blocks = [{"variables":b["variables"],"products":[[i,j,k] for (i,j),k in b["products"].items()]} for b in blocks]
    need(expected_blocks == artifact["blocks"],"frozen moment/cone binding changed")
    certs = artifact["certificates"];need(len(certs) == len(report["objective_results"]) == 4,"incomplete bound certificates")
    pairs = [[],[]]
    for k,cert in enumerate(certs):
        need(cert["objective"] == [[current[k//2],1]] and cert["sign"] == (1 if k%2 == 0 else -1),"wrong objective/current variable")
        exact = independent.lower_bound(p.bounds,p.rows,artifact["blocks"],cert)
        need(exact == F(*map(int,cert["exact_lower_bound"])),"rational Gram certificate differs")
        bound = F(cert["certified_bound"])
        need(bound <= exact if cert["sign"] == 1 else bound >= -exact,"inward Gram bound")
        need(report["objective_results"][k]["exact_rational_Gram_Lagrangian_bound"] == cert["certified_bound"],"unbound objective result")
        pairs[k//2].append(cert["certified_bound"])
    combined = [list(driver.old.forces.a.intersection(a,b)) for a,b in zip(pairs,prior["combined_enclosure_mps"])]
    need(combined == report["combined_enclosure_mps"] and report["prior_enclosure_mps"] == prior["combined_enclosure_mps"],"wrong inherited/intersected bound")
    need(report["max_full_width_mps"] == driver.graph.w.m.p.up(max(F(b)-F(a) for a,b in combined)),"wrong full-width score")
    return {"original_bindings_and_all_stored_rows_exactly_rebuilt":True,"rational_Gram_certificates_replayed":4,
            "numeric_solver_status_or_feasibility_not_used_as_proof":True}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report",required=True,type=Path);parser.add_argument("--report-sha256",required=True)
    for name in ("export","trace","source-closure"):
        parser.add_argument("--"+name,type=Path);parser.add_argument("--"+name+"-sha256")
    args = parser.parse_args();need = driver.old.frozen.need;sha = driver.old.frozen.sha
    need(sha(args.report) == args.report_sha256,"shared-closure report checksum")
    report = driver.old.frozen.load(args.report);path = Path(report["artifact"]["path"])
    need(sha(path) == report["artifact"]["sha256"],"graph artifact checksum")
    artifact = driver.old.frozen.load(path)
    need(artifact["source_and_input_sha256"] == report["source_and_input_sha256"],"crossed graph/source context")
    for name,digest in report["source_and_input_sha256"].items():need(sha(name) == digest,"shared-closure input/source changed")
    need(artifact["experiment"] == report["experiment"] and set(artifact["experiment"]) == {"link_point_depth"} and
         type(artifact["experiment"]["link_point_depth"]) is bool,"changed experiment scope")
    p,current,blocks,bindings,added,prior,paths,context,_ = driver.build(Path(artifact["prior_report"]),artifact["prior_sha256"],artifact["experiment"]["link_point_depth"])
    need(report["sequence"] == context["sequence"] and report["query_us_unchanged"] == context["query_us"] and
         report["attitude_error_factor"] == context["attitude_error_factor"] and
         report["source_trace_sha256"] == context["source_trace_sha256"],"query/error/frame context changed")
    result = verify(report,artifact,p,current,blocks,bindings,added,prior)
    result.update(kind="shared_footprint_graph_and_Gram_replay_not_qualification",report_sha256=args.report_sha256,
        artifact_sha256=sha(path),checker_sha256=sha(__file__),control_admission=False,physical_operations=False)
    names = ("export","trace","source_closure")
    present = [getattr(args,name) is not None or getattr(args,name+"_sha256") is not None for name in names]
    need(not any(present) or all(present),"post-solve reference check needs all guarded inputs")
    if any(present):
        import check_native_dependency_bounds as reference
        data = {}
        for name in names:
            file = getattr(args,name);need(file and sha(file) == getattr(args,name+"_sha256"),"post-solve source checksum")
            data[name] = file.read_bytes()
        header,knots,_,footer = reference.reference.motion.load_verified_motion(data["export"],data["trace"])
        closure = driver.old.forces.load(data["source_closure"])
        frozen = driver.old.frozen.load(paths["bundle"])
        need(frozen["source_and_input_sha256"].get(str(args.source_closure.resolve())) == args.source_closure_sha256 and
             header["source_trace_sha256"] == closure["source_trace_sha256"] == report["source_trace_sha256"] and
             footer["payload_sha256"] == closure["export_payload_sha256"],"crossed exact-source context")
        actual = reference.local_velocity_at(knots,report["query_us_unchanged"])
        need(reference.contains(report["combined_enclosure_mps"],actual),"shared-closure bound excludes exact fixed-local source")
        result["post_solve_source_check"] = {"axes_contained_without_epsilon":2,"reference_used_only_after_solve":True,
            "local_velocity_exact":[[str(v.numerator),str(v.denominator)] for v in actual[:2]],
            "frame":"fixed_local_gravity_frame_not_body",
            "input_sha256":{str(getattr(args,name).resolve()):getattr(args,name+"_sha256") for name in names}}
        need(all(getattr(args,name).read_bytes() == value for name,value in data.items()),"source changed during check")
    need(sha(args.report) == args.report_sha256 and sha(path) == report["artifact"]["sha256"] and
         all(sha(name) == digest for name,digest in report["source_and_input_sha256"].items()),"artifact/input changed during verification")
    print(json.dumps(result,allow_nan=False))


if __name__ == "__main__":main()
