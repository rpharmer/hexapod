#!/usr/bin/env python3
"""Independent fixed-local containment and guarded relaxed-bundle validation."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import check_native_dependency_bounds as checker

KIND = "shared_moment_psd_planes_pilot_not_qualification"
STATUS = "certified_partial_psd_outer_bounds_only"


def validate_bundle(report,bundle):
    need = checker.reference.need
    need(report["kind"] == KIND and report["status"] == STATUS and report["control_admission"] is False,
         "wrong shared-moment result/scope")
    need(bundle["schema_version"] == 1 and bundle["kind"] == "guarded_relaxed_extrema_and_shared_moments_not_physical_witness" and
         bundle["nonlinear_feasibility_proved"] is False and bundle["control_admission"] is False and
         bundle["physical_operations"] is False,"bundle is not a relaxed candidate")
    for key in ("source_and_input_sha256","sequence","source_trace_sha256","query_us_unchanged","attitude_error_factor"):
        need(bundle[key] == report[key],"bundle/report identity mismatch")
    before,after = bundle["baseline_variable_bounds"],bundle["final_bounds"]
    need(before and after[:len(before)] == before,"old boxes changed in exported bundle")
    for lo,hi in after:need(math.isfinite(lo) and math.isfinite(hi) and lo <= hi,"invalid exported box")
    need(bundle["baseline_objective_order"] == ["x_min","x_max","y_min","y_max"] and
         len(bundle["baseline_numerical_primals"]) == 4,"baseline objective identity mismatch")
    for point in bundle["baseline_numerical_primals"]:
        need(len(point) == len(before) and all(math.isfinite(v) for v in point),"baseline candidate dimension/finiteness")
    for candidate in bundle["final_numerical_primals"]:
        need(len(candidate["values"]) == len(after) and all(math.isfinite(v) for v in candidate["values"]),
             "final candidate dimension/finiteness")
    need(len(bundle["final_numerical_primals"]) == 4,"incomplete four-objective candidate bundle")
    pairs = {}
    for x,y,z in bundle["point_product_bindings"]:
        need(all(type(k) is int and 0 <= k < len(before) for k in (x,y,z)) and x <= y,
             "foreign point-product variable")
        need((x,y) not in pairs,"duplicate point-product identity");pairs[x,y] = z
    variables = set()
    for var,raw,mid,radius in bundle["normalization_bindings"]:
        need(var not in variables and len(before) <= var < len(after) and 0 <= raw < len(before),
             "duplicate/foreign normalization")
        variables.add(var)
        need(checker.F(*map(int,mid)).denominator > 0 and checker.F(*map(int,radius)) > 0,
             "invalid normalization radius")
    need(0 < len(bundle["blocks"]) <= report["added"]["block_limit"] <= 8,"moment block budget")
    for block in bundle["blocks"]:
        ids = block["variables"]
        need(len(ids) == 5 and len(set(ids)) == 5 and set(ids) <= variables,"block scalar identity")
        products = {(i,j):k for i,j,k in block["products"]}
        need(len(products) == len(block["products"]) == 15 and
             set(products) == {(i,j) for i in range(5) for j in range(i,5)} and
             all(len(before) <= k < len(after) for k in products.values()),"block second-moment map")
    for row in bundle["separation_rounds"]:
        need(0 <= row["round"] <= report["added"]["separation_round_limit"] <= 2,"separation round budget")
    return {"baseline_candidates":4,"final_candidates":4,"shared_blocks":len(bundle["blocks"]),
            "numerical_candidates_not_physical_witnesses":True,"old_boxes_retained":True}


def main():
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument("--extrema",required=True,type=Path);p.add_argument("--extrema-sha256",required=True)
    args,rest = p.parse_known_args()
    report_parser = argparse.ArgumentParser(add_help=False)
    report_parser.add_argument("--report",required=True,type=Path)
    report_args,_ = report_parser.parse_known_args(rest)
    data = args.extrema.read_bytes()
    checker.reference.need(hashlib.sha256(data).hexdigest() == args.extrema_sha256,"bundle checksum mismatch")
    report = json.loads(report_args.report.read_bytes());bundle = json.loads(data)
    checker.reference.need(report["relaxed_extremum_bundle"]["sha256"] == args.extrema_sha256 and
                           report["relaxed_extremum_bundle"]["path"] == str(args.extrema.resolve()),"unbound candidate bundle")
    checked = validate_bundle(report,bundle)
    original,argv = checker.KINDS,sys.argv
    try:
        checker.KINDS = {**original,KIND:STATUS};sys.argv = [argv[0],*rest]
        result = checker.main()
    finally:checker.KINDS = original;sys.argv = argv
    checker.reference.need(args.extrema.read_bytes() == data,"bundle changed during check")
    result["relaxed_bundle_validation"] = checked
    result["source_and_input_sha256"][str(args.extrema.resolve())] = args.extrema_sha256
    result["source_and_input_sha256"][str(Path(__file__).resolve())] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    return result


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
