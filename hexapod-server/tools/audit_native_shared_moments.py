#!/usr/bin/env python3
"""Offline shared-moment PSD-plane pilot and guarded relaxed-extremum export.

Same original or explicitly conditional history model; never an online worker.
Eight 6x6 blocks and two separation rounds per objective at most.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import audit_native_projected_products as workflow
from support.native_shared_moment_psd import Kernel


def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--extrema-json",required=True,type=Path)
    parser.add_argument("--moment-blocks",type=int,default=8)
    parser.add_argument("--moment-rounds",type=int,default=2)
    args,remainder = parser.parse_known_args()
    if args.extrema_json.exists():raise ValueError("refuse to overwrite relaxed-extremum bundle")
    kernel = Kernel(args.moment_blocks,args.moment_rounds)
    original,doc,argv = workflow.cuts,workflow.__doc__,sys.argv
    try:
        workflow.cuts = kernel;workflow.__doc__ = __doc__;sys.argv = [argv[0],*remainder]
        result = workflow.main()
    finally:
        workflow.cuts = original;workflow.__doc__ = doc;sys.argv = argv
    result["kind"] = "shared_moment_psd_planes_pilot_not_qualification"
    result["status"] = {"certified_projected_product_outer_bounds_only":"certified_partial_psd_outer_bounds_only",
                        "unresolved_retain_prior_outer_bound":"unresolved_retain_prior_outer_bound"}[result["status"]]
    result["shared_moment_separation"] = kernel.rounds
    result["method_scope"] = "Finite necessary PSD supporting planes; not an SDP or nonlinear trajectory certificate"
    bundle = kernel.bundle()
    for key in ("source_and_input_sha256","sequence","source_trace_sha256","query_us_unchanged","attitude_error_factor"):
        bundle[key] = result[key]
    data = json.dumps(bundle,allow_nan=False,separators=(",",":")).encode()
    with args.extrema_json.open("xb") as stream:stream.write(data)
    result["relaxed_extremum_bundle"] = {"path":str(args.extrema_json.resolve()),"sha256":hashlib.sha256(data).hexdigest(),
                                         "bytes":len(data),"physical_witness":False}
    return result


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
