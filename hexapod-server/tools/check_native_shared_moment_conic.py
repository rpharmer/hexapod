#!/usr/bin/env python3
"""Independent rational replay of full-PSD Gram bounds and exact-source check.

No numerical solver, matrix eigensolver or cone-feasibility tolerance is used.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
import sys

import check_native_shared_moments as structure
import check_native_dependency_bounds as reference
from support.native_shared_moment_psd import row_digest

KIND = "shared_moment_full_psd_oracle_not_qualification"
STATUS = "certified_Gram_outer_bounds_only"


def lower_bound(bounds,rows,blocks,cert):
    """Independent scalar-polynomial expansion, not the solver's certificate function."""
    need = reference.reference.need
    need(cert["sign"] in (1,-1) and len(cert["row_multipliers"]) == len(rows),"certificate dimensions/sign")
    coefficients = [F(0)]*len(bounds);constant = F(0)
    for k,value in cert["objective"]:coefficients[k] += F(value)*cert["sign"]
    for (terms,box),multiplier in zip(rows,cert["row_multipliers"]):
        multiplier = F(multiplier)
        constant += multiplier*F(box[0] if multiplier >= 0 else box[1])
        for k,value in terms.items():coefficients[k] -= multiplier*F(value)
    gram_blocks = cert["rational_gram_vector_binary64_values"]
    need(len(gram_blocks) == len(blocks),"Gram block count")
    for block,vectors in zip(blocks,gram_blocks):
        n = len(block["variables"]);products = {(i,j):k for i,j,k in block["products"]}
        for vector in vectors:
            need(len(vector) == n+1 and all(math.isfinite(v) for v in vector),"Gram vector dimension/finiteness")
            g = list(map(F,vector));constant -= g[0]**2
            for i,k in enumerate(block["variables"]):coefficients[k] -= 2*g[0]*g[i+1]
            for i in range(n):
                coefficients[products[i,i]] -= g[i+1]**2
                for j in range(i+1,n):coefficients[products[i,j]] -= 2*g[i+1]*g[j+1]
    return constant+sum(value*F(bounds[k][0] if value >= 0 else bounds[k][1]) for k,value in enumerate(coefficients))


def verify_certificates(report,bundle):
    need = reference.reference.need
    need(report["kind"] == KIND and report["status"] == STATUS,"no new certified oracle result")
    # Reuse only dimension/identity checks; the actual kind and exact Gram
    # certificate are checked here, without relabelling any stored artifact.
    structure.validate_bundle({**report,"kind":structure.KIND,"status":structure.STATUS},bundle)
    rows = []
    for row in bundle["complete_stored_rows"]:
        need(row and row[-1][0] == "box","stored row encoding")
        entries = dict(row[:-1]);box = row[-1][1]
        need(len(entries) == len(row)-1 and all(type(k) is int and 0 <= k < len(bundle["final_bounds"]) and
             math.isfinite(v) for k,v in entries.items()),"duplicate/foreign row coefficient")
        need(len(box) == 2 and all(math.isfinite(v) for v in box) and box[0] <= box[1],"stored row bounds")
        rows.append((entries,box))
    need(row_digest(rows) == bundle["final_rows_sha256"],"stored row checksum mismatch")
    certs = bundle["exact_Gram_certificates"]
    need(len(certs) == 4 and len(report["solve"]["axes"]) == 2,"four-objective certificate count")
    certified = []
    for index,cert in enumerate(certs):
        need(cert["sign"] == (1 if index%2 == 0 else -1) and len(cert["objective"]) == 1 and cert["objective"][0][1] == 1,
             "changed objective order")
        exact = lower_bound(bundle["final_bounds"],rows,bundle["blocks"],cert)
        need(exact == F(*map(int,cert["exact_lower_bound"])),"exact Gram certificate mismatch")
        # Check the stored binary64 bound is outward; no epsilon.
        bound = F(cert["certified_bound"])
        need(bound <= exact if cert["sign"] == 1 else bound >= -exact,"inward rounded Gram bound")
        info = report["solve"]["axes"][index//2]["min_info" if index%2 == 0 else "max_info"]
        need(info["exact_rational_Gram_Lagrangian_bound"] == cert["certified_bound"],"unbound reported Gram value")
        certified.append(cert["certified_bound"])
    for axis in range(2):
        c0,c1 = certs[2*axis:2*axis+2]
        need(c0["objective"] == c1["objective"],"min/max changed variable")
        var = c0["objective"][0][0];lo,hi = certified[2*axis:2*axis+2]
        box = bundle["final_bounds"][var];enclosure = [max(lo,box[0]),min(hi,box[1])]
        need(enclosure[0] <= enclosure[1] and enclosure == report["solve"]["axes"][axis]["enclosure"],"derived axis interval mismatch")
        prior = report["original_eight_exposure_interval"][axis]
        combined = [max(enclosure[0],prior[0]),min(enclosure[1],prior[1])]
        need(combined[0] <= combined[1] and combined == report["combined_enclosure"][axis],"derived prior intersection mismatch")
    return {"exact_rational_Gram_certificates_replayed":4,"stored_rows":len(rows),
            "PSD_valid_by_rational_Gram_construction":True,"numerical_status_not_trusted":True}


def main():
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument("--extrema",required=True,type=Path);p.add_argument("--extrema-sha256",required=True)
    args,rest = p.parse_known_args();rp = argparse.ArgumentParser(add_help=False)
    rp.add_argument("--report",required=True,type=Path);report_args,_ = rp.parse_known_args(rest)
    data = args.extrema.read_bytes();need = reference.reference.need
    need(hashlib.sha256(data).hexdigest() == args.extrema_sha256,"oracle bundle checksum mismatch")
    bundle = json.loads(data);report = json.loads(report_args.report.read_bytes())
    need(report["relaxed_extremum_bundle"]["sha256"] == args.extrema_sha256 and
         report["relaxed_extremum_bundle"]["path"] == str(args.extrema.resolve()),"unbound oracle bundle")
    frozen = bundle["frozen_moment_bundle"]
    need(frozen == report["frozen_moment_bundle"],"frozen pilot identity mismatch")
    frozen_data = Path(frozen["path"]).read_bytes()
    need(hashlib.sha256(frozen_data).hexdigest() == frozen["sha256"],"frozen pilot artifact changed")
    replayed = verify_certificates(report,bundle)
    original,argv = reference.KINDS,sys.argv
    try:
        reference.KINDS = {**original,KIND:STATUS};sys.argv = [argv[0],*rest];result = reference.main()
    finally:reference.KINDS = original;sys.argv = argv
    need(args.extrema.read_bytes() == data and Path(frozen["path"]).read_bytes() == frozen_data,"artifact changed during check")
    result["independent_Gram_replay"] = replayed
    result["source_and_input_sha256"].update({str(args.extrema.resolve()):args.extrema_sha256,frozen["path"]:frozen["sha256"]})
    for path in (Path(__file__).resolve(),Path(structure.__file__).resolve(),Path(sys.modules[row_digest.__module__].__file__).resolve()):
        result["source_and_input_sha256"][str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
    return result


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
