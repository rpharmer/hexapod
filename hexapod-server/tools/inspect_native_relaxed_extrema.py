#!/usr/bin/env python3
"""Numerical relaxation-gap census, never nonlinear-history feasibility.

Only finite-scalar point-product bindings are tested. An integrated product
is not replaced by a product of integrals. Strict gaps have no epsilon but
are numerical diagnostics, not exact witnesses or exclusion certificates.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path


def need(test,message):
    if not test:raise ValueError(message)


def point_census(values,bounds,bindings,angles):
    need(len(values) == len(bounds) and all(math.isfinite(x) for x in values),"candidate dimension/finiteness")
    discrepancies = [];zero_domain_errors = 0
    for x,y,z in bindings:
        error = abs(F(values[z])-F(values[x])*F(values[y]))
        scale = max(abs(F(v)*F(w)) for v in bounds[x] for w in bounds[y])
        if scale == 0 and error > 0:zero_domain_errors += 1
        discrepancies.append((float(error/scale) if scale else 0.,x,y,z,float(error)))
    discrepancies.sort(key=lambda row:(-row[0],row[1:4]))
    angle_gaps = []
    for group in angles:
        radius = F(*map(int,group["radius_exact"]))
        squared = sum(F(values[k])**2 for k in group["variables"])
        angle_gaps.append(float(squared/(radius*radius)-1))
    return {"nonzero_point_product_discrepancies":sum(row[4] > 0 for row in discrepancies),
            "zero_domain_nonzero_numerical_products":zero_domain_errors,
            "point_products_tested":len(bindings),"worst_normalized_point_product_discrepancies":discrepancies[:8],
            "max_angle_squared_norm_fraction_excess":max(angle_gaps,default=0.),
            "scope":"Numerical LP candidate diagnostic only; no nonlinear feasibility or physical impossibility inference"}


def block_census(values,blocks):
    import numpy as np
    result = []
    for number,block in enumerate(blocks):
        ids = block["variables"];m = np.ones((len(ids)+1,len(ids)+1))
        for i,k in enumerate(ids):m[0,i+1] = m[i+1,0] = values[k]
        for i,j,k in block["products"]:m[i+1,j+1] = m[j+1,i+1] = values[k]
        need(np.isfinite(m).all(),"nonfinite moment matrix")
        z = np.array([1.,*[values[k] for k in ids]])
        result.append({"block":number,"minimum_numerical_eigenvalue":float(np.linalg.eigvalsh(m)[0]),
                       "rank_one_frobenius_gap":float(np.linalg.norm(m-np.outer(z,z)))})
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--extrema",required=True,type=Path);p.add_argument("--extrema-sha256",required=True)
    args = p.parse_args();data = args.extrema.read_bytes()
    need(hashlib.sha256(data).hexdigest() == args.extrema_sha256,"bundle checksum mismatch")
    bundle = json.loads(data)
    need(bundle["kind"] == "guarded_relaxed_extrema_and_shared_moments_not_physical_witness" and
         bundle["control_admission"] is False and bundle["nonlinear_feasibility_proved"] is False,"wrong candidate/scope")
    guards = {str(args.extrema.resolve()):args.extrema_sha256,**bundle["source_and_input_sha256"]}
    guards[str(Path(__file__).resolve())] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    def verify():
        for name,digest in guards.items():need(hashlib.sha256(Path(name).read_bytes()).hexdigest() == digest,"source/input changed")
    verify();results = []
    for stage in ("baseline","final"):
        candidates = bundle["baseline_numerical_primals"] if stage == "baseline" else [row["values"] for row in bundle["final_numerical_primals"]]
        bounds = bundle["baseline_variable_bounds"] if stage == "baseline" else bundle["final_bounds"]
        for objective,values in zip(bundle["baseline_objective_order"],candidates):
            row = {"stage":stage,"objective":objective,
                   "point_product_census":point_census(values,bounds,bundle["point_product_bindings"],bundle["angle_acquisitions"])}
            if stage == "final":row["moment_blocks"] = block_census(values,bundle["blocks"])
            results.append(row)
    verify()
    return {"schema_version":1,"kind":"relaxed_extremum_consistency_diagnostic_not_feasibility_or_qualification",
        "sequence":bundle["sequence"],"attitude_error_factor":bundle["attitude_error_factor"],"results":results,
        "source_and_input_sha256":guards,"nonlinear_feasibility_proved":False,"control_admission":False,"physical_operations":False}


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
