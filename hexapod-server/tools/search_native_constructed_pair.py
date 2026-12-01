#!/usr/bin/env python3
"""Bounded X-extrema search within a truth-free continuous construction family.

Local optimization is a proposal only. All original observations remain;
failure cannot exclude an explanation or prove a whole-model bound.
"""
import argparse
import copy
import json
import math
from pathlib import Path
import time

from support import native_constructed_history as h


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--candidate",required=True,type=Path);p.add_argument("--candidate-sha256",required=True)
    p.add_argument("--output-dir",required=True,type=Path);p.add_argument("--call-budget-per-sign",type=int,default=256)
    args = p.parse_args()
    h.need(h.sha(args.candidate) == args.candidate_sha256 and not args.output_dir.exists() and
           64 <= args.call_budget_per_sign <= 384,"guarded candidate, bounded budget and new output directory required")
    candidate = h.load(args.candidate)
    h.need(candidate["kind"] == "sensor_constructed_retained_history_not_validated_or_qualified" and
           candidate["truth_trajectory_read"] is False and len(candidate["parameters"]) == 31,"wrong construction family")
    guards = {**candidate["source_and_input_sha256"],str(args.candidate.resolve()):args.candidate_sha256,
              str(Path(__file__).resolve()):h.sha(__file__)}
    for name,digest in guards.items():h.need(h.sha(name) == digest,"source/input changed")
    context = h.context(*(candidate["input_paths"][n] for n in ("bundle","graph","packets","force_report","parent","policy")))
    import numpy as np
    from scipy.optimize import minimize
    scale = np.array([.1]*4+[context["attitude_family_radius_rad"]]*27)
    cap = context["attitude_family_radius_rad"]/math.sqrt(3.)
    while 3*h.F(cap)**2 > h.F(context["attitude_family_radius_rad"])**2:cap = math.nextafter(cap,0.)
    lower = np.array([.08,-.8,-.8,-.5]+[-cap]*27)/scale
    upper = np.array([.3,.8,.8,.5]+[cap]*27)/scale
    results = [];started = time.perf_counter();args.output_dir.mkdir()
    class Budget(Exception):pass
    for sign in (1,-1):
        model = h.Model(context);seen = {};attempts = [];best = None
        def evaluate(y):
            nonlocal best
            key = tuple(map(float,y))
            if key in seen:return seen[key]
            if len(attempts) >= args.call_budget_per_sign:raise Budget()
            x = np.asarray(y)*scale;residual = model.residual(x);velocity = model.predictions(x)[2]
            maximum = float(np.max(np.abs(residual)));entry = {"parameters":x.tolist(),"query_velocity_mps":velocity.tolist(),
                "max_scaled_numerical_observation_residual":maximum,"numerical_observation_screen_pass":maximum <= 1.}
            attempts.append(entry);seen[key] = residual,velocity
            if maximum <= 1. and (best is None or sign*velocity[0] < sign*best["query_velocity_mps"][0]):best = entry
            return residual,velocity
        y0 = np.array(candidate["parameters"])/scale;evaluate(y0)
        h.need(best is not None,"seed no longer passes numerical observation screen")
        try:
            result = minimize(lambda y:sign*evaluate(y)[1][0],y0,method="SLSQP",bounds=list(zip(lower,upper)),
                constraints=[{"type":"ineq","fun":lambda y:np.r_[1.-evaluate(y)[0],1.+evaluate(y)[0]]}],
                options={"maxiter":24,"ftol":1e-9})
            status = {"solver_success":bool(result.success),"message":str(result.message),"budget_exhausted":False}
        except Budget:status = {"solver_success":False,"message":"bounded unique-evaluation budget reached","budget_exhausted":True}
        parameters = best["parameters"];new = copy.deepcopy(candidate)
        new.update(parameters=parameters,knots=model.knots(parameters),source_and_input_sha256=guards,
                   construction_search={"objective":"minimum_X" if sign == 1 else "maximum_X","scope":"restricted_family_not_all_explanations",
                                        "unique_evaluation_budget":args.call_budget_per_sign,"local_search_failure_is_exclusion":False})
        name = "minimum-X" if sign == 1 else "maximum-X";path = args.output_dir/(name+".candidate.json")
        path.write_text(json.dumps(new,allow_nan=False)+"\n")
        results.append({"sign":sign,**status,"attempts":attempts,"unique_evaluations":len(attempts),"best":best,
                        "candidate_path":str(path.resolve()),"candidate_sha256":h.sha(path)})
    for name,digest in guards.items():h.need(h.sha(name) == digest,"source/input changed during search")
    separation = [abs(results[1]["best"]["query_velocity_mps"][a]-results[0]["best"]["query_velocity_mps"][a]) for a in range(2)]
    report = {"schema_version":1,"kind":"restricted_continuous_history_pair_search_not_feasibility_or_qualification",
        "sequence":candidate["sequence"],"attitude_error_factor":candidate["attitude_error_factor"],"results":results,
        "numerical_query_pair_component_separation_mps":separation,"elapsed_s":time.perf_counter()-started,
        "all_time_or_quadrature_certificate":False,"no_pair_found_is_uniqueness":False,
        "candidate_family_replaces_all_explanations":False,"source_and_input_sha256":guards,
        "truth_trajectory_read":False,"control_admission":False,"physical_operations":False}
    (args.output_dir/"report.json").write_text(json.dumps(report,allow_nan=False)+"\n")
    return {k:v for k,v in report.items() if k not in ("results","source_and_input_sha256")}


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
