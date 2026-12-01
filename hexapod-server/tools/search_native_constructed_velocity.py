#!/usr/bin/env python3
"""Bounded axis-selectable continuous-history proposals, never qualification.

This extends the frozen X-only proposal tool without editing its bound source.
All eight original flow observations and original sonar observations remain.
The numerical search is a RESTRICTED nominal-calibration family, not an outer
bound or replacement for other explanations. Independent all-time validation
is mandatory. Failure to fit a history cannot exclude any explanation.
"""
import argparse
import copy
import json
import math
from pathlib import Path
import time

from support import native_constructed_history as h


def better(entry, best, axis, sign):
    h.need(axis in (0, 1) and sign in (-1, 1), "invalid velocity objective")
    return (entry["max_scaled_numerical_observation_residual"] <= 1 and
            (best is None or sign*entry["query_velocity_mps"][axis] < sign*best["query_velocity_mps"][axis]))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--candidate", required=True, type=Path);p.add_argument("--candidate-sha256", required=True)
    p.add_argument("--axis", choices=("x", "y"), required=True)
    p.add_argument("--output-dir", required=True, type=Path)
    p.add_argument("--call-budget-per-sign", type=int, default=256)
    p.add_argument("--proposal-residual-margin", type=float, default=.9)
    args = p.parse_args();axis = 0 if args.axis == "x" else 1
    h.need(h.sha(args.candidate) == args.candidate_sha256 and not args.output_dir.exists() and
           64 <= args.call_budget_per_sign <= 384 and 0 < args.proposal_residual_margin <= 1,
           "guarded candidate, bounded proposal budget/margin and new output directory required")
    candidate = h.load(args.candidate)
    h.need(candidate["kind"] == "sensor_constructed_retained_history_not_validated_or_qualified" and
           candidate["truth_trajectory_read"] is False and candidate["control_admission"] is False and
           len(candidate["parameters"]) == 31, "wrong restricted construction family")
    guards = {**candidate["source_and_input_sha256"], str(args.candidate.resolve()): args.candidate_sha256,
              str(Path(__file__).resolve()): h.sha(__file__)}
    def validate():
        for name, digest in guards.items():h.need(h.sha(name) == digest, "source/input changed")
    validate();context = h.context(*(candidate["input_paths"][n] for n in
        ("bundle", "graph", "packets", "force_report", "parent", "policy")))
    import numpy as np
    from scipy.optimize import minimize
    scale = np.array([.1]*4+[context["attitude_family_radius_rad"]]*27)
    cap = context["attitude_family_radius_rad"]/math.sqrt(3.)
    while 3*h.F(cap)**2 > h.F(context["attitude_family_radius_rad"])**2:cap = math.nextafter(cap, 0.)
    lower = np.array([.08, -.8, -.8, -.5]+[-cap]*27)/scale
    upper = np.array([.3, .8, .8, .5]+[cap]*27)/scale
    results = [];started = time.perf_counter();args.output_dir.mkdir()
    class Budget(Exception):pass
    for sign in (1, -1):
        model = h.Model(context);cache = {};attempts = [];best = None
        def evaluate(y):
            nonlocal best
            key = tuple(map(float, y))
            if key in cache:return cache[key]
            if len(attempts) >= args.call_budget_per_sign:raise Budget()
            x = np.asarray(y)*scale;residual = model.residual(x);velocity = model.predictions(x)[2]
            entry = {"parameters": x.tolist(), "query_velocity_mps": velocity.tolist(),
                "max_scaled_numerical_observation_residual": float(np.max(np.abs(residual)))}
            attempts.append(entry);cache[key] = residual, velocity
            if better(entry, best, axis, sign):best = entry
            return residual, velocity
        y0 = np.asarray(candidate["parameters"])/scale;evaluate(y0)
        h.need(best is not None, "seed does not pass unchanged numeric observation screen")
        try:
            fit = minimize(lambda y: sign*evaluate(y)[1][axis], y0, method="SLSQP",
                bounds=list(zip(lower, upper)), constraints=[{"type": "ineq", "fun": lambda y:
                    np.r_[args.proposal_residual_margin-evaluate(y)[0], args.proposal_residual_margin+evaluate(y)[0]]}],
                options={"maxiter": 24, "ftol": 1e-9})
            status = {"solver_success": bool(fit.success), "message": str(fit.message), "budget_exhausted": False}
        except Budget:status = {"solver_success": False, "message": "bounded evaluation budget reached", "budget_exhausted": True}
        parameters = best["parameters"];new = copy.deepcopy(candidate)
        objective = ("minimum-" if sign == 1 else "maximum-")+args.axis.upper()
        new.update(parameters=parameters, knots=model.knots(parameters), source_and_input_sha256=guards,
            construction_search={"objective": objective, "scope": "restricted_family_not_all_explanations",
                "unique_evaluation_budget": args.call_budget_per_sign,
                "proposal_residual_margin_not_model_error_change": args.proposal_residual_margin,
                "local_search_failure_is_exclusion": False})
        path = args.output_dir/(objective+".candidate.json")
        path.write_text(json.dumps(new, allow_nan=False)+"\n")
        results.append({"sign": sign, **status, "unique_evaluations": len(attempts), "best": best,
            "attempts": attempts, "candidate_path": str(path.resolve()), "candidate_sha256": h.sha(path)})
    validate();report = {"schema_version": 1, "kind": "restricted_axis_velocity_history_proposals_not_feasibility_or_qualification",
        "sequence": candidate["sequence"], "attitude_error_factor": candidate["attitude_error_factor"],
        "axis": args.axis, "results": results, "elapsed_s": time.perf_counter()-started,
        "numerical_component_separation_mps": abs(results[1]["best"]["query_velocity_mps"][axis]-results[0]["best"]["query_velocity_mps"][axis]),
        "source_and_input_sha256": guards, "proposal_margin_changes_full_model": False,
        "all_time_or_quadrature_certificate": False, "no_pair_found_is_uniqueness": False,
        "candidate_family_replaces_all_explanations": False, "truth_trajectory_read": False,
        "control_admission": False, "physical_operations": False}
    (args.output_dir/"report.json").write_text(json.dumps(report, allow_nan=False)+"\n")
    print(json.dumps({k: v for k, v in report.items() if k not in ("results", "source_and_input_sha256")}))


if __name__ == "__main__":main()
