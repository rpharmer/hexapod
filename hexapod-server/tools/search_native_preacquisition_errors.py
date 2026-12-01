#!/usr/bin/env python3
"""Bounded endpoint-focused error-function search, never an estimator input.

Original point and hypothetical integral observations remain distinct. The
force perturbation has zero integral in every original sensor-axis 5ms cell,
but may vary continuously and have nonzero errors at point acquisitions.
Calibration/bias are nominal in this family; alternatives stay in the model.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time

import search_native_angular_translation as base
from support import native_preacquisition_contract as contract

ROOT = base.ROOT
sha = lambda data: hashlib.sha256(data).hexdigest()


class Worker(base.Worker):
    def request(self, value):
        self.process.stdin.write(json.dumps(value, allow_nan=False)+"\n"); self.process.stdin.flush()
        line = self.process.stdout.readline()
        if not line: raise ValueError("preacquisition worker stopped: "+self.process.stderr.read())
        result = base.ac.load(line)
        if value["kind"] == "configure":
            base.ac.need(result["compiled_source_sha256"] == sha((ROOT/"hexapod-server/tools/probe_native_preacquisition_errors.cpp").read_bytes())
                and result["compiled_forward_sha256"] == sha((ROOT/"hexapod-server/tools/support/native_gait_forward.hpp").read_bytes()),
                "stale preacquisition worker source binding")
        return result


def no_new_tail(x):
    x = list(x); x[8] = x[7]+.002*x[21]; x[9] = x[21]; x[10] = x[11] = 0.
    return x


def feasible(result):
    branches = result.get("branches", [])
    return (len(branches) == 2 and [row.get("sign") for row in branches] == [-1, 1]
            and all(row.get("numerical_screen_pass") is True for row in branches))


def flow_residual_vector(result):
    branches = result["branches"]
    base.ac.need([row["sign"] for row in branches] == [-1,1], "coupled fit requires both signs")
    stamps, values = None, []
    for branch in branches:
        rows = branch["signed_original_flow_residuals"]
        identities = [(row["sequence"],row["acquired_us"]) for row in rows]
        base.ac.need(len(rows) == 2 and (stamps is None or identities == stamps), "coupled fit changed original exposure identities")
        base.ac.need(identities[0][0] < identities[1][0] and identities[0][1] < identities[1][1],
                     "duplicate/reversed coupled exposure identity")
        stamps = identities
        for row in rows:
            base.ac.need(len(row["residual_rad"]) == 2 and all(math.isfinite(v) for v in row["residual_rad"]),
                         "nonfinite coupled fit residual")
            values.extend(row["residual_rad"])
    return values


def least_squares(columns, target):
    """Small scaled normal-equation proposal, not a feasibility certificate.

    Singular/unstable proposals are simply not made. No physical hypothesis
    or old observation is removed, and only the full worker can accept one.
    """
    size = len(columns)
    scales = [math.sqrt(sum(v*v for v in column)) for column in columns]
    if not all(math.isfinite(v) and v > 0 for v in scales): return None
    normalized = [[v/s for v in column] for column,s in zip(columns,scales)]
    matrix = [[sum(a*b for a,b in zip(left,right)) for right in normalized]+
              [sum(a*b for a,b in zip(left,target))] for left in normalized]
    for k in range(size):
        pivot = max(range(k,size),key=lambda j:abs(matrix[j][k]))
        if not math.isfinite(matrix[pivot][k]) or matrix[pivot][k] == 0: return None
        matrix[k],matrix[pivot] = matrix[pivot],matrix[k]
        divisor = matrix[k][k]; matrix[k] = [v/divisor for v in matrix[k]]
        for j in range(size):
            if j != k:
                value = matrix[j][k]
                matrix[j] = [a-value*b for a,b in zip(matrix[j],matrix[k])]
    result = [matrix[k][-1]/scales[k] for k in range(size)]
    return result if all(math.isfinite(v) for v in result) else None


def search(worker, config, budget, axis, coupled=False, seed_parameters=None):
    worker.request(config)
    trials, best, parameters = [], None, [0.]*contract.COUNT
    def evaluate(x, origin):
        nonlocal best, parameters
        if len(trials) >= budget: return
        x = no_new_tail(x)
        try: contract.parameter_domain(x)
        except ValueError:
            entry = {"parameters": x, "origin": origin, "domain_refused": True,
                     "domain_refusal_is_model_exclusion": False}
            trials.append(entry); return entry
        result = worker.request({"kind": "evaluate", "parameters": x})
        score = result["latest_acquisition_pair_component_separation_mps"][axis]
        entry = {"parameters": x, "origin": origin, "score_mps": score, "result": result}
        trials.append(entry)
        if feasible(result) and (best is None or score > best["score_mps"]): best, parameters = entry, x
        return entry
    evaluate(parameters, "unchanged-reference")
    base.ac.need(best is not None, "unchanged source fails numerical screen")
    if seed_parameters is not None: evaluate(seed_parameters, "guarded-coordinate-seed")
    # Predeclared coherent seeds; no source truth chooses a per-query error.
    for amplitude in (-2., -.5, .5, 2.):
        for pattern in ("constant", "alternating"):
            x = [0.]*contract.COUNT
            for k in range(8): x[22+axis*8+k] = amplitude*((-1)**k if pattern == "alternating" else 1)
            evaluate(x, "zero-integral-force-"+pattern)
    for amplitude in (-.0008, .0008):
        x = [0.]*contract.COUNT
        for k in range(8): x[14+k] = amplitude*math.cos(math.pi*(k+1)/8)
        evaluate(x, "nonzero-acquisition-rate")
    for amplitude in (-.004, .004):
        x = [0.]*contract.COUNT
        for k in range(8): x[38+axis*8+k] = amplitude
        evaluate(x, "zero-integral-nonzero-point-force")
    for amplitude in (-.00025, .00025):
        x = [0.]*contract.COUNT
        for k in range(8): x[k] = amplitude*math.sin(math.pi*(k+1)/8)
        evaluate(x, "angular-shape")
    # Only the selected physical horizontal force direction is searched in
    # this bounded screen; the unsearched direction is NOT excluded.
    indices = [*range(8), *range(14, 22), *range(22+axis*8, 30+axis*8),
               *range(38+axis*8, 46+axis*8), 12, 13]
    steps = [.000125]*8+[.00025]*8+[.5]*8+[.002]*8+[1e-5, 1e-5]
    coupled_trials = []
    def fit_force(entry):
        if entry is None or entry.get("domain_refused",False): return
        groups = [list(range(22+8*a+4*exposure,26+8*a+4*exposure)) for a in range(2) for exposure in range(2)]
        current = entry["parameters"]; residual = flow_residual_vector(entry["result"])
        columns = []
        for group in groups:
            if len(trials) >= budget: return
            step = .1 if max(current[k] for k in group) <= 19.9 else -.1
            x = list(current)
            for k in group: x[k] += step
            datum = evaluate(x,"coupled-flow-jacobian")
            if datum is None or datum.get("domain_refused",False): return
            shifted = flow_residual_vector(datum["result"])
            columns.append([(a-b)/step for a,b in zip(shifted,residual)])
        delta = least_squares(columns,[-v for v in residual])
        if delta is None:
            coupled_trials.append({"status":"singular_proposal_no_model_exclusion"}); return
        fraction = 1.
        for group,value in zip(groups,delta):
            for k in group:
                if value > 0: fraction = min(fraction,(20-current[k])/value)
                elif value < 0: fraction = min(fraction,(-20-current[k])/value)
        x = list(current)
        for group,value in zip(groups,delta):
            for k in group: x[k] = min(20.,max(-20.,current[k]+fraction*value))
        datum = evaluate(x,"coupled-flow-correction")
        coupled_trials.append({"status":"proposal_checked_by_full_worker" if datum else "budget_exhausted",
                               "domain_step_fraction":fraction,"least_squares_is_acceptance":False})
    while len(trials) < budget:
        improved = False
        for k, step in zip(indices, steps):
            current = list(parameters)
            for sign in (-1, 1):
                x = list(current); x[k] += sign*step; previous = best
                datum = evaluate(x, "coordinate-"+str(k))
                if coupled: fit_force(datum)
                improved |= best is not previous
                if len(trials) >= budget: break
            if len(trials) >= budget: break
        if not improved: steps = [step/2 for step in steps]
    worker.request(dict(config, step_us=50))
    fine = worker.request({"kind": "evaluate", "parameters": parameters})
    ablations = []
    for family, groups in (("without_extra_gyro_rates", [range(14,22)]),
                            ("without_force_perturbations", [range(22,54)])):
        x = list(parameters)
        for group in groups:
            for k in group: x[k] = 0.
        x = no_new_tail(x)
        ablations.append({"family": family, "parameters": x,
            "result": worker.request({"kind": "evaluate", "parameters": x}),
            "fixed_candidate_ablation_not_a_separate_search": True})
    return {"attempts": trials, "best_numerical": best, "finer_replay_50us": fine,
            "fixed_candidate_ablations_50us": ablations, "configuration": config, "axis": axis,
            "proposal_method":"coupled_signed_flow_fit" if coupled else "coordinate",
            "coupled_proposals":coupled_trials,
            "all_search_evaluations_including_jacobians_counted_in_budget":True,
            "additional_fine_and_ablation_evaluations":3,
            "total_candidate_evaluations":len(trials)+3}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in (*contract.NAMES, "manifest", "worker", "output-dir"): parser.add_argument("--"+name, required=True, type=Path)
    parser.add_argument("--sequence", required=True, type=int)
    parser.add_argument("--axis", required=True, type=int, choices=(0,1))
    parser.add_argument("--budget", type=int, default=192)
    parser.add_argument("--coupled-flow-proposals", action="store_true")
    parser.add_argument("--seed-report", type=Path)
    parser.add_argument("--seed-report-sha256")
    args = parser.parse_args()
    base.ac.need(64 <= args.budget <= 512 and not args.output_dir.exists(), "bounded budget and new output directory required")
    paths = {name: getattr(args, name) for name in contract.NAMES}
    manifest_bytes = args.manifest.read_bytes(); manifest = base.ac.load(manifest_bytes)
    base.ac.need(all(manifest.get(str(path.resolve())) == sha(path.read_bytes()) for path in paths.values()), "input checksum mismatch")
    config = contract.original.expected_configuration(paths, args.sequence, args.axis)
    seed = None
    if args.seed_report:
        base.ac.need(args.coupled_flow_proposals and sha(args.seed_report.read_bytes()) == args.seed_report_sha256,
                     "unguarded/unsupported seed")
        old = base.ac.load(args.seed_report.read_bytes()); contract.validate_report(old)
        base.ac.need(old["configuration"] == config and old["axis"] == args.axis and old["sequence"] == args.sequence,
                     "crossed seed context")
        seed = old["best_numerical"]["parameters"]
    sources = [Path(__file__), Path(base.__file__), Path(base.ac.__file__), Path(contract.__file__),
               Path(contract.original.__file__), ROOT/"hexapod-server/tools/probe_native_preacquisition_errors.cpp",
               ROOT/"hexapod-server/tools/support/native_gait_forward.hpp", args.worker, args.manifest]
    if args.seed_report: sources.append(args.seed_report)
    guards = {str(path.resolve()): sha(path.read_bytes()) for path in [*sources, *paths.values()]}
    worker = Worker(args.worker, paths["trace"], paths["packets"]); started = time.perf_counter()
    try: result = search(worker, config, args.budget, args.axis, args.coupled_flow_proposals, seed)
    finally: worker.close()
    base.ac.need(all(sha(Path(path).read_bytes()) == digest for path, digest in guards.items()), "search input/source changed")
    result.update(schema_version=1, kind=contract.KIND, sequence=args.sequence, budget=args.budget,
        elapsed_s=time.perf_counter()-started, input_paths={name: str(path.resolve()) for name,path in paths.items()},
        source_and_input_sha256=guards, original_history_downsampled=False,
        original_error_or_motion_bounds_changed=False, candidate_family_replaces_all_explanations=False,
        calibration_and_bias_nominal_only_in_family=True, objective="latest_acquisition_horizontal_velocity_separation",
        reference_before_patch_changes="constant horizontal velocity shift only; all original arrived flow constraints remain",
        physical_robot_feasibility="unresolved", all_time_or_quadrature_certificate=False,
        native_profile_admitted=False, control_admission=False, physical_operations=False)
    contract.validate_report(result)
    args.output_dir.mkdir()
    with (args.output_dir/"report.json").open("x") as output: output.write(json.dumps(result, allow_nan=False)+"\n")
    return {"report": str(args.output_dir/"report.json"), "attempts": len(result["attempts"]),
            "best_endpoint_separation_mps": result["best_numerical"]["score_mps"],
            "fine_numerical_screen_pass": feasible(result["finer_replay_50us"]),
            "certified": False, "control_admission": False}


if __name__ == "__main__": print(json.dumps(main(), allow_nan=False))
