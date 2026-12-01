"""Same public causal inputs: current filter versus frozen exposure projection.

DEVELOPMENT ONLY. Exposure-fit covariance is not a current-state interval and is
not admitted by this diagnostic. References stay on the scoring side.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess

from audit_practical_probabilistic_contract import CONTRACT, read_json
from check_practical_probabilistic_trial import causal_messages, finite_vector, load_bundle
from run_practical_probabilistic_development import candidate_json, run, write

ROOT = Path(__file__).resolve().parents[2]


def errors(values):
    return {"count": len(values), "rmse": math.sqrt(sum(v*v for v in values)/len(values)) if values else None,
            "p95": sorted(values)[math.ceil(.95*len(values))-1] if values else None}


def compare(bundle_dir, candidate, projector, output_dir, timeout=120):
    inputs, refs, _, manifest = load_bundle(bundle_dir, read_json(ROOT/CONTRACT))
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=False)
    candidate_score = run(bundle_dir, candidate, out/"current", timeout)
    payload = "".join(json.dumps(m, allow_nan=False)+"\n" for m in causal_messages(inputs))
    projector = Path(projector).resolve()
    try:
        child = subprocess.run([str(projector)], input=payload, text=True, capture_output=True, timeout=timeout)
    except subprocess.TimeoutExpired as error:
        def text(x):
            return x.decode(errors="replace") if isinstance(x, bytes) else (x or "")
        (out/"exposure.jsonl").write_text(text(error.stdout))
        (out/"exposure.stderr").write_text(text(error.stderr))
        write(out/"comparison.json", {"incomplete": True, "reason": "projector_timeout", "control_authority": False})
        raise
    (out/"exposure.jsonl").write_text(child.stdout)
    (out/"exposure.stderr").write_text(child.stderr)
    write(out/"exposure-run.json", {"returncode": child.returncode, "projector_sha256": hashlib.sha256(projector.read_bytes()).hexdigest(),
                                     "input_sha256": manifest["artifact_sha256"]["inputs.json"], "control_authority": False})
    if child.returncode:
        raise ValueError("exposure projector rejected replay; logs retained")
    rows = [candidate_json(line) for line in child.stdout.splitlines()]
    if len(rows) != len(refs):
        raise ValueError("exposure comparison incomplete query schedule")
    by_time = {r["query_us"]: r for r in refs}
    flow_truth = {r["end_us"]: r["exposure_mean_velocity_xy_mps"] for r in manifest["private_flow_diagnostics"]}
    native_h, native_v, wrong_h, wrong_v, lag_v = [], [], [], [], []
    unique, invalid, missing, post, retained = set(), 0, 0, 0, 0
    for ref, row in zip(refs, rows):
        if set(row) != {"trial", "epoch", "query_us", "observation", "diagnostics"} or (row["trial"], row["epoch"], row["query_us"]) != (ref["trial"], ref["epoch"], ref["query_us"]):
            raise ValueError("exposure output schema/identity")
        if row["diagnostics"]["control_authority"] is not False or row["diagnostics"]["software_qualified"] is not False:
            raise ValueError("reference claims qualification/authority")
        retained = max(retained, row["diagnostics"]["retained"])
        if ref["query_us"]-manifest["start_us"] < 2000000:
            continue
        post += 1
        obs = row["observation"]
        if obs is None:
            missing += 1
            continue
        if obs["kind"] != "constant_world_velocity_exposure_fit" or obs["end_us"]-obs["start_us"] != 20000 or obs["time_us"] != obs["end_us"]-10000 or obs["end_us"] > ref["query_us"]:
            raise ValueError("exposure silently relabelled as current")
        if type(obs["valid"]) is not bool:
            raise ValueError("invalid projection status")
        if not obs["valid"]:
            invalid += 1
            continue
        mean = obs["mean_h_vx_vy"]
        finite_vector(mean, 3)
        covariance = obs["covariance_h_vx_vy"]
        if type(covariance) is not list or len(covariance) != 3:
            raise ValueError("projection covariance shape")
        for values in covariance:
            finite_vector(values, 3)
        # Full SPD check without ridge or tolerance-based repair.
        lower = [[0.]*3 for _ in range(3)]
        for i in range(3):
            for j in range(i+1):
                if covariance[i][j] != covariance[j][i]:
                    raise ValueError("projection covariance asymmetry")
                value = covariance[i][j]-sum(lower[i][k]*lower[j][k] for k in range(j))
                if i == j:
                    if value <= 0:
                        raise ValueError("projection covariance nonpositive")
                    lower[i][j] = math.sqrt(value)
                else:
                    lower[i][j] = value/lower[j][j]
        # Counterfactual error ONLY: deliberately wrong-time comparison makes
        # the lag visible, never counts this projector as a current estimate.
        wrong_h.append(abs(mean[0]-ref["height_m"]))
        wrong_v.append(math.hypot(*[mean[i+1]-ref["velocity_xy_mps"][i] for i in range(2)]))
        truth_v = flow_truth[obs["end_us"]]
        lag_v.append(math.hypot(*[truth_v[i]-ref["velocity_xy_mps"][i] for i in range(2)]))
        if obs["sequence"] not in unique:
            unique.add(obs["sequence"])
            # Independent scorer-side five-knot trapezoid for height mean.
            # This development approximation is NOT exact exposure truth or a
            # new generator admission claim. Velocity uses analytic integrals.
            heights = [by_time[t]["height_m"] for t in range(obs["start_us"], obs["end_us"]+1, 5000)]
            truth_h = (heights[0]+2*sum(heights[1:-1])+heights[-1])/8
            native_h.append(abs(mean[0]-truth_h))
            native_v.append(math.hypot(*[mean[i+1]-truth_v[i] for i in range(2)]))
    sources = [Path(__file__), ROOT/"hexapod-server/tools/replay_practical_probabilistic_exposure.cpp",
               ROOT/"hexapod-server/include/observation/practical_v1/practical_joint_geometry.hpp",
               ROOT/"hexapod-server/include/observation/practical_v1/relative_navigation_covariance.hpp",
               ROOT/"hexapod-server/tools/support/practical_probabilistic_json.hpp"]
    result = {"scope": "same_input_development_comparison_not_qualification", "trial": inputs["trial"],
              "input_sha256": manifest["artifact_sha256"]["inputs.json"],
              "source_sha256": {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
              "current_prediction": candidate_score["groups"],
              "exposure_projector": {"native_exposure_height_error_m": errors(native_h), "native_exposure_fit_velocity_error_mps": errors(native_v),
                                     "post_startup_queries": post, "missing_queries": missing, "invalid_queries": invalid, "retained_peak": retained,
                                     "unique_exposures": len(unique), "temporal_covariance_qualified": False,
                                     "meaning": "constant-world-planar-velocity fit, not exactly a mean for varying depth/attitude/velocity",
                                     "height_truth": "five-knot trapezoid development approximation", "vertical_velocity_prior_sd_mps": .05,
                                     "held_range_age_compensated": False,
                                     "covariance_note": "frozen local projector with common errors and Cauchy segment bound; not calibrated temporal coverage"},
              "wrong_time_diagnostic_only": {"projector_height_at_query_error_m": errors(wrong_h), "projector_velocity_at_query_error_mps": errors(wrong_v),
                                             "true_exposure_mean_vs_query_velocity_mps": errors(lag_v), "counts_as_current_estimate": False},
              "software_qualified": False, "hardware_qualified": False, "control_authority": False}
    write(out/"comparison.json", result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle-dir", type=Path, required=True)
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--projector", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--timeout", type=int, default=120)
    args = parser.parse_args()
    try:
        print(json.dumps(compare(args.bundle_dir, args.candidate, args.projector, args.output_dir, args.timeout), indent=2))
    except (ValueError, OSError, KeyError, subprocess.TimeoutExpired) as error:
        parser.exit(2, f"comparison failed: {error}\n")


if __name__ == "__main__":
    main()
