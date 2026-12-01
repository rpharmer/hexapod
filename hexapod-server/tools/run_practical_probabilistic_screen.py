"""Small explicit development screen; not the 400-trajectory qualification."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from audit_practical_probabilistic_contract import CONTRACT, read_json, wilson_lower
from generate_practical_probabilistic_trial import make_trial, write_trial
from run_practical_probabilistic_development import run, write


def trial_seed(master, scenario, regime):
    if type(master) is not int or not 0 <= master < 2**63:
        raise ValueError("nonnegative 63-bit master seed required")
    return int.from_bytes(hashlib.sha256(f"independent-development-v1/{master}/{scenario}/{regime}".encode()).digest()[:8], "big") & ((1<<63)-1)


def screen(candidate, output, seeds, scenarios=None, regimes=None):
    contract = read_json(Path(__file__).resolve().parents[2]/CONTRACT)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    results = []
    if len(set(seeds)) != len(seeds):
        raise ValueError("duplicate master seed")
    if not seeds:
        raise ValueError("at least one master seed required")
    for regime in regimes or contract["regimes"]:
        for scenario in scenarios or contract["scenarios"]:
            for master in seeds:
                seed = trial_seed(master, scenario, regime)
                name = f"{scenario}-{regime}-{seed}"
                write_trial(output/(name+"-inputs"), make_trial(scenario, regime, seed))
                result = run(output/(name+"-inputs"), candidate, output/(name+"-replay"))
                group = result["groups"][0]
                h, v = group["height"], group["velocity"]
                aux, diagnostics = result["development_auxiliary_accuracy"], result["replay_diagnostics"]
                targets = contract["targets"]
                meets_accuracy = h["rmse"] is not None and v["rmse"] is not None and h["rmse"] <= targets["height_rmse_m"] and h["p95_nearest_rank"] <= targets["height_abs_error_p95_m"] and v["rmse"] <= targets["planar_vector_rmse_mps"] and v["p95_nearest_rank"] <= targets["planar_error_norm_p95_mps"]
                row = {"scenario": scenario, "regime": regime, "master_seed": master, "seed": seed,
                       "height_rmse_m": h["rmse"], "velocity_rmse_mps": v["rmse"],
                       "height_availability": h["availability"], "velocity_availability": v["availability"],
                       "height_coverage": h["coverage_successes"], "velocity_coverage": v["coverage_successes"],
                       "tilt_coverage": aux["tilt_coverage_successes"],
                       "tilt_error_p95_deg": aux["tilt_error_p95_deg"],
                       "displacement_windows_failed": sum(not w["meets_error_target"] for w in aux["displacement_windows"])+aux["missing_displacement_windows"],
                       "invalid_valid_publications": group["invalid_valid_publications"],
                       "rejected_events": diagnostics["rejected_events"],
                       "events_and_query_compute_p99_us": diagnostics["events_and_query_compute_p99_us"],
                       "retained_events_peak": diagnostics["retained_events_peak"],
                       "meets_height_velocity_accuracy_targets": bool(meets_accuracy),
                       "scope": "development_only_not_qualification"}
                results.append(row)
                write(output/f"progress-{len(results):04d}.json", {"completed": len(results), "last": row})
                print(json.dumps(row), flush=True)
    coverage = []
    if len({r["seed"] for r in results}) != len(results):
        raise ValueError("independent trial seed collision")
    for regime in sorted({r["regime"] for r in results}):
        subset = [r for r in results if r["regime"] == regime]
        coverage.append({"regime": regime, "independent_trials": len(subset),
                         "lower_bounds": {k: wilson_lower(sum(r[k] for r in subset), len(subset)) for k in ("height_coverage", "velocity_coverage", "tilt_coverage")}})
    report = {"scope": "development_screen_not_qualification", "results": results, "coverage": coverage,
              "software_qualified": False, "uncertainty_qualified": False, "control_authority": False}
    write(output/"screen.json", report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--seeds", type=int, nargs="+", required=True)
    parser.add_argument("--scenarios", nargs="+")
    parser.add_argument("--regimes", nargs="+")
    args = parser.parse_args()
    try:
        screen(args.candidate, args.output_dir, args.seeds, args.scenarios, args.regimes)
    except (ValueError, OSError) as error:
        parser.exit(2, f"development screen incomplete: {error}\n")


if __name__ == "__main__":
    main()
