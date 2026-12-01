"""Fixed motion-envelope DEVELOPMENT screen; not independent qualification."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from audit_practical_probabilistic_contract import CONTRACT, read_json
from generate_practical_probabilistic_trial import make_trial, write_trial
from run_practical_probabilistic_development import run, write

CASES = (("height_low", "moving_start"), ("height_high", "strafe_left"),
         ("tilt_turn", "turn_in_place"), ("tilt_turn", "changing_velocity"),
         ("rapid_changes", "changing_velocity"))


def run_envelope(candidate, output_dir, master_seed=20261113):
    if type(master_seed) is not int or not 0 <= master_seed < 2**63:
        raise ValueError("nonnegative 63-bit master seed required")
    root = Path(__file__).resolve().parents[2]
    contract = read_json(root/CONTRACT)
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=False)
    results = []
    for regime in contract["regimes"]:
        for variant, scenario in CASES:
            domain = f"envelope-development-v1/{master_seed}/{regime}/{variant}/{scenario}"
            seed = int.from_bytes(hashlib.sha256(domain.encode()).digest()[:8], "big") & ((1 << 63)-1)
            name = variant+"-"+scenario+"-"+regime
            write_trial(out/(name+"-inputs"), make_trial(scenario, regime, seed, variant=variant))
            score = run(out/(name+"-inputs"), candidate, out/(name+"-replay"))
            group, aux, diagnostics = score["groups"][0], score["development_auxiliary_accuracy"], score["replay_diagnostics"]
            h, v, targets = group["height"], group["velocity"], contract["targets"]
            failed_windows = aux["missing_displacement_windows"]+sum(not w["meets_error_target"] for w in aux["displacement_windows"])
            checks = {
                "height_accuracy": h["rmse"] is not None and h["rmse"] <= targets["height_rmse_m"] and h["p95_nearest_rank"] <= targets["height_abs_error_p95_m"],
                "velocity_accuracy": v["rmse"] is not None and v["rmse"] <= targets["planar_vector_rmse_mps"] and v["p95_nearest_rank"] <= targets["planar_error_norm_p95_mps"],
                "tilt_accuracy": aux["tilt_error_p95_deg"] is not None and aux["tilt_error_p95_deg"] <= targets["tilt_error_p95_deg"],
                "height_velocity_availability": min(h["availability"], v["availability"]) >= targets["minimum_nominal_availability"],
                "displacement_accuracy": failed_windows == 0,
                "no_integrity_failure": diagnostics["rejected_events"] == 0 and group["invalid_valid_publications"] == 0,
            }
            row = {"motion_variant": variant, "scenario": scenario, "regime": regime, "seed": seed,
                   "height_rmse_m": h["rmse"], "velocity_rmse_mps": v["rmse"], "tilt_p95_deg": aux["tilt_error_p95_deg"],
                   "height_availability": h["availability"], "velocity_availability": v["availability"],
                   "selected_coverage": {"height": h["coverage_successes"], "velocity": v["coverage_successes"], "tilt": aux["tilt_coverage_successes"]},
                   "displacement_windows_failed": failed_windows, "checks": checks, "checks_pass": all(checks.values()),
                   "compute_batch_p99_us": diagnostics["events_and_query_compute_p99_us"],
                   "control_authority": False}
            results.append(row)
            write(out/f"progress-{len(results):02d}.json", row)
            print(json.dumps(row), flush=True)
    if len({r["seed"] for r in results}) != len(results):
        raise ValueError("independent development seed collision")
    report = {"scope": "fixed_envelope_development_not_qualification", "master_seed": master_seed,
              "cases": results, "checks_pass": all(r["checks_pass"] for r in results),
              "source_sha256": {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in
                                (Path(__file__), Path(__file__).with_name("generate_practical_probabilistic_trial.py"))},
              "coverage_qualified": False, "software_qualified": False, "hardware_qualified": False, "control_authority": False}
    write(out/"envelope.json", report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=20261113)
    args = parser.parse_args()
    try:
        result = run_envelope(args.candidate, args.output_dir, args.seed)
        return 0 if result["checks_pass"] else 1
    except (ValueError, OSError) as error:
        parser.exit(2, f"envelope screen incomplete: {error}\n")


if __name__ == "__main__":
    raise SystemExit(main())
