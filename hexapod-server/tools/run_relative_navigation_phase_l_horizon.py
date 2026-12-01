#!/usr/bin/env python3
"""Phase L long-horizon cohort runner — freeze report BEFORE pass/fail scoring.

Produces a NEW report artifact for hybrid-C offline shortlist + approximate
fixed-lag probes. Does not raise the 300000 capacity budget. Does not claim
Phase-L pass/fail (scoring is a separate pinned-digest harness).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
import subprocess
import time
from pathlib import Path

HISTORIES = (
    ("h0-drift", "drift"),
    ("h1-drift", "drift"),
    ("h2-missing", "missing"),
    ("h3-missing", "missing"),
)
# Predeclared shortlist (Phase R exit). sobol2048 intentionally excluded.
OFFLINE_RULES = ("sobol128", "sobol512")
FRAMES = (8, 16)
CAPACITY_BUDGET = 300000


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_exclusive(path: Path, value) -> None:
    with path.open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def versus_from_shape(result: dict) -> dict | None:
    if not result.get("computed") or result.get("mean") is None:
        return None
    mean = result["mean"]
    ref_mean = result.get("reference_mean")
    ref_cov = result.get("reference_covariance")
    if not ref_mean or not ref_cov:
        return None
    axes = []
    max_sd = 0.0
    for i in range(15):
        delta = mean[i] - ref_mean[i]
        var = ref_cov[i][i]
        sd = abs(delta) / math.sqrt(var) if var > 0 else (0.0 if delta == 0 else float("inf"))
        if math.isfinite(sd):
            max_sd = max(max_sd, sd)
        axes.append(sd if math.isfinite(sd) else None)
    return {
        "axes": axes,
        "maximum_abs_mean_over_reference_SD": max_sd,
        "maximum_abs_covariance_over_SD_product": None,
    }


def classify_shape(result: dict, frame: int, rule: str) -> str:
    if result.get("case") != "bounded_original_innovation_shape_candidate":
        return "invalid_output"
    if result.get("steps") != frame or result.get("rule") != rule:
        return "invalid_output"
    if result.get("status") == "capacity_refused":
        justified = result.get("raw_count", 0) > 8 or result.get(
            "planned_conditional_output_states", 0
        ) > CAPACITY_BUDGET
        return "capacity_refused" if result.get("computed") is False and justified else "invalid_output"
    if not result.get("computed"):
        return "numerically_unresolved"
    return "completed"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference-dir", type=Path, required=True)
    parser.add_argument("--shape-binary", type=Path, required=True)
    parser.add_argument("--approximate-binary", type=Path, required=True)
    parser.add_argument("--grid", type=Path, required=True)
    parser.add_argument("--output-report", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    args = parser.parse_args()

    work = args.work_dir.resolve()
    work.mkdir(parents=True, exist_ok=False)
    report_path = args.output_report.resolve()
    if report_path.exists():
        raise FileExistsError(f"report already exists: {report_path}")

    shape_bin = work / "shape-binary"
    approx_bin = work / "approximate-binary"
    grid = work / "grid.json"
    shutil.copy2(args.shape_binary, shape_bin)
    shutil.copy2(args.approximate_binary, approx_bin)
    shutil.copy2(args.grid, grid)

    requests = []
    for hist, _profile in HISTORIES:
        for frame in FRAMES:
            src = args.reference_dir / f"{hist}-f{frame}.json"
            if not src.is_file():
                raise FileNotFoundError(src)
            local = work / f"{hist}-f{frame}.source.json"
            shutil.copy2(src, local)
            for rule in OFFLINE_RULES:
                requests.append(
                    {
                        "id": f"{hist}-f{frame}-{rule}",
                        "history": hist,
                        "frame": frame,
                        "rule": rule,
                        "track": "offline_shape_shortlist",
                        "source": str(local),
                    }
                )
            requests.append(
                {
                    "id": f"{hist}-f{frame}-approximate",
                    "history": hist,
                    "frame": frame,
                    "rule": "approximate_fixed_lag",
                    "track": "approximate_online_shortlist",
                    "source": str(local),
                }
            )

    # Freeze cohort plan before running (no gates applied here).
    manifest = {
        "schema_version": 1,
        "case": "phase_l_horizon_cohort_manifest",
        "date": "2026-10-19",
        "capacity_budget_locked": CAPACITY_BUDGET,
        "budget_raised": False,
        "offline_rules": list(OFFLINE_RULES),
        "frames": list(FRAMES),
        "histories": [h for h, _ in HISTORIES],
        "denominator": len(requests),
        "requests": [
            {k: v for k, v in r.items() if k != "source"} for r in requests
        ],
        "shape_binary_sha256": sha(shape_bin),
        "approximate_binary_sha256": sha(approx_bin),
        "grid_sha256": sha(grid),
        "confidence_qualified": False,
        "control_qualified": False,
        "phase_l_pass_fail_not_inferred_here": True,
    }
    write_exclusive(work / "manifest.json", manifest)

    outcomes = []
    for slot in requests:
        outcome = {
            "id": slot["id"],
            "history": slot["history"],
            "frame": slot["frame"],
            "rule": slot["rule"],
            "track": slot["track"],
            "status": "not_started",
        }
        start = time.monotonic()
        stdout_path = work / f"{slot['id']}.stdout"
        stderr_path = work / f"{slot['id']}.stderr"
        try:
            if slot["track"] == "offline_shape_shortlist":
                cmd = [
                    str(shape_bin),
                    "--source",
                    slot["source"],
                    "--rule",
                    slot["rule"],
                    "--grid",
                    str(grid),
                ]
            else:
                cmd = [str(approx_bin), "--source", slot["source"]]
            outcome["command"] = cmd
            with stdout_path.open("xb") as out, stderr_path.open("xb") as err:
                proc = subprocess.run(cmd, stdout=out, stderr=err, timeout=180, check=False)
            outcome["returncode"] = proc.returncode
            if proc.returncode != 0:
                outcome["status"] = "process_failed"
            else:
                result = json.loads(stdout_path.read_text())
                # Keep compact metrics only — full shape JSON is multi‑MB/slot.
                if slot["track"] == "offline_shape_shortlist":
                    status = classify_shape(result, slot["frame"], slot["rule"])
                    outcome["status"] = status
                    outcome["CDF_probes_valid"] = result.get("CDF_probes_valid", False)
                    outcome["raw_count"] = result.get("raw_count")
                    outcome["planned_conditional_output_states"] = result.get(
                        "planned_conditional_output_states"
                    )
                    outcome["maximum_CDF_difference"] = result.get(
                        "maximum_raw_CDF_difference"
                    )
                    outcome["integration_seconds"] = result.get("integration_seconds")
                    outcome["total_seconds"] = result.get("total_seconds")
                    versus = versus_from_shape(result)
                    outcome["versus_reference"] = versus
                    if versus is not None:
                        outcome["maximum_abs_mean_over_reference_SD"] = versus[
                            "maximum_abs_mean_over_reference_SD"
                        ]
                    outcome["evidence_oracle_available"] = False
                    outcome["log_evidence_difference_from_oracle"] = None
                    write_exclusive(
                        work / f"{slot['id']}.metrics.json",
                        {
                            "id": slot["id"],
                            "status": status,
                            "maximum_CDF_difference": outcome.get(
                                "maximum_CDF_difference"
                            ),
                            "versus_reference": versus,
                            "total_seconds": outcome.get("total_seconds"),
                        },
                    )
                else:
                    status = result.get("status", "invalid_output")
                    outcome["status"] = status if status in (
                        "completed",
                        "numerically_unresolved",
                        "authority_leak",
                    ) else "invalid_output"
                    outcome["method"] = result.get("method")
                    outcome["total_seconds"] = result.get("total_seconds")
                    versus = result.get("versus_reference")
                    outcome["versus_reference"] = versus
                    if isinstance(versus, dict):
                        outcome["maximum_abs_mean_over_reference_SD"] = versus.get(
                            "maximum_abs_mean_over_reference_SD"
                        )
                        outcome["maximum_CDF_difference"] = versus.get(
                            "maximum_truth_CDF_difference"
                        )
                    outcome["evidence_oracle_available"] = False
                    outcome["approximate_uncertified"] = result.get(
                        "approximate_uncertified", True
                    )
                    outcome["confidence_qualified"] = result.get(
                        "confidence_qualified", False
                    )
                    outcome["control_qualified"] = result.get("control_qualified", False)
                    write_exclusive(work / f"{slot['id']}.json", result)
                # Drop bulky stdout after metrics extraction.
                stdout_path.unlink(missing_ok=True)
        except subprocess.TimeoutExpired:
            outcome["status"] = "timeout"
        except (OSError, ValueError, KeyError, TypeError, json.JSONDecodeError) as error:
            outcome["status"] = "invalid_output"
            outcome["error"] = str(error)
        outcome["wall_seconds"] = time.monotonic() - start
        write_exclusive(work / f"{slot['id']}.outcome.json", outcome)
        outcomes.append(outcome)
        print(
            json.dumps(
                {
                    "id": outcome["id"],
                    "status": outcome["status"],
                    "mean_sd": outcome.get("maximum_abs_mean_over_reference_SD"),
                    "cdf": outcome.get("maximum_CDF_difference"),
                }
            ),
            flush=True,
        )

    report = {
        "schema_version": 1,
        "date": "2026-10-19",
        "case": "phase_l_horizon_hybrid_c_cohort",
        "manifest_sha256": sha(work / "manifest.json"),
        "capacity_budget_locked": CAPACITY_BUDGET,
        "budget_raised": False,
        "gates_retuned": False,
        "stage_2_3_4_digests_unchanged": True,
        "resampling_not_used_as_fusion": True,
        "confidence_qualified": False,
        "control_qualified": False,
        "production_fusion_unchanged": True,
        "phase_l_pass_fail_not_inferred_here": True,
        "denominator": len(outcomes),
        "completed": sum(1 for x in outcomes if x["status"] == "completed"),
        "capacity_refused": sum(1 for x in outcomes if x["status"] == "capacity_refused"),
        "numerically_unresolved": sum(
            1 for x in outcomes if x["status"] == "numerically_unresolved"
        ),
        "process_failed": sum(1 for x in outcomes if x["status"] == "process_failed"),
        "other_failures": sum(
            1
            for x in outcomes
            if x["status"]
            not in (
                "completed",
                "capacity_refused",
                "numerically_unresolved",
                "process_failed",
            )
        ),
        "shape_binary_sha256": manifest["shape_binary_sha256"],
        "approximate_binary_sha256": manifest["approximate_binary_sha256"],
        "grid_sha256": manifest["grid_sha256"],
        "requests": outcomes,
    }
    write_exclusive(report_path, report)
    write_exclusive(work / "report.sha256.json", {"path": str(report_path), "sha256": sha(report_path)})
    print(json.dumps({"report": str(report_path), "sha256": sha(report_path)}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
