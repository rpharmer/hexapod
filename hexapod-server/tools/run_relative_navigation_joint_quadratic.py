#!/usr/bin/env python3
"""Freeze and retain the 24-request corrected-quadratic development screen."""
import argparse
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import time


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, data):
    with path.open("x") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--good-seed", action="store_true")
    parser.add_argument("--physical-sum", action="store_true")
    parser.add_argument("--second-order", action="store_true")
    args = parser.parse_args()
    if args.physical_sum and args.second_order:
        parser.error("choose --physical-sum or --second-order")
    args.physical_sum = args.physical_sum or args.second_order
    if args.good_seed and args.physical_sum:
        parser.error("the initialization diagnostic and recursive filter are separate methods")
    repo = Path(__file__).resolve().parents[2]
    target = "test_relative_navigation_joint_quadratic_export"
    binary = repo / "hexapod-server/build-tests" / target
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    paths = {Path(__file__).resolve(), repo / "hexapod-server/CMakeLists.txt"}
    dependencies = repo / "hexapod-server/build-tests/CMakeFiles" / (target + ".dir")
    for dep in dependencies.rglob("*.o.d"):
        for token in shlex.split(dep.read_text().replace("\\\n", " "))[1:]:
            path = Path(token)
            if path.is_absolute() and path.is_file() and path.resolve().is_relative_to(repo):
                paths.add(path.resolve())
    sources = {str(p.relative_to(repo)): sha(p) for p in sorted(paths)}
    requests = []
    for history in range(4):
        profile = "drift" if history < 2 else "missing"
        for frames in (4, 8, 16):
            source = (args.source_dir / f"h{history}-{profile}-f{frames}.source.json").resolve()
            for repeat in range(2):
                requests.append(dict(key=f"h{history}-{profile}-f{frames}-r{repeat}", source=str(source), source_sha256=sha(source)))
    method = ("physical_separator_second_order_v1" if args.second_order else "physical_separator_gaussian_sum_v1") if args.physical_sum else ("full_joint_mixture_quadratic_good_seed_v1" if args.good_seed else "full_joint_mixture_quadratic_v1")
    manifest = dict(schema_version=1, date="2026-10-20", experiment=method,
                    before_scoring=True, requests=requests, request_count=24, new_truth_histories=0,
                    repetitions_are_timing_repetitions_not_new_samples=True, deterministic=True,
                    settings=dict(maximum_iterations=12, maximum_backtracks=16, maximum_direction_attempts=16,
                                  initialization="fixed_good_branch_MAP_then_full_mixture" if args.good_seed else "prior_zero",
                                  seed_solver_iterations=24 if args.good_seed else 0,
                                  gradient_tolerance=1e-5, mixture="original_local_good_fault_sum",
                                  output="complete_J_Hinv_Jtranspose", node_weights="prior_times_quadratic_integral",
                                  curvature="mixture_aware_Gauss_Newton", parallel_nodes=6),
                    gates=dict(mean_over_reference_SD=.25, truth_CDF=.05, deadline_seconds=.05),
                    request_timeout_seconds=180, automatic_retries=False, held_out_opened=False,
                    tree_revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip(),
                    binary_sha256=sha(binary), source_sha256=sources,
                    full_chronological_bounded_history=False, production_changed=False)
    if args.physical_sum:
        manifest["settings"] = dict(retained_physical_knots=6, state_width=13, recent_fault_bits=4,
                                    maximum_components_per_node=16, parallel_nodes=6,
                                    transition="first_order_original_physical_process", exposure="original_renderer_local_tangent",
                                    closure="moment_match_older_faults_within_node_and_recent_mask",
                                    node_weights="prior_times_recursive_predictive_evidence", duplicated_factors="reject")
        manifest["full_chronological_bounded_history"] = True
        if args.second_order:
            manifest["settings"]["exposure"] = "second_order_predictive_mean_and_residual_covariance"
            manifest["settings"]["curvature_step"] = "epsilon**0.25*(1+abs(physical_mean_coordinate))"
            manifest["settings"]["physical_camera_R_and_fault_B_unchanged"] = True
    write(output / "manifest.json", manifest)
    outcomes = []
    for request in requests:
        key = request["key"]
        started = time.monotonic()
        status, code, score = "completed", None, None
        with (output / (key + ".stdout")).open("xb") as stdout, (output / (key + ".stderr")).open("xb") as stderr:
            try:
                command = [str(binary), "--source", request["source"]]
                if args.good_seed:
                    command.append("--good-seed")
                if args.second_order:
                    command.append("--second-order")
                elif args.physical_sum:
                    command.append("--physical-sum")
                result = subprocess.run(command, stdout=stdout, stderr=stderr, timeout=180, check=False)
                code = result.returncode
                if code:
                    status = "process_failure"
            except subprocess.TimeoutExpired:
                status = "timeout"
        if status == "completed":
            score = json.loads((output / (key + ".stdout")).read_text())
            if not score["computed"]:
                status = "numerically_unresolved"
        outcome = dict(key=key, status=status, exit_code=code, process_seconds=time.monotonic()-started, score=score)
        write(output / (key + ".outcome.json"), outcome)
        outcomes.append(outcome)
        print(json.dumps(dict(key=key, status=status, passed=bool(score and score["unchanged_mean_CDF_screen_pass"]),
                              max_mean=score and score["maximum_mean_difference_over_reference_SD"],
                              max_CDF=score and score["maximum_truth_CDF_difference"], seconds=score and score["seconds"])), flush=True)
    if sha(binary) != manifest["binary_sha256"] or any(sha(repo / name) != digest for name, digest in sources.items()):
        raise RuntimeError("screen code changed during execution")
    if any(sha(Path(r["source"])) != r["source_sha256"] for r in requests):
        raise RuntimeError("reference changed during execution")
    report = dict(schema_version=1, experiment=manifest["experiment"], requests=24,
                  completed=sum(o["status"] == "completed" for o in outcomes),
                  passes=sum(bool(o["score"] and o["score"]["unchanged_mean_CDF_screen_pass"]) for o in outcomes),
                  deadline_hits=sum(bool(o["score"] and o["score"]["deadline_wall_clock_achieved"]) for o in outcomes),
                  held_out_opened=False, confidence_qualified=False, control_qualified=False, outcomes=outcomes)
    write(output / "report.json", report)
    print(json.dumps({key: value for key, value in report.items() if key != "outcomes"}))


if __name__ == "__main__":
    main()
