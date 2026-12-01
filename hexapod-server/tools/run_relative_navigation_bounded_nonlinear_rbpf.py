#!/usr/bin/env python3
"""Freeze the bounded nonlinear-input / analytic-motion development screen."""
import argparse
import hashlib
import json
from pathlib import Path
import shlex
import statistics
import subprocess
import tarfile
import time


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, value):
    with path.open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--persistent-session", action="store_true",
                        help="Use the test-only admitted session; requires --declared-frontier-twin")
    parser.add_argument("--parallel-summary", action="store_true", help="Use up to six disjoint output workers; requires --persistent-session")
    parser.add_argument("--compact-output", action="store_true", help="Store only conditional 6x6 covariance; requires --persistent-session")
    parser.add_argument("--node-workers", type=int, choices=range(1,7), help="Use a fixed persistent node-worker pool; requires --persistent-session")
    parser.add_argument("--one-label-delay", action="store_true", help="Earlier same-target conditional label sampling; requires --persistent-session")
    parser.add_argument("--coupled-model-streams", action="store_true", help="Common-start computational streams across models; test-only and requires --persistent-session")
    parser.add_argument("--indexed-random-substreams", action="store_true", help="Stage/event/particle substreams v1; requires explicit coupled-model-streams")
    parser.add_argument("--coupled-resampling", action="store_true", help="Shared replica resampling uniforms with model-specific process noise; test-only, not combined with indexed streams")
    parser.add_argument("--path-rejuvenation", action="store_true", help="One prior-proposal MH move per raw observation; test-only and not combined with coupling flags")
    methods = parser.add_mutually_exclusive_group()
    methods.add_argument("--stratified-resampling", action="store_true")
    methods.add_argument("--adapted-ancestor-resampling", action="store_true")
    methods.add_argument("--stratified-initial-prior", action="store_true")
    methods.add_argument("--auxiliary-lookahead", action="store_true")
    methods.add_argument("--delayed-fault-labels", action="store_true")
    methods.add_argument("--two-population-delayed", action="store_true")
    methods.add_argument("--declared-frontier-twin", action="store_true")
    args = parser.parse_args()
    if args.persistent_session and not args.declared_frontier_twin:
        parser.error("--persistent-session requires the explicit --declared-frontier-twin budget")
    if args.parallel_summary and not args.persistent_session:
        parser.error("--parallel-summary requires --persistent-session")
    if args.compact_output and not args.persistent_session:
        parser.error("--compact-output requires --persistent-session")
    if args.node_workers and not args.persistent_session:
        parser.error("--node-workers requires --persistent-session")
    if args.one_label_delay and not args.persistent_session:
        parser.error("--one-label-delay requires --persistent-session")
    if args.coupled_model_streams and not args.persistent_session:
        parser.error("--coupled-model-streams requires --persistent-session")
    if args.indexed_random_substreams and not args.coupled_model_streams:
        parser.error("--indexed-random-substreams requires --coupled-model-streams")
    if args.coupled_resampling and not args.persistent_session:
        parser.error("--coupled-resampling requires --persistent-session")
    if args.coupled_resampling and (args.indexed_random_substreams or args.coupled_model_streams):
        parser.error("--coupled-resampling is a separate experiment from common-start and indexed streams")
    if args.path_rejuvenation and not args.persistent_session:
        parser.error("--path-rejuvenation requires --persistent-session")
    if args.path_rejuvenation and (args.indexed_random_substreams or args.coupled_model_streams or args.coupled_resampling):
        parser.error("--path-rejuvenation is separate from the coupling experiments")
    args.two_population_delayed = args.two_population_delayed or args.declared_frontier_twin
    args.delayed_fault_labels = args.delayed_fault_labels or args.two_population_delayed
    args.adapted_ancestor_resampling = args.adapted_ancestor_resampling or args.stratified_initial_prior or args.auxiliary_lookahead
    args.stratified_resampling = args.stratified_resampling or args.adapted_ancestor_resampling or args.delayed_fault_labels
    repo = Path(__file__).resolve().parents[2]
    target = "test_relative_navigation_nonlinear_rbpf_session" if args.persistent_session else "test_relative_navigation_bounded_nonlinear_rbpf"
    binary = repo / "hexapod-server/build-tests" / target
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    paths = {Path(__file__).resolve(), repo / "hexapod-server/CMakeLists.txt"}
    for dep in (binary.parent / "CMakeFiles" / (target + ".dir")).rglob("*.o.d"):
        for token in shlex.split(dep.read_text().replace("\\\n", " "))[1:]:
            path = Path(token)
            if path.is_absolute() and path.is_file() and path.resolve().is_relative_to(repo):
                paths.add(path.resolve())
    hashes = {str(path.relative_to(repo)): sha(path) for path in sorted(paths)}
    with tarfile.open(output / "source.tar.xz", "x:xz") as archive:
        for name in sorted(hashes):
            archive.add(repo / name, arcname=name, recursive=False)
    requests = []
    for history in range(4):
        profile = "drift" if history < 2 else "missing"
        for frames in (4, 8, 16):
            for repeat in range(2):
                seed = 0x76402A13 + history * 0x100000 + repeat * 0x1000
                source = (args.source_dir / f"h{history}-{profile}-f{frames}.source.json").resolve()
                requests.append(dict(key=f"h{history}-{profile}-f{frames}-r{repeat}", source=str(source),
                                     source_sha256=sha(source), stream_seed=seed, role="original_development_comparison"))
    # Additional computational streams on the already-open short nonlinear
    # isolator. These are not new physical truths, hold-out cases, or tuning.
    source = (args.source_dir / "h2-missing-f4.source.json").resolve()
    for repeat in range(8):
        requests.append(dict(key=f"h2-missing-f4-mc{repeat}", source=str(source), source_sha256=sha(source),
                             stream_seed=0x98764020 + repeat*0x1000, role="short_nonlinear_MCSE_diagnostic"))
    manifest = dict(schema_version=1, date="2026-10-20", case="bounded_nonlinear_rbpf_v1", frozen_before_execution=True,
                    requests=requests, source_sha256=hashes, binary_sha256=sha(binary),
                    source_archive_sha256=sha(output / "source.tar.xz"),
                    persistent_observation_only_session=args.persistent_session,
                    parallel_summary=args.parallel_summary, maximum_summary_workers=6 if args.parallel_summary else 1,
                    compact_output=args.compact_output,
                    node_workers=args.node_workers or 0,
                    experimental_one_label_delay=args.one_label_delay,
                    experimental_coupled_model_streams=args.coupled_model_streams,
                    experimental_indexed_random_substreams=args.indexed_random_substreams,
                    experimental_coupled_resampling=args.coupled_resampling,
                    experimental_path_rejuvenation=args.path_rejuvenation,
                    tree_revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip(),
                    settings=dict(nodes=6, particles_per_population=256, replicas_per_model_node=2 if args.two_population_delayed else 1,
                                  total_nonlinear_particles=3072 if args.two_population_delayed else 1536,
                                  replica_pooling="unnormalized_evidence_and_original_node_prior_divided_by_replica_count",
                                  maximum_knots=6, motion_dimension_max=16,
                                  declared_capture_frontier=args.declared_frontier_twin,
                                  frontier_source="complete_future_synthetic_capture_plan_not_values" if args.declared_frontier_twin else None,
                                  initial_and_process_proposal="original_Gaussian_nuisance_prior", initial_Latin_hypercube=args.stratified_initial_prior,
                                  fault_proposal="conditional_predictive_two_label",
                                  resampling=("stratified" if args.stratified_resampling else "multinomial")+"_within_each_node_only", resample_ESS_fraction=.5,
                                  ancestor_selection_before_new_label_draw=args.adapted_ancestor_resampling,
                                  defensive_auxiliary_lookahead=args.auxiliary_lookahead,
                                  auxiliary_correction="C/a_once" if args.auxiliary_lookahead else None,
                                  analytic_recent_fault_bits=(1 if args.one_label_delay else 2) if args.delayed_fault_labels else 0,
                                  persistent_conditional_Gaussians_per_particle=(2 if args.one_label_delay else 4) if args.delayed_fault_labels else 1,
                                  transient_conditional_Gaussians_per_particle=(4 if args.one_label_delay else 8) if args.delayed_fault_labels else 1,
                                  Gaussian_nuisance_closure=False, old_fault_moment_merge=False, move_kernel=False),
                    gates=dict(mean_over_reference_SD=.25, truth_CDF=.05, publication_age_seconds=.05),
                    same_history_stream_shared_across_horizons=True, computational_repeats_not_new_truths=True,
                    original_requests=24, MCSE_diagnostic_requests=8, new_truth_histories=0,
                    automatic_retries=False, timeout_seconds=180, held_out_opened=False, production_changed=False,
                    reference_resolution_qualified=False, deadline_qualified=False)
    if args.coupled_model_streams:
        manifest["settings"]["coupled_model_streams"] = "common_start_only_independent_replica_pairs"
    if args.indexed_random_substreams:
        manifest["settings"]["coupled_model_streams"] = "stage_event_particle_indexed_v1_independent_replica_pairs"
        manifest["settings"]["random_substream_recipe"] = "SplitMix_original_BoxMuller_stage_1_initial_2_process_3_resampling_4_retired_label_v1"
    if args.coupled_resampling:
        manifest["settings"]["resampling"] = "shared_replica_stratified_uniforms_model_specific_process_v1"
        manifest["settings"]["coupled_resampling"] = "marginal_preserving_common_uniforms_not_common_start"
    if args.path_rejuvenation:
        manifest["settings"]["path_rejuvenation"] = "one_prior_proposal_mh_move_per_raw_observation_v1"
    write(output / "manifest.json", manifest)
    outcomes = []
    for request in requests:
        key = request["key"]
        with (output / (key + ".stdout")).open("xb") as stdout, (output / (key + ".stderr")).open("xb") as stderr:
            started = time.monotonic()
            try:
                command = [str(binary), "--source", request["source"], "--stream-seed", str(request["stream_seed"])]
                if args.declared_frontier_twin:
                    command.append("--declared-frontier-twin")
                elif args.two_population_delayed:
                    command.append("--two-population-delayed")
                elif args.delayed_fault_labels:
                    command.append("--delayed-fault-labels")
                elif args.auxiliary_lookahead:
                    command.append("--auxiliary-lookahead")
                elif args.stratified_initial_prior:
                    command.append("--stratified-initial-prior")
                elif args.adapted_ancestor_resampling:
                    command.append("--adapted-ancestor-resampling")
                elif args.stratified_resampling:
                    command.append("--stratified-resampling")
                if args.parallel_summary:
                    command.append("--parallel-summary")
                if args.compact_output:
                    command.append("--compact-output")
                if args.node_workers:
                    command.extend(["--node-workers",str(args.node_workers)])
                if args.one_label_delay:
                    command.append("--one-label-delay")
                if args.coupled_model_streams:
                    command.append("--coupled-model-streams")
                if args.indexed_random_substreams:
                    command.append("--indexed-random-substreams")
                if args.coupled_resampling:
                    command.append("--coupled-resampling")
                if args.path_rejuvenation:
                    command.append("--path-rejuvenation")
                result = subprocess.run(command,
                                        stdout=stdout, stderr=stderr, timeout=180, check=False)
                status, code = ("completed" if result.returncode == 0 else "process_failure"), result.returncode
            except subprocess.TimeoutExpired:
                status, code = "timeout", None
        score = json.loads((output / (key + ".stdout")).read_text()) if status == "completed" else None
        if score and not score["computed"]:
            status = "numerically_unresolved"
        outcome = dict(key=key, role=request["role"], status=status, exit_code=code, process_seconds=time.monotonic()-started, score=score)
        write(output / (key + ".outcome.json"), outcome)
        outcomes.append(outcome)
        print(json.dumps(dict(key=key, status=status, passed=bool(score and score["unchanged_mean_CDF_screen_pass"]),
                              max_mean=score and score["maximum_mean_difference_over_reference_SD"],
                              max_CDF=score and score["maximum_truth_CDF_difference"], seconds=score and score["seconds"])), flush=True)
    if sha(binary) != manifest["binary_sha256"] or any(sha(repo / name) != digest for name, digest in hashes.items()):
        raise RuntimeError("source or binary changed during the frozen screen")
    if any(sha(Path(r["source"])) != r["source_sha256"] for r in requests):
        raise RuntimeError("reference changed during the frozen screen")
    original = [o for o in outcomes if o["role"] == "original_development_comparison"]
    diagnostic = [o["score"] for o in outcomes if o["role"] == "short_nonlinear_MCSE_diagnostic" and o["status"] == "completed"]
    mcse = []
    if len(diagnostic) >= 2:
        for axis in range(15):
            row = dict(axis=diagnostic[0]["axes"][axis]["axis"])
            for field in ("candidate_mean", "candidate_cdf_left_at_truth", "candidate_cdf_at_truth"):
                values = [score["axes"][axis][field] for score in diagnostic]
                row[field] = dict(mean=statistics.mean(values), between_stream_SD=statistics.stdev(values),
                                  mean_MCSE=statistics.stdev(values)/len(values)**.5)
            mcse.append(row)
    report = dict(schema_version=1, case=manifest["case"], requests=len(requests),
                  original_completed=sum(o["status"] == "completed" for o in original),
                  original_accuracy_passes=sum(bool(o["score"] and o["score"]["unchanged_mean_CDF_screen_pass"]) for o in original),
                  diagnostic_completed=len(diagnostic), short_nonlinear_MCSE=mcse,
                  MCSE_interpretation="Between independent computational streams; eight repeats do not certify tails or the reference.",
                  held_out_opened=False, confidence_qualified=False, control_qualified=False, deadline_qualified=False, outcomes=outcomes)
    write(output / "report.json", report)
    print(json.dumps({key: value for key, value in report.items() if key not in ("outcomes", "short_nonlinear_MCSE")}))


if __name__ == "__main__":
    main()
