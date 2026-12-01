#!/usr/bin/env python3
"""Locked offline development screen; no hardware or production authority."""
import argparse
import bisect
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import shlex
from pathlib import Path
import subprocess
import time

import run_relative_navigation_holdout as historical

MASK = 2**64 - 1
INVERSE = pow(0x9E3779B97F4A7C15, -1, 2**64)
RESERVE = 2**32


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
    parser.add_argument("--pool-node-histories", action="store_true")
    parser.add_argument("--variance-reduced", action="store_true")
    parser.add_argument("--antithetic-inputs", action="store_true")
    parser.add_argument("--net-grid", type=Path)
    parser.add_argument("--sum-nodes", action="store_true")
    parser.add_argument("--subspace-chain", action="store_true")
    parser.add_argument("--fast-labels", action="store_true")
    args = parser.parse_args()
    if args.subspace_chain and (args.sum_nodes or args.fast_labels or args.net_grid or args.variance_reduced or args.antithetic_inputs or args.pool_node_histories):
        parser.error("--subspace-chain is a separate frozen method; do not combine proposal flags")
    args.sum_nodes = args.sum_nodes or args.fast_labels
    if args.sum_nodes and args.net_grid:
        parser.error("--sum-nodes cannot use --net-grid")
    args.antithetic_inputs = args.antithetic_inputs or bool(args.net_grid) or args.sum_nodes
    args.variance_reduced = args.variance_reduced or args.antithetic_inputs
    args.pool_node_histories = args.pool_node_histories or args.variance_reduced
    repo = Path(__file__).resolve().parents[2]
    target = "test_relative_navigation_subspace_chain" if args.subspace_chain else "test_relative_navigation_joint_proposal_integral"
    binary = repo / "hexapod-server/build-tests" / target
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    old, ledger = historical.historical_inventory([Path("/var/tmp"), Path("/tmp")], 20261019)
    for path in sorted((repo / "docs/testing-baselines/hardware").glob("fusion-*.roles.json")):
        for name, seed in json.loads(path.read_text()).items():
            old[f"{path}:{name}"] = int(seed)
    for path in sorted(Path("/var/tmp").glob("hexapod-joint-proposal-*/roles.json")):
        for name, seed in json.loads(path.read_text()).items():
            old[f"{path}:{name}"] = int(seed)
    positions = sorted(set((seed * INVERSE) & MASK for seed in old.values()))
    minimum = MASK
    roles, requests, rejected_reservations = {}, [], []
    for history in range(4):
        profile = "drift" if history < 2 else "missing"
        for steps in (4, 8, 16):
            source = args.source_dir / f"h{history}-{profile}-f{steps}.source.json"
            if not source.is_file():
                raise ValueError(f"missing frozen source: {source}")
            for repeat in range(2):
                key = f"h{history}-{profile}-f{steps}-r{repeat}"
                seeds = []
                for node in range(6):
                    family = "joint-proposal-pooled" if args.pool_node_histories else "joint-proposal"
                    if args.variance_reduced:
                        family = "joint-proposal-stratified-block4"
                    if args.antithetic_inputs:
                        family += "-antithetic"
                    if args.net_grid:
                        family += "-shifted-net"
                    if args.sum_nodes:
                        family = "joint-proposal-exact-nodes-fixed-block4-antithetic"
                    if args.subspace_chain:
                        family = "measurement-subspace-blocked-ess"
                    if args.fast_labels:
                        family = "joint-proposal-exact-nodes-frozen-label-tree"
                    role = f"{family}-2026-10-19-01:{key}:node{node}"
                    # This search depends ONLY on prior reservations, never on
                    # observations, solver results or numerical screen scores.
                    for nonce in range(1024):
                        label = role if nonce == 0 else f"{role}:reservation-nonce{nonce}"
                        seed = int.from_bytes(hashlib.sha256(label.encode()).digest()[:8], "little")
                        position = seed * INVERSE & MASK
                        at = bisect.bisect_left(positions, position)
                        gap = min((positions[at % len(positions)] - position) & MASK,
                                  (position - positions[(at - 1) % len(positions)]) & MASK)
                        if gap >= RESERVE:
                            break
                        rejected_reservations.append(dict(role=role, nonce=nonce, seed=str(seed), gap=str(gap)))
                    else:
                        raise ValueError(f"cannot reserve separated stream: {role}")
                    minimum = min(minimum, gap)
                    bisect.insort(positions, position)
                    roles[role] = str(seed)
                    seeds.append(str(seed))
                stream = output / f"{key}.streams.json"
                write(stream, dict(schema_version=1, node_seeds=seeds))
                requests.append(dict(key=key, source=str(source.resolve()), source_sha256=sha(source),
                                     streams=str(stream), streams_sha256=sha(stream)))
    write(output / "roles.json", roles)
    sources = ["hexapod-server/tests/test_relative_navigation_joint_proposal_integral.cpp",
               "hexapod-server/tests/support/relative_navigation_joint_proposal_integral.hpp",
               "hexapod-server/tests/support/relative_navigation_joint_node_integral.hpp",
               "hexapod-server/tests/support/relative_navigation_joint_trajectory_solver.hpp",
               "hexapod-server/tests/support/relative_navigation_collapsed_motion.hpp",
               "hexapod-server/tests/support/relative_navigation_retrospective_faults.hpp",
               "hexapod-server/tools/run_relative_navigation_joint_proposal.py"]
    # Record actual transitive local dependencies, not merely named entry files.
    for dep in (repo / "hexapod-server/build-tests/CMakeFiles" / (target + ".dir")).rglob("*.o.d"):
        for token in shlex.split(dep.read_text().replace("\\\n", " "))[1:]:
            path = Path(token)
            if path.is_absolute() and path.is_file() and path.resolve().is_relative_to(repo):
                sources.append(str(path.resolve().relative_to(repo)))
    locked_sources = {name: sha(repo / name) for name in sorted(set(sources))}
    manifest = dict(schema_version=1, date="2026-10-19", experiment=family+"-full-posterior-01",
                    pool_node_histories=args.pool_node_histories,
                    variance_reduced=args.variance_reduced,
                    antithetic_inputs=args.antithetic_inputs,
                    exact_node_summation=args.sum_nodes,
                    frozen_label_proposal_and_shared_tree=args.fast_labels,
                    subspace_chain=args.subspace_chain,
                    chain_plan=dict(chains=6, warmup_scans=128, retained_scans=256, start_node="chain_index",
                                    start_coordinates="0.1*(chain_index-2.5)*sin(coordinate_index+1)",
                                    scan="motion elliptical slice, then input elliptical slice and six-node categorical Gibbs",
                                    maximum_slice_trials=256, target_evaluation_cap=300000,
                                    ordered_functionals_retained=True) if args.subspace_chain else None,
                    fault_block_schedule="fixed_first_four_canonical_IDs" if args.sum_nodes else "legacy_draw_index_rotation_not_joint_stratum_corrected",
                    net_grid=str(args.net_grid.resolve()) if args.net_grid else None,
                    net_grid_sha256=sha(args.net_grid) if args.net_grid else None,
                    within_run_net_SE_available=False,
                    fault_block_width=4 if args.variance_reduced else 0,
                    maximum_reserved_states_per_request=300000 if args.subspace_chain else (147456 if args.sum_nodes else (24576 if args.variance_reduced else 1536)),
                    extra_descendants_are_not_independent_draws=True,
                    before_scored_draws=True, draws_per_node=None if args.subspace_chain else 256, nodes=6, repetitions=2,
                    request_count=24, conditional_state_limit=300000, attempted_slots_per_request=None if args.subspace_chain else 1536,
                    timeout_seconds=180, max_parallel=2,
                    node_random_word_limit=(2**22 if args.subspace_chain else 2**20),
                    stream_reservation_words=str(RESERVE), historical_roles=len(old),
                    minimum_new_old_or_new_new_cycle_gap=str(minimum), historical_scope=ledger,
                    separation_is_not_independence_certificate=True, no_new_truth_histories=True,
                    rejected_reservations_before_draws=rejected_reservations,
                    tree_revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip(),
                    binary_sha256=sha(binary), source_sha256=locked_sources, requests=requests,
                    gates=dict(mean_over_reference_SD=.25, truth_CDF=.05, exact_evidence_nat=.1),
                    no_automatic_retry=True, unavailable_stays_in_denominator=True)
    write(output / "manifest.json", manifest)

    def run(request):
        key = request["key"]
        started = time.monotonic()
        stdout, stderr = output / f"{key}.stdout", output / f"{key}.stderr"
        status, code = "completed", None
        with stdout.open("xb") as out, stderr.open("xb") as err:
            try:
                command = [str(binary), "--source", request["source"], "--streams", request["streams"]]
                if args.pool_node_histories:
                    command.append("--pool-node-histories")
                if args.variance_reduced:
                    command.append("--variance-reduced")
                if args.antithetic_inputs:
                    command.append("--antithetic-inputs")
                if args.sum_nodes:
                    command.append("--sum-nodes")
                if args.fast_labels:
                    command.append("--fast-labels")
                if args.net_grid:
                    command.extend(["--net-grid",str(args.net_grid.resolve())])
                result = subprocess.run(command,
                                        stdout=out, stderr=err, timeout=180, check=False, cwd=repo)
                code = result.returncode
                if code:
                    status = "process_failure"
            except subprocess.TimeoutExpired:
                status = "timeout"
        report = None
        if status == "completed":
            try:
                report = json.loads(stdout.read_text())
                if not report["computed"]:
                    status = "numerically_unresolved"
            except (ValueError, KeyError):
                status = "invalid_report"
        outcome = dict(key=key, status=status, exit_code=code, seconds=time.monotonic()-started,
                       score=report, stdout_sha256=sha(stdout), stderr_sha256=sha(stderr))
        write(output / f"{key}.outcome.json", outcome)
        print(json.dumps(dict(key=key, status=status,
                              passed=bool(report and report.get("unchanged_mean_CDF_screen_pass")),
                              seconds=outcome["seconds"])), flush=True)
        return outcome

    with ThreadPoolExecutor(max_workers=2) as pool:
        outcomes = list(pool.map(run, requests))
    if sha(binary) != manifest["binary_sha256"] or any(sha(repo / name) != digest for name, digest in locked_sources.items()):
        raise RuntimeError("screen executable/source changed during run; results not qualified")
    if args.net_grid and sha(args.net_grid) != manifest["net_grid_sha256"]:
        raise RuntimeError("net grid changed during run")
    write(output / "report.json", dict(schema_version=1, experiment=manifest["experiment"], requests=24,
          completed=sum(o["status"] == "completed" for o in outcomes),
          passes=sum(bool(o["score"] and o["score"].get("unchanged_mean_CDF_screen_pass")) for o in outcomes),
          new_truth_histories=0, confidence_qualified=False, control_qualified=False, outcomes=outcomes))


if __name__ == "__main__":
    main()
