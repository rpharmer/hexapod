#!/usr/bin/env python3
"""Offline fixed-budget hot-tail pilot, then fresh frozen-ladder comparison.

No production settings, prior heating, retained-sample adaptation or retries.
Pilot observations choose a KERNEL only; no pilot state is a posterior sample.
"""
import argparse
import concurrent.futures
import hashlib
import math
from pathlib import Path
import shutil
import subprocess

import run_relative_navigation_temperature_bridge as T
from run_relative_navigation_coverage_pilot import expanded_rng_seeds, read_json, sha256, write_json

FLOORS = (10, 14, 18)


def ladder(floor):
    if floor not in FLOORS:
        raise ValueError("undeclared tail candidate")
    return [math.exp2(-r*floor/14) for r in range(15)]+[0.]


def root_seed(base, smoke, phase, history, tag):
    if not 0 <= base <= T.MASK64 or phase not in ("pilot", "sample") or history not in (0, 1):
        raise ValueError("invalid tail root role")
    domain = f"hexapod-collapsed-tail-v1:{base}:{'smoke' if smoke else 'full'}:{phase}:{history}:{tag}"
    return int.from_bytes(hashlib.sha256(domain.encode("ascii")).digest()[:8], "little")


def plans(base, smoke=False):
    pilot, sample = [], []
    for h, (seed, frames) in enumerate(((990913, 16), (990902, 64))):
        common = dict(history=h, seed=seed, steps=4 if smoke else frames, profile="drift", exchanges=True)
        for floor in FLOORS:
            pilot.append(dict(common, id=f"pilot-h{h}-floor{floor}", floor=floor,
                              chain_seed=str(root_seed(base, smoke, "pilot", h, floor))))
        for family in ("baseline", "tuned"):
            sample.append(dict(common, id=f"sample-h{h}-{family}", family=family,
                               chain_seed=str(root_seed(base, smoke, "sample", h, 0))))
    return pilot, sample


def stream_audit(base, smoke, chains):
    streams = {}
    # Reserve the other mode too: smoke is not an independent full-run repeat.
    for reserved_base in sorted({20261018, base}):
        for mode in (False, True):
            pilot, sample = plans(reserved_base, mode)
            unique = pilot+[r for r in sample if r["family"] == "baseline"]
            for r in unique:
                for name, seed in T.role_seeds(int(r["chain_seed"]), 4, 16).items():
                    streams[f"base{reserved_base}:{'smoke' if mode else 'full'}:{r['id']}:{name}"] = seed
    for h, seed in enumerate((990913, 990902)):
        streams.update({f"h{h}:data:{name}": value for name, value in T.data_roles(seed).items()})
        for bridge in ("mixture", "collapsed"):
            old = T.request_plan(20261018, bridge=bridge)[2*h]
            streams.update({f"h{h}:old_{bridge}:{name}": value for name, value in T.role_seeds(int(old["chain_seed"]), 4, 16).items()})
        for name, seeds in expanded_rng_seeds(894019 if h == 0 else 2447269386608700533).items():
            streams.update({f"h{h}:old_conditional:{name}:{c}": int(value) for c, value in enumerate(seeds)})
    streams.update(T.completed_fault_block_roles())
    streams.update(T.completed_context_roles())
    result = T.cycle_audit(streams)
    result.update(root_domain="hexapod-collapsed-tail-v1:base:mode:phase:history:tag; SHA256 first8 little-endian",
                  paired_baseline_tuned_streams_intentionally_shared=True,
                  pilot_sample_and_historical_roles_separated=True, chains_used=chains)
    return result


def wilson_lower(accepts, attempts):
    if type(accepts) is not int or type(attempts) is not int or not 0 <= accepts <= attempts or attempts <= 0:
        raise ValueError("invalid pilot edge counts")
    z = 1.96
    p = accepts/attempts
    return (p+z*z/(2*attempts)-z*math.sqrt(p*(1-p)/attempts+z*z/(4*attempts**2)))/(1+z*z/attempts)


def choose(pilot_records):
    if len(pilot_records) != 6 or {(r["history"], r["floor"]) for r in pilot_records} != {(h, f) for h in (0, 1) for f in FLOORS}:
        raise ValueError("all six fixed pilot slots required")
    scores = []
    for floor in FLOORS:
        bounds, attempts, accepts, observed = [], 0, 0, True
        for record in pilot_records:
            if record["floor"] != floor:
                continue
            if not record["computed"]:
                return dict(selected=False, reason="incomplete_or_failed_pilot_invalidates_selection", scores=[])
            for a, b in record["retained_edge_counts"]:
                bounds.append(wilson_lower(b, a));attempts += a;accepts += b;observed = observed and b > 0
        scores.append(dict(floor=floor, minimum_individual_edge_wilson_lower=min(bounds),
                           pooled_edge_acceptance=accepts/attempts,
                           every_individual_edge_observed_exchange=observed))
    eligible = [r for r in scores if r["every_individual_edge_observed_exchange"]]
    if not eligible:
        return dict(selected=False, reason="all_candidates_have_unobserved_individual_edges", scores=scores)
    best = max(eligible, key=lambda r:(r["minimum_individual_edge_wilson_lower"], r["pooled_edge_acceptance"], -r["floor"]))
    return dict(selected=True, reason="frozen_maximin_pilot_edge_overlap_not_truth_or_posterior_score", floor=best["floor"],
                beta=ladder(best["floor"]), scores=scores, pilot_states_reused=False,
                mixing_or_physical_qualification=False)


def settings(smoke, pilot, beta):
    return dict(bridge="collapsed", custom_ladder=True, smoke=smoke, beta=beta,
                chains=2 if smoke else 4, warmup=16 if smoke else (128 if pilot else 512),
                draws=64 if smoke else (256 if pilot else 1024))


def freeze(binary, directory, manifest, extra_sources=()):
    repo = Path(__file__).resolve().parents[2]
    sources = sorted(set([str(p.relative_to(repo)) for p in (repo/"hexapod-server/tests/support").glob("relative_navigation*")]+[
        "hexapod-server/tests/test_relative_navigation_conditional_blocks.cpp", "hexapod-server/CMakeLists.txt",
        "hexapod-server/tools/run_relative_navigation_tail_pilot.py",
        "hexapod-server/tools/run_relative_navigation_temperature_bridge.py",
        "hexapod-server/tools/run_relative_navigation_coverage_pilot.py",
        "hexapod-server/tests/test_relative_navigation_tail_pilot.py",
        "hexapod-server/tests/test_relative_navigation_temperature_bridge.py",
        "docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md", "hexapod-server/README.md", *extra_sources]))
    manifest.update(binary_sha256=sha256(binary), source_sha256={p:sha256(repo/p) for p in sources},
                    tree_revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip())
    write_json(directory/"manifest.json", manifest)
    shutil.copy2(binary, directory/"screen-binary")
    if sha256(directory/"screen-binary") != manifest["binary_sha256"]:
        raise ValueError("binary changed during snapshot")
    for p in sources:
        target = directory/"source"/p;target.parent.mkdir(parents=True, exist_ok=True);shutil.copy2(repo/p, target)


def run_stage(requests, configurations, binary, directory, timeout, jobs):
    results = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        futures = {pool.submit(T.execute, r, configurations[r["id"]], binary, directory, timeout):r for r in requests}
        for future in concurrent.futures.as_completed(futures):
            result = future.result();request = futures[future]
            if result["computed"] and request["id"].startswith("pilot"):
                raw = read_json(directory/(request["id"]+".json"))
                result["retained_edge_counts"] = [(a-w, b-v) for audit in raw["audit"]
                    for a,b,w,v in zip(audit["swap_attempts"], audit["swap_accepts"], audit["warmup_swap_attempts"], audit["warmup_swap_accepts"])]
            result.update({k:request[k] for k in ("history", "floor") if k in request})
            write_json(directory/("outcome-"+request["id"]+".json"), result)
            results.append(result);print(result, flush=True)
    return sorted(results, key=lambda r:r["id"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--base-seed", type=int, default=20261018)
    parser.add_argument("--jobs", type=int, choices=(1, 2), default=2)
    parser.add_argument("--smoke", action="store_true")
    args = parser.parse_args()
    try:
        binary = args.binary.resolve(strict=True);pilot, sample = plans(args.base_seed, args.smoke)
        audit = stream_audit(args.base_seed, args.smoke, 2 if args.smoke else 4)
        configurations = {r["id"]:settings(args.smoke, True, ladder(r["floor"])) for r in pilot}
        args.output_dir.mkdir(parents=True, exist_ok=False);directory = args.output_dir.resolve()
        manifest = dict(schema_version=1, case="collapsed_hot_tail_warmup_pilot_and_independent_frozen_sampling",
                        smoke=args.smoke, base_seed=str(args.base_seed), stream_audit=audit, pilot_requests=pilot,
                        pilot_settings=configurations, sampling_requests=sample,
                        sampling_beta_pending_pilot_only=True, pilot_timeout_s=180, sampling_timeout_s=600,
                        pilot_requested_denominator=6, sampling_requested_denominator=4, jobs=args.jobs,
                        selection_rule="maximize_minimum_individual_history_ladder_edge_Wilson_lower_then_pooled_rate_then_smaller_floor",
                        candidate_floor_log2=list(FLOORS), fixed_replica_count=16, no_retries=True,
                        all_authority_qualifications=False)
        freeze(binary, directory, manifest)
        pilot_results = run_stage(pilot, configurations, directory/"screen-binary", directory, 180, args.jobs)
        selection = choose(pilot_results);write_json(directory/"frozen-selection.json", selection)
        sample_results = []
        if selection["selected"]:
            baseline = [math.exp2(-.5*r) for r in range(15)]+[0.]
            selected_settings = {r["id"]:settings(args.smoke, False, baseline if r["family"] == "baseline" else selection["beta"]) for r in sample}
            write_json(directory/"frozen-sampling-manifest.json", dict(selection_sha256=sha256(directory/"frozen-selection.json"),
                       settings=selected_settings, requests=sample, pilot_states_reused=False))
            sample_results = run_stage(sample, selected_settings, directory/"screen-binary", directory, 600, args.jobs)
        else:
            sample_results = [dict(id=r["id"], computed=False, not_started=True, reason="pilot_selection_blocked") for r in sample]
        complete = selection["selected"] and all(r["computed"] for r in sample_results)
        write_json(directory/"outcomes.json", dict(schema_version=1, pilot_requested=6, pilot_results=pilot_results,
            sampling_requested=4, sampling_results=sample_results, all_computed=complete,
            selected=selection["selected"], smoke=args.smoke, new_truth_histories=0, mixing_qualified=False,
            confidence_qualified=False, control_qualified=False, deadline_qualified=False))
        return 0 if complete else 1
    except (ValueError, OSError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
