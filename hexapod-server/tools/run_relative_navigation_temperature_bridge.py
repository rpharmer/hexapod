#!/usr/bin/env python3
"""Frozen offline replica-exchange screen; model/transition calculations are C++.

Four planned requests, fixed denominator, no retries or automatic ladder tuning.
Exchange-on/off use intentionally paired streams, never independent repeats.
"""
import argparse
import concurrent.futures
import hashlib
import math
from pathlib import Path
import shutil
import subprocess
import time

from run_relative_navigation_coverage_pilot import (
    MASK64, RESERVED_BITS, SPLITMIX_INCREMENT, expanded_rng_seeds,
    finite, read_json, sha256, write_json,
)


def role_seed(root, ladder, role):
    if not 0 <= root <= MASK64 or not 0 <= ladder < 8 or not 0 <= role <= 65:
        raise ValueError("invalid temperature RNG role")
    value = (root + (ladder*128+role)*0xd1342543de82ef95 + SPLITMIX_INCREMENT) & MASK64
    value = ((value ^ (value >> 30))*0xbf58476d1ce4e5b9) & MASK64
    value = ((value ^ (value >> 27))*0x94d049bb133111eb) & MASK64
    return (value ^ (value >> 31)) & MASK64


def role_seeds(root, chains, replicas):
    if not 2 <= chains <= 8 or not 2 <= replicas <= 32:
        raise ValueError("invalid ladder dimensions")
    return {f"c{c}:{role}:{r}": role_seed(root, c, offset+r)
            for c in range(chains)
            for role, offset, count in [("sampling", 0, replicas), ("initial", 32, replicas), ("swap", 64, 1), ("output", 65, 1)]
            for r in range(count)}


def data_roles(seed):
    return {role: seed ^ mask for role, mask in [("truth", 0), ("camera", 0x189235783A672C11),
            ("drift", 0x47A25F1951296721), ("PIT", 0x733A02F99C1421)]}


def cycle_audit(named_seeds):
    inverse = pow(SPLITMIX_INCREMENT, -1, 2**64)
    positions = sorted(((seed*inverse) & MASK64, name) for name, seed in named_seeds.items())
    if len(positions) < 2:
        raise ValueError("at least two reservations required")
    minimum = 2**64
    for i, (position, name) in enumerate(positions):
        other, other_name = positions[(i+1) % len(positions)]
        gap = (other-position) & MASK64
        if gap < RESERVED_BITS:
            raise ValueError(f"overlapping RNG reservations: {name} / {other_name}")
        minimum = min(minimum, gap)
    return dict(streams=len(positions), reserved_bit_draws_per_stream=str(RESERVED_BITS),
                minimum_cycle_gap=str(minimum), finite_separation_not_independence_certificate=True)


def root_domain(bridge, fault_width=1, context_move="none"):
    if bridge not in ("mixture", "collapsed") or type(fault_width) is not int or fault_width not in (1, 4) or (bridge != "collapsed" and fault_width != 1):
        raise ValueError("invalid bridge/fault-width combination")
    if context_move not in ("none", "fixed", "marginal", "fixed-slice", "marginal-slice") or (context_move != "none" and (bridge != "collapsed" or fault_width != 4)):
        raise ValueError("context move requires collapsed grouped labels")
    if context_move.endswith("-slice"):
        return "hexapod-collapsed-context-slice-temperature-streams-v1"
    if context_move != "none":
        return "hexapod-collapsed-context-temperature-streams-v1"
    if fault_width == 4:
        return "hexapod-collapsed-block-temperature-streams-v1"
    return "hexapod-collapsed-temperature-streams-v1" if bridge == "collapsed" else "hexapod-temperature-streams-v1"


def expected_packet_ids(profile, steps):
    """The existing C++ stochastic fixture's declared exogenous gap, not pruning."""
    if profile not in ("drift", "missing") or type(steps) is not int or not 4 <= steps <= 64 or steps % 2:
        raise ValueError("invalid stochastic fixture profile/steps")
    return [i for i in range(1, steps+1) if profile != "missing" or not 7 <= i <= 12]


def completed_fault_block_roles():
    """Reserve the completed fixed-base block and combined screens too."""
    streams = {}
    for prefix in ("hexapod-collapsed-block-v1", "hexapod-collapsed-block-tail-v1"):
        for mode in ("smoke", "full"):
            for history in (0, 1):
                domain = f"{prefix}:20261018:{mode}:{history}"
                root = int.from_bytes(hashlib.sha256(domain.encode("ascii")).digest()[:8], "little")
                streams.update({f"{domain}:{name}": seed for name, seed in role_seeds(root, 4, 16).items()})
    return streams


def completed_tail_roles():
    streams = {}
    for mode in ("smoke", "full"):
        for history in (0, 1):
            for phase, tag in [("pilot", 10), ("pilot", 14), ("pilot", 18), ("sample", 0)]:
                domain = f"hexapod-collapsed-tail-v1:20261018:{mode}:{phase}:{history}:{tag}"
                root = int.from_bytes(hashlib.sha256(domain.encode("ascii")).digest()[:8], "little")
                streams.update({f"{domain}:{name}": seed for name, seed in role_seeds(root, 4, 16).items()})
    return streams


def completed_context_roles():
    streams = {}
    for family in ("context", "context-slice"):
        for phase in ("smoke", "prefix", "full"):
            for history in (0, 1):
                domain = f"hexapod-collapsed-{family}-v1:20261018:{phase}:{history}"
                root = int.from_bytes(hashlib.sha256(domain.encode("ascii")).digest()[:8], "little")
                streams.update({f"{domain}:{name}": seed for name, seed in role_seeds(root, 4, 16).items()})
    for history in (0, 1):
        domain = f"hexapod-collapsed-context-slice-repeat-v1:20261018:{history}"
        root = int.from_bytes(hashlib.sha256(domain.encode("ascii")).digest()[:8], "little")
        streams.update({f"{domain}:{name}": seed for name, seed in role_seeds(root, 4, 16).items()})
    return streams


def request_plan(base, smoke=False, bridge="mixture", fault_width=1, context_move="none"):
    if not 0 <= base <= MASK64:
        raise ValueError("base must be uint64")
    domain = root_domain(bridge, fault_width, context_move)
    result = []
    for history, (seed, steps) in enumerate([(990913, 16), (990902, 64)]):
        root = int.from_bytes(hashlib.sha256(f"{domain}:{base}:{history}:0".encode("ascii")).digest()[:8], "little")
        for exchanges in [True, False]:
            result.append(dict(id=f"h{history}-drift-{seed}-swaps-{int(exchanges)}", history=history,
                               seed=seed, steps=4 if smoke else steps, profile="drift",
                               chain_seed=str(root), exchanges=exchanges))
    return result


def audit_plan(plan, settings):
    streams, histories = {}, {}
    for r in plan:
        key = r["history"]
        identity = (r["seed"], r["chain_seed"])
        if key in histories:
            if histories[key] != identity:
                raise ValueError("paired request identity changed")
            continue
        histories[key] = identity
        streams.update({f"h{key}:{name}": seed for name, seed in role_seeds(int(r["chain_seed"]), settings["chains"], len(settings["beta"])).items()})
        streams.update({f"h{key}:data:{name}": seed for name, seed in data_roles(r["seed"]).items()})
        old_root = 894019 if key == 0 else 2447269386608700533
        for role, seeds in expanded_rng_seeds(old_root).items():
            streams.update({f"h{key}:historical:{role}:{c}": int(seed) for c, seed in enumerate(seeds)})
        if settings.get("bridge") == "collapsed":
            old = request_plan(20261018)[2*key]
            streams.update({f"h{key}:previous_mixture_bridge:{name}": seed for name, seed in role_seeds(int(old["chain_seed"]), 4, 16).items()})
        if settings.get("fault_width", 1) == 4:
            old = request_plan(20261018, bridge="collapsed")[2*key]
            streams.update({f"h{key}:previous_collapsed_bridge:{name}": seed for name, seed in role_seeds(int(old["chain_seed"]), 4, 16).items()})
    streams.update(completed_fault_block_roles())
    streams.update(completed_tail_roles())
    streams.update(completed_context_roles())
    report = cycle_audit(streams)
    domain = root_domain(settings.get("bridge", "mixture"), settings.get("fault_width", 1), settings.get("context_move", "none"))
    report.update(root_algorithm=f"SHA256({domain}:base:history:0), first8 little-endian",
                  historical_control_streams_also_reserved=True, paired_exchange_control_streams_shared_intentionally=True)
    return report


def validate(raw, request, settings):
    collapsed = settings.get("bridge") == "collapsed"
    fault_width = settings.get("fault_width", 1)
    if type(fault_width) is not int or fault_width not in (1, 4) or (not collapsed and fault_width != 1):
        raise ValueError("invalid collapsed fault width")
    context_move = settings.get("context_move", "none")
    root_domain(settings.get("bridge", "mixture"), fault_width, context_move)
    expected = dict(schema_version=1, case="original_mixture_power_temperature_bridge", computed=True,
                    seed=request["seed"], steps=request["steps"], profile=request["profile"],
                    chain_seed_override=request["chain_seed"], chains=settings["chains"],
                    warmup_per_chain=settings["warmup"], draws_per_chain=settings["draws"],
                    slice_max_trials_per_scan=256, node_update_period=8,
                    exchanges_enabled=request["exchanges"], temperature_ladder=settings["beta"],
                    cold_only_posterior_samples=True, ladder_frozen_before_sampling=True,
                    auxiliary_gaussian_dimension=0, failures=[])
    if collapsed:
        expected.update(case="original_collapsed_evidence_temperature_bridge", input_pcn_step=.8,
                        collapsed_label_updates=4, collapsed_label_width=fault_width,
                        motion_covariance_retained_analytically=True, augmented_hot_label_refresh=False,
                        within_motion_conditional_at_cold_beta_only=True,
                        fault_label_semantics="posterior_mask_occupancy_not_full_motion_conditional_responsibilities",
                        temperature_target="pi(node)*phi(original_inputs)*p(labels|node)*Z_labels^beta*original_input_domain_indicator")
        for key in ("slice_max_trials_per_scan", "auxiliary_gaussian_dimension"):
            del expected[key]
        if fault_width == 4:
            expected["collapsed_fault_block_schedule"] = "four_consecutive_canonical_ID_labels_by_scan; rotate_partition_each_ID_sweep; complete_2^k_heatbath; no_residual_selection"
        if context_move != "none":
            expected.update(collapsed_context_move=context_move, context_move_site="cold_only",
                            context_move_refresh="selected_input_before_node_even_after_input_rejection")
        if context_move.endswith("-slice"):
            expected.update(input_pcn_step=None, context_input_kernel="original_whitened_elliptical_slice", context_slice_trial_limit=256)
    for key, value in expected.items():
        if raw.get(key) != value:
            raise ValueError("request/output mismatch: " + key)
    for flag in ["mixing_qualified", "confidence_qualified", "control_qualified", "deadline_qualified", "importance_weights", "hypothesis_pruning"]:
        if raw.get(flag) is not False:
            raise ValueError("unexpected authority/target flag: " + flag)
    packet_ids = expected_packet_ids(request["profile"], request["steps"])
    if raw["packet_ids"] != packet_ids or len(raw["mean"]) != 15 or not all(finite(x) for x in raw["mean"]) or len(raw["covariance"]) != 15 or any(len(row) != 15 or not all(finite(x) for x in row) for row in raw["covariance"]):
        raise ValueError("malformed original packet/state summary")
    root, count, replicas = int(request["chain_seed"]), settings["warmup"]+settings["draws"], len(settings["beta"])
    one = role_seeds(root, settings["chains"], replicas)
    one.update({"data:"+name: seed for name, seed in data_roles(request["seed"]).items()})
    local_audit = cycle_audit(one)
    for key in ["reserved_bit_draws_per_stream", "minimum_cycle_gap"]:
        if raw["stream_audit"][key] != local_audit[key]:
            raise ValueError("C++ expanded stream audit differs: " + key)
    if len(raw["audit"]) != settings["chains"] or len(raw["temperature_traces"]) != settings["chains"]:
        raise ValueError("requested ladder missing")
    for c, audit in enumerate(raw["audit"]):
        if audit["chain"] != c or audit["retained"] != settings["draws"] or audit["scans"] != count or audit["failures"]:
            raise ValueError("incomplete ladder")
        output_role = "unused_reserved_output_rng_seed" if collapsed else "cold_output_rng_seed"
        if audit["swap_rng_seed"] != str(role_seed(root, c, 64)) or audit[output_role] != str(role_seed(root, c, 65)):
            raise ValueError("swap/output RNG role differs")
        if len(audit["replicas"]) != replicas:
            raise ValueError("replica missing")
        for r, cell in enumerate(audit["replicas"]):
            if cell["replica"] != r or cell["beta"] != settings["beta"][r] or cell["scans"] != count or cell["sampling_rng_seed"] != str(role_seed(root, c, r)) or cell["initial_rng_seed"] != str(role_seed(root, c, 32+r)):
                raise ValueError("replica seed/budget differs")
            if fault_width == 4 and (cell.get("label_block_attempts") != count or
                                    cell.get("label_block_candidates") != count*(1 << min(4, len(packet_ids)))):
                raise ValueError("joint label candidate work differs")
            if context_move != "none":
                values = {key:cell.get(key) for key in ("context_attempts", "context_accepts", "context_domain_rejections", "context_assignments", "context_refreshes", "context_label_changes")}
                if any(type(value) is not int or value < 0 for value in values.values()):
                    raise ValueError("invalid context counters")
                attempts = count if r == 0 else 0
                rejected = values["context_domain_rejections"]
                if context_move.endswith("-slice"):
                    trials = cell.get("context_slice_trials")
                    if (type(trials) is not int or not attempts <= trials <= 256*attempts or
                        not 0 <= rejected <= trials-attempts or values["context_attempts"] != attempts or
                        values["context_refreshes"] != attempts or values["context_accepts"] != attempts or
                        values["context_assignments"] != (1 << min(4, len(packet_ids)))*(attempts+trials-rejected) or
                        values["context_label_changes"] > min(4, len(packet_ids))*attempts):
                        raise ValueError("cold-only slice candidate/refresh work differs")
                    continue
                if (values["context_attempts"] != attempts or values["context_refreshes"] != attempts or
                    rejected > attempts or values["context_accepts"] > attempts-rejected or
                    values["context_assignments"] != (1 << min(4, len(packet_ids)))* (2*attempts-rejected) or
                    values["context_label_changes"] > min(4, len(packet_ids))*attempts):
                    raise ValueError("cold-only context candidate/refresh work differs")
        if len(audit["swap_attempts"]) != replicas-1 or len(audit["swap_accepts"]) != replicas-1:
            raise ValueError("edge missing")
        for edge, (attempts, accepts) in enumerate(zip(audit["swap_attempts"], audit["swap_accepts"])):
            scheduled = (count+1-(edge % 2))//2 if request["exchanges"] else 0
            if attempts != scheduled or not 0 <= accepts <= attempts:
                raise ValueError("invalid swap counts")
        rows = raw["temperature_traces"][c]["rows"]
        if raw["temperature_traces"][c]["chain"] != c or len(rows) != count:
            raise ValueError("trace missing")
        walkers, phases, trips = list(range(replicas)), [1]+[0]*(replicas-1), [0]*replicas
        inferred_accepts, warm_accepts, warm_trips = [0]*(replicas-1), [0]*(replicas-1), [0]*replicas
        for i, row in enumerate(rows):
            if row["iteration"] != i or row["retained"] is not (i >= settings["warmup"]):
                raise ValueError("trace phase/order differs")
            if sorted(row["walker_by_replica"]) != list(range(replicas)) or len(row["node_by_replica"]) != replicas or row["cold_node"] != row["node_by_replica"][0]:
                raise ValueError("invalid replica/node mapping")
            expected_walkers = list(walkers)
            if request["exchanges"]:
                for edge in range(i % 2, replicas-1, 2):
                    if row["walker_by_replica"][edge:edge+2] == walkers[edge:edge+2][::-1]:
                        expected_walkers[edge:edge+2] = walkers[edge:edge+2][::-1]
                        inferred_accepts[edge] += 1
            if row["walker_by_replica"] != expected_walkers:
                raise ValueError("walker moved outside scheduled neighbour exchanges")
            walkers = expected_walkers
            for site, walker in enumerate(walkers):
                if site == 0:
                    trips[walker] += phases[walker] == 2
                    phases[walker] = 1
                elif site == replicas-1 and phases[walker] == 1:
                    phases[walker] = 2
            if i+1 == settings["warmup"]:
                warm_accepts, warm_trips = list(inferred_accepts), list(trips)
            likelihood_key = "untempered_log_evidence_by_replica" if collapsed else "untempered_log_likelihood_by_replica"
            if len(row["cold_state"]) != 15 or not all(finite(x) for x in row["cold_state"]) or len(row[likelihood_key]) != replicas or not all(finite(x) for x in row[likelihood_key]):
                raise ValueError("nonfinite/malformed trace")
            if not isinstance(row["cold_labels"], str) or not row["cold_labels"].isdigit() or int(row["cold_labels"]).bit_length() > len(raw["packet_ids"]):
                raise ValueError("invalid cold labels/responsibilities")
            if not collapsed:
                if len(row["cold_fault_probability"]) != len(raw["packet_ids"]) or not all(finite(x) and 0 <= x <= 1 for x in row["cold_fault_probability"]):
                    raise ValueError("invalid cold responsibilities")
            else:
                masks, covariance = row["labels_by_replica"], row["cold_motion_covariance"]
                if len(masks) != replicas or any(not isinstance(b, str) or not b.isdigit() or int(b).bit_length() > len(raw["packet_ids"]) for b in masks) or masks[0] != row["cold_labels"]:
                    raise ValueError("invalid full-state collapsed labels")
                if len(covariance) != 6 or any(len(v) != 6 or not all(finite(x) for x in v) for v in covariance) or any(covariance[a][a] < 0 for a in range(6)) or any(abs(covariance[a][b]-covariance[b][a]) > 1e-12 for a in range(6) for b in range(6)):
                    raise ValueError("invalid cold Gaussian conditional covariance")
                if len(row["cold_input_innovations"]) != raw["input_dimension"] or not all(finite(x) for x in row["cold_input_innovations"]):
                    raise ValueError("invalid original cold input coordinates")
        if inferred_accepts != audit["swap_accepts"] or warm_accepts != audit["warmup_swap_accepts"] or trips != audit["walker_round_trips"] or warm_trips != audit["warmup_walker_round_trips"]:
            raise ValueError("exchange/round-trip counters disagree with complete walker trace")
    means = [m["classical_split_rhat"] for m in raw["mean_diagnostics"]]
    cdfs = [m["classical_split_rhat"] for m in raw["cdf_diagnostics"]]
    return dict(computed=True, maximum_mean_rhat=max(means) if all(finite(x) for x in means) else None,
                maximum_cdf_rhat=max(cdfs) if all(finite(x) for x in cdfs) else None,
                nonfinite_rhat_diagnostics=sum(not finite(x) for x in means+cdfs),
                whole_ladder_target_evaluations=sum(a["target_evaluations"] for a in raw["audit"]),
                round_trips=sum(sum(a["walker_round_trips"]) for a in raw["audit"]))


def execute(request, settings, binary, directory, timeout):
    expected_packet_ids(request["profile"], request["steps"])
    collapsed = settings.get("bridge") == "collapsed"
    fault_width = settings.get("fault_width", 1)
    if type(fault_width) is not int or fault_width not in (1, 4) or (not collapsed and fault_width != 1):
        raise ValueError("invalid collapsed fault width")
    context_move = settings.get("context_move", "none")
    root_domain(settings.get("bridge", "mixture"), fault_width, context_move)
    args = [str(binary), "--sampler", "collapsed-temperature" if collapsed else "temperature-ess", "--seed", str(request["seed"]),
            "--chain-seed", request["chain_seed"], "--steps", str(request["steps"]),
            "--chains", str(settings["chains"]), "--warmup", str(settings["warmup"]),
            "--draws", str(settings["draws"]), "--node-period", "8",
            "--temperature-swaps", str(int(request["exchanges"])), "--coverage-diagnostic", "1"]
    if request["profile"] != "drift":
        args += ["--profile", request["profile"]]
    if not collapsed:
        args += ["--slice-trials", "256"]
    elif fault_width != 1:
        args += ["--collapsed-fault-width", str(fault_width)]
    if context_move != "none":
        args += ["--collapsed-context", context_move]
    if settings["smoke"] or settings.get("custom_ladder"):
        args += ["--temperature-ladder", ",".join(map(str, settings["beta"]))]
    start = time.monotonic()
    outcome = dict(id=request["id"], computed=False, args=args)
    stdout, stderr = directory/(request["id"]+".json"), directory/(request["id"]+".stderr")
    with stdout.open("x") as out, stderr.open("x") as err:
        try:
            child = subprocess.run(args, stdout=out, stderr=err, timeout=timeout, check=False)
            outcome["returncode"] = child.returncode
        except subprocess.TimeoutExpired:
            outcome["timeout"] = True
        except OSError as error:
            outcome["launch_error"] = str(error)
    outcome["wall_s"] = time.monotonic()-start
    try:
        if outcome.get("returncode") != 0:
            raise ValueError("child failed/timeout")
        outcome.update(validate(read_json(stdout), request, settings))
    except (ValueError, KeyError, TypeError, OSError) as error:
        outcome["validation_error"] = str(error)
    return outcome


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--base-seed", type=int, default=20261018)
    parser.add_argument("--jobs", type=int, choices=[1, 2], default=2)
    parser.add_argument("--timeout", type=int, default=600)
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--bridge", choices=["mixture", "collapsed"], default="mixture",
                        help="different explicit hot targets, with the same original cold law")
    parser.add_argument("--fault-width", type=int, choices=[1, 4], default=1,
                        help="test-local collapsed label heatbath; width four requires --bridge collapsed")
    parser.add_argument("--context-move", choices=["none", "fixed", "marginal", "fixed-slice", "marginal-slice"], default="none",
                        help="cold-only matched control or marginalized input/block move; grouped collapsed bridge only")
    args = parser.parse_args()
    try:
        if not 1 <= args.timeout <= 600:
            raise ValueError("timeout must be 1..600 seconds")
        binary = args.binary.resolve(strict=True)
        settings = dict(chains=2 if args.smoke else 4, warmup=16 if args.smoke else 512,
                        draws=64 if args.smoke else 1024, smoke=args.smoke,
                        beta=[1., .5, .125, 0.] if args.smoke else [math.exp2(-.5*r) for r in range(15)]+[0.])
        if args.bridge == "collapsed":
            settings["bridge"] = "collapsed"
        if args.fault_width != 1:
            settings["fault_width"] = args.fault_width
        if args.context_move != "none":
            settings["context_move"] = args.context_move
        requested = request_plan(args.base_seed, args.smoke, args.bridge, args.fault_width, args.context_move)
        audit = audit_plan(requested, settings)
        args.output_dir.mkdir(parents=True, exist_ok=False)
        execution_binary = args.output_dir.resolve()/"screen-binary"
        repo = Path(__file__).resolve().parents[2]
        sources = ["hexapod-server/tests/support/relative_navigation_temperature_bridge.hpp",
                   "hexapod-server/tests/support/relative_navigation_joint_marginal.hpp",
                   "hexapod-server/tests/test_relative_navigation_conditional_blocks.cpp",
                   "hexapod-server/tools/run_relative_navigation_coverage_pilot.py",
                   "docs/STATE_ESTIMATION_FUSION_CAMPAIGN.md", "hexapod-server/README.md"]
        if args.bridge == "collapsed":
            sources = sorted(set(sources + [str(p.relative_to(repo)) for p in (repo/"hexapod-server/tests/support").glob("relative_navigation*")] + ["hexapod-server/CMakeLists.txt"]))
        manifest = dict(schema_version=1, binary=str(binary), execution_binary=str(execution_binary), binary_sha256=sha256(binary),
                        runner_sha256=sha256(Path(__file__)), settings=settings, requests=requested,
                        stream_audit=audit, requested_denominator=4, jobs=args.jobs, timeout_s=args.timeout,
                        no_automatic_retries=True, all_authority_qualifications=False,
                        source_sha256={p: sha256(repo/p) for p in sources},
                        tree_revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip())
        write_json(args.output_dir/"manifest.json", manifest)
        shutil.copy2(binary, args.output_dir/"screen-binary")
        if sha256(execution_binary) != manifest["binary_sha256"]:
            raise ValueError("binary changed during snapshot; no experiment launched")
        shutil.copy2(Path(__file__), args.output_dir/Path(__file__).name)
        for p in sources:
            target = args.output_dir/"source"/p
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(repo/p, target)
        outcomes = []
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            futures = [pool.submit(execute, r, settings, execution_binary, args.output_dir, args.timeout) for r in requested]
            for future in concurrent.futures.as_completed(futures):
                result = future.result();outcomes.append(result)
                write_json(args.output_dir/f"outcome-{result['id']}.json", result)
                print(result, flush=True)
        complete = all(r["computed"] for r in outcomes)
        write_json(args.output_dir/"outcomes.json", dict(requested=4, computed=sum(r["computed"] for r in outcomes),
                   all_computed=complete, outcomes=outcomes, mixing_qualified=False, confidence_qualified=False))
        return 0 if complete else 1
    except (ValueError, OSError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
