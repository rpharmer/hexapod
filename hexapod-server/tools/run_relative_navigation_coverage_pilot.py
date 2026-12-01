#!/usr/bin/env python3
"""Offline orchestration only; all model/sampling/coverage calculations are C++.

Every request is written before execution. Repeats compare numerical stability;
they never increase the number of independent generated coverage histories.
"""
import argparse
import concurrent.futures
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time

MASK64 = 2**64-1
SPLITMIX_INCREMENT = 0x9e3779b97f4a7c15
CHAIN_STRIDE = 0x7a1f
RESERVED_BITS = 2**32


def expanded_rng_seeds(root):
    """Exact uint64 arithmetic used by the unchanged C++ four-chain CLI."""
    initial = root ^ 0x71921
    return dict(sampling=[str((root+c*CHAIN_STRIDE)&MASK64) for c in range(4)],
                initial=[str((initial+c)&MASK64) for c in range(4)],
                pilot_sampling=[str(((root ^ SPLITMIX_INCREMENT)+c*CHAIN_STRIDE)&MASK64) for c in range(4)],
                pilot_initial=[str(((initial ^ 0x6c39a71)+c)&MASK64) for c in range(4)])


def audit_seed_plan(requested):
    """No shared or nearby SplitMix states except declared paired methods/data.

    Invert SplitMix's odd state increment to locate seeds on its uint64 cycle.
    Reserve 2^32 outputs for every role: far above the C++ CLI's bounded initial,
    pilot and sampling consumption (<=16384 scans, <8192 bit draws per scan).
    This is a finite stream-separation audit, not a proof of statistical iid.
    """
    inverse = pow(SPLITMIX_INCREMENT, -1, 2**64)
    positions = []
    histories, runs = {}, {}
    for request in requested:
        h, r = request["history"], request["repeat"]
        data_seed = request["seed"]
        if h not in histories:
            histories[h] = data_seed
            for role, xor in (("truth", 0), ("camera", 0x189235783A672C11),
                              ("drift", 0x47A25F1951296721), ("PIT", 0x733A02F99C1421)):
                positions.append((((data_seed ^ xor)*inverse)&MASK64, f"h{h}:{role}"))
        elif histories[h] != data_seed:
            raise ValueError("inconsistent data seed for history")
        root = int(request["chain_seed"])
        if (h, r) in runs:
            if runs[(h, r)] != root:
                raise ValueError("paired methods must share the declared root")
            continue
        runs[(h, r)] = root
        for role, seeds in expanded_rng_seeds(root).items():
            for c, seed in enumerate(seeds):
                positions.append(((int(seed)*inverse)&MASK64, f"h{h}:r{r}:{role}:c{c}"))
    positions.sort()
    minimum = 2**64
    for i, (position, name) in enumerate(positions):
        other, other_name = positions[(i+1) % len(positions)]
        gap = (other-position) % 2**64
        if gap < RESERVED_BITS:
            raise ValueError(f"overlapping RNG streams: {name} / {other_name}; cycle gap {gap}")
        minimum = min(minimum, gap)
    return dict(version=2, root_algorithm="SHA256(hexapod-coverage-streams-v2:base:history:repeat), first 8 bytes little-endian",
                expanded_roles="exact C++ initial/sampling/pilot initial/pilot sampling plus original truth/camera/drift/PIT",
                unique_reserved_streams=len(positions), reserved_bit_draws_per_stream=str(RESERVED_BITS),
                minimum_cycle_gap=str(minimum), paired_method_streams_shared_intentionally=True,
                finite_stream_separation_not_statistical_independence_certificate=True)

def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path, value):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, allow_nan=False, indent=2)
        stream.write("\n")


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate JSON key: " + key)
        result[key] = value
    return result


def read_json(path):
    def invalid(value):
        raise ValueError("nonfinite JSON number: " + value)
    def number(value):
        parsed = float(value)
        if not math.isfinite(parsed):
            raise ValueError("overflowing JSON number: " + value)
        return parsed
    return json.loads(path.read_text(encoding="utf-8"),
                      object_pairs_hook=unique_object, parse_constant=invalid, parse_float=number)


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def requests(histories, repeats, base_seed, schemes=("global", "aligned")):
    if not histories or len(histories) > 128 or repeats not in (1, 2, 3):
        raise ValueError("require 1..128 histories and 1..3 repeats")
    if not schemes or len(set(schemes)) != len(schemes) or any(s not in ("global", "aligned") for s in schemes):
        raise ValueError("require distinct global/aligned schemes")
    if len({seed for _, seed in histories}) != len(histories):
        raise ValueError("each generated history must have a distinct data seed")
    result = []
    for h, (profile, seed) in enumerate(histories):
        if profile not in ("drift", "missing") or not 0 <= seed < 2**64:
            raise ValueError("invalid profile or uint64 data seed")
        for repeat in range(repeats):
            if not 0 <= base_seed < 2**64:
                raise ValueError("sampling base seed outside uint64")
            domain = f"hexapod-coverage-streams-v2:{base_seed}:{h}:{repeat}".encode("ascii")
            chain_seed = int.from_bytes(hashlib.sha256(domain).digest()[:8], "little")
            for scheme in schemes:
                result.append(dict(id=f"h{h}-{profile}-{seed}-r{repeat}-{scheme}",
                                   history=h, profile=profile, seed=seed,
                                   repeat=repeat, scheme=scheme, chain_seed=str(chain_seed)))
    audit_seed_plan(result)
    return result


def history_list(explicit=None, count=None, seed=None, profile=None):
    if count is not None:
        if explicit is not None or not 1 <= count <= 128 or seed is None or profile not in ("drift", "missing") or not 0 <= seed <= 2**64-count:
            raise ValueError("range requires --history-count 1..128, --seed, --profile, and no --histories")
        return [(profile, seed+i) for i in range(count)]
    if seed is not None or profile is not None:
        raise ValueError("--seed/--profile require --history-count")
    text = explicit if explicit is not None else "drift:990903,drift:990904,missing:990905,missing:990906"
    return [(p, int(s)) for p, s in (part.split(":") for part in text.split(","))]


def binomial_lower(successes, total, probability=.95):
    """Original one-sided P(K<=k | p=.95), evaluated without tail underflow."""
    if not 0 <= successes <= total or not total or not 0 < probability < 1:
        raise ValueError("invalid binomial arguments")
    if successes == total:
        return 1.
    logs = [math.lgamma(total+1)-math.lgamma(k+1)-math.lgamma(total-k+1)
            + k*math.log(probability)+(total-k)*math.log1p(-probability)
            for k in range(successes+1)]
    maximum = max(logs)
    return min(1., math.exp(maximum)*sum(math.exp(x-maximum) for x in logs))


def pit_ks(values):
    if not values:
        return None
    values = sorted(values)
    if any(not finite(v) or not 0 <= v <= 1 for v in values):
        raise ValueError("invalid PIT values")
    return max(max(abs(v-i/len(values)), abs((i+1)/len(values)-v)) for i, v in enumerate(values))


def validate_coverage(data):
    """Shared original uncertainty-report contract; no statistical promotion."""
    diagnostic = data["coverage_diagnostic"]
    if diagnostic["computed"] is not True or diagnostic["MC_error_or_coverage_qualified"] is not False or len(diagnostic["axes"]) != 15:
        raise ValueError("invalid coverage diagnostic")
    if type(diagnostic["joint_bonferroni_covered"]) is not bool or len(data["state_names"]) != 15:
        raise ValueError("invalid joint event/state dimension")
    for i, axis in enumerate(diagnostic["axes"]):
        if axis["name"] != data["state_names"][i] or type(axis["covered"]) is not bool:
            raise ValueError("axis mapping/coverage mismatch")
        for key in ("truth", "lower_025", "upper_975", "cdf_left", "cdf_right", "pit_uniform", "randomized_pit"):
            if not finite(axis[key]):
                raise ValueError("nonfinite coverage value")
        if not 0 <= axis["cdf_left"] <= axis["cdf_right"] <= 1 or not 0 <= axis["pit_uniform"] <= 1:
            raise ValueError("invalid CDF/auxiliary uniform")
        if axis["lower_025"] > axis["upper_975"] or axis["covered"] != (axis["lower_025"] <= axis["truth"] <= axis["upper_975"]):
            raise ValueError("quantile event differs")
        expected_pit = axis["cdf_left"]+axis["pit_uniform"]*(axis["cdf_right"]-axis["cdf_left"])
        if abs(axis["randomized_pit"]-expected_pit) > 1e-14:
            raise ValueError("randomized PIT differs")
        for key in ("left_metric", "right_metric", "pit_metric"):
            value = axis[key]["batch_mean_mc_se_diagnostic"]
            if not finite(value) or value < 0:
                raise ValueError("unavailable Monte Carlo diagnostic")
    return diagnostic


def validate(data, request, settings):
    for key, value in (("schema_version", 5), ("profile", request["profile"]),
                       ("seed", request["seed"]), ("input_scheme", request["scheme"]),
                       ("chain_seed_override", request["chain_seed"]),
                       ("steps", settings["steps"]), ("chains", 4),
                       ("draws_per_chain", settings["draws"]),
                       ("warmup_per_chain", settings["warmup"]),
                       ("input_pcn_step", .8), ("node_update_period", 8),
                       ("collapsed_label_updates", 4), ("collapsed_label_width", 1),
                       ("input_moves_per_scan", 1)):
        if data.get(key) != value:
            raise ValueError("request/output mismatch: " + key)
    if data.get("computed") is not True or data.get("failures") != []:
        raise ValueError("uncomputed or failed requested chain")
    for flag in ("mixing_qualified", "confidence_qualified", "control_qualified",
                 "deadline_qualified", "importance_weights", "hypothesis_pruning"):
        if data.get(flag) is not False:
            raise ValueError("unexpected authority/target flag: " + flag)
    pilot = data["input_metric_pilot"]
    if pilot["draws_per_chain"] != settings["pilot_draws"] or pilot["warmup_per_chain"] != settings["pilot_warmup"] or pilot["samples"] != 4*settings["pilot_draws"]:
        raise ValueError("pilot budget mismatch")
    if data.get("pilot_control_not_applied") is not (request["scheme"] == "global"):
        raise ValueError("pilot control differs")
    if not isinstance(data.get("stimulus_fnv1a64"), str) or not data["stimulus_fnv1a64"].isdigit():
        raise ValueError("missing fixture fingerprint")
    expected = settings["draws"]+settings["warmup"]
    if len(data["audit"]) != 4:
        raise ValueError("missing chain audit")
    for audit in data["audit"]:
        if audit["retained"] != settings["draws"] or audit["input_attempts"] != expected:
            raise ValueError("sampling budget mismatch")
    expanded = expanded_rng_seeds(int(request["chain_seed"]))
    for field, role, audits in (("sampling_rng_seed", "sampling", data["audit"]),
                               ("initial_rng_seed", "initial", data["audit"]),
                               ("sampling_rng_seed", "pilot_sampling", pilot["audit"]),
                               ("initial_rng_seed", "pilot_initial", pilot["audit"])):
        if len(audits) != 4 or [a[field] for a in audits] != expanded[role]:
            raise ValueError("expanded C++ RNG seed mismatch: " + role)
    validate_coverage(data)
    return data


def compare(a, b, label):
    result = dict(comparison=label, available=False)
    if a["status"] != "computed" or b["status"] != "computed":
        result["reason"] = "one_or_both_requested_runs_unavailable"
        return result
    x, y = a["data"], b["data"]
    xa, ya = x["coverage_diagnostic"]["axes"], y["coverage_diagnostic"]["axes"]
    if x["stimulus_fnv1a64"] != y["stimulus_fnv1a64"] or any((p["truth"], p["pit_uniform"]) != (q["truth"], q["pit_uniform"]) for p, q in zip(xa, ya)):
        result["reason"] = "fixture_truth_or_PIT_randomizer_mismatch"
        return result
    differences = []
    for p, q in zip(xa, ya):
        se = math.hypot(p["pit_metric"]["batch_mean_mc_se_diagnostic"], q["pit_metric"]["batch_mean_mc_se_diagnostic"])
        delta = abs(p["randomized_pit"]-q["randomized_pit"])
        differences.append(dict(name=p["name"], coverage_flip=p["covered"] != q["covered"],
                                pit_absolute_delta=delta,
                                pit_delta_in_combined_batch_SE=delta/se if se else None,
                                zero_MC_error_does_not_certify_equality=se == 0))
    result.update(available=True, axes=differences,
                  coverage_flip_axes=[p["name"] for p in differences if p["coverage_flip"]],
                  joint_event_flip=x["coverage_diagnostic"]["joint_bonferroni_covered"] != y["coverage_diagnostic"]["joint_bonferroni_covered"],
                  combined_SE_assumes_independence=label == "independent_repeat")
    if label == "paired_methods":
        # Common random streams can correlate method estimates. The combined
        # SE is descriptive only, not an independent two-sample test.
        fields = ("input_data_fnv1a64", "pilot_mean", "proposal_metric_standard_input_coordinates", "audit")
        result["identical_pilot"] = all(x["input_metric_pilot"][key] == y["input_metric_pilot"][key] for key in fields)
    return result


def aggregate(requested, outcomes):
    indexed = {item["request"]["id"]: item for item in outcomes}
    if len(indexed) != len(outcomes) or set(indexed) != {item["id"] for item in requested}:
        raise ValueError("missing/duplicate outcome; cannot shrink requested denominator")
    records = [indexed[item["id"]] for item in requested]
    groups = []
    for scheme in dict.fromkeys(item["scheme"] for item in requested):
        for repeat in sorted({item["repeat"] for item in requested}):
            selected = [o for o in records if o["request"]["scheme"] == scheme and o["request"]["repeat"] == repeat]
            good = [o["data"]["coverage_diagnostic"] for o in selected if o["status"] == "computed"]
            n, missing = len(selected), len(selected)-len(good)
            # SAME risk allocation as the original C++ screen, not a looser
            # threshold chosen for the endpoint/profile count in this report.
            alpha = .01/(31*3*2)
            dkw = math.sqrt(math.log(2*31*3*2/.01)/(2*n))
            eligible = n >= 128 and len({o["request"]["profile"] for o in selected}) == 1
            axes = []
            for i in range(15):
                covered = sum(d["axes"][i]["covered"] for d in good)
                ks = pit_ks([d["axes"][i]["randomized_pit"] for d in good])
                axes.append(dict(axis=i, point_estimate_covered=covered, requested_histories=n,
                                 available_histories=len(good), unavailable_histories=missing,
                                 coverage_including_unavailable_bounds=[covered/n, (covered+missing)/n],
                                 exact_binomial_lower_p=binomial_lower(covered, n),
                                 PIT_KS_available_only_diagnostic=ks,
                                 tail_screen_counts={key: sum(d["axes"][i]["tail_screen_diagnostic"] == key for d in good) for key in
                                                    ("inside_3_batch_SE", "outside_3_batch_SE", "boundary_within_3_batch_SE", "constant_cdf_unassessed", "mc_error_unavailable")}))
            joint = sum(d["joint_bonferroni_covered"] for d in good)
            statistical = missing == 0 and binomial_lower(joint, n) > alpha and all(
                a["exact_binomial_lower_p"] > alpha and a["PIT_KS_available_only_diagnostic"] <= dkw for a in axes)
            groups.append(dict(scheme=scheme, repeat=repeat, requested_histories=n,
                               available_histories=len(good), axes=axes,
                               joint_point_estimate_covered=joint,
                               joint_exact_binomial_lower_p=binomial_lower(joint, n),
                               original_family_alpha=.01, original_checks=31*3*2,
                               original_binomial_per_check_alpha=alpha, original_DKW_bound=dkw,
                               original_screen_cohort_size_and_profile_eligible=eligible,
                               point_estimate_original_statistical_screen_passed=statistical if eligible else None,
                               MC_error_and_coverage_qualified=False))
    comparisons = []
    for h in sorted({item["history"] for item in requested}):
        by = {(o["request"]["scheme"], o["request"]["repeat"]): o for o in records if o["request"]["history"] == h}
        for scheme in dict.fromkeys(s for s, _ in by):
            for repeat in range(1, max(r for _, r in by)+1):
                comparisons.append(dict(history=h, scheme=scheme, repeat=repeat,
                                        **compare(by[(scheme, 0)], by[(scheme, repeat)], "independent_repeat")))
        if {s for s, _ in by} == {"global", "aligned"}:
            for repeat in range(max(r for _, r in by)+1):
                comparisons.append(dict(history=h, repeat=repeat,
                                        **compare(by[("global", repeat)], by[("aligned", repeat)], "paired_methods")))
    return dict(requested_runs=len(requested), computed_runs=sum(o["status"] == "computed" for o in records),
                generated_histories=len({item["history"] for item in requested}),
                repeats_not_independent_coverage_trials=True, groups=groups, comparisons=comparisons,
                coverage_or_mixing_or_physical_or_deadline_qualified=False)


def public_outcome(outcome):
    result = {key: value for key, value in outcome.items() if key != "data"}
    if "data" in outcome:
        data = outcome["data"]
        result["coverage_diagnostic"] = data["coverage_diagnostic"]
        result["state_names"] = data["state_names"]
        result["diagnostics"] = {}
        for key in ("mean_diagnostics", "node_diagnostics", "label_diagnostics", "cdf_diagnostics"):
            values = data[key]
            finite_values = [v["classical_split_rhat"] for v in values if v["split_rhat_finite"]]
            result["diagnostics"][key] = dict(max_finite_rhat=max(finite_values, default=None),
                                             nonfinite_rhat=sum(not v["split_rhat_finite"] for v in values),
                                             constant_estimators=sum(v["constant_estimator"] for v in values))
    return result


def execute(request, settings, binary, binary_hash, directory, timeout):
    name = request["id"]
    command = [str(binary), "--steps", str(settings["steps"]), "--draws", str(settings["draws"]),
               "--warmup", str(settings["warmup"]), "--chains", "4", "--input-step", "0.8",
               "--collapsed-label-updates", "4", "--input-scheme", request["scheme"],
               "--pilot-draws", str(settings["pilot_draws"]), "--pilot-warmup", str(settings["pilot_warmup"]),
               "--seed", str(request["seed"]), "--profile", request["profile"],
               "--chain-seed", request["chain_seed"], "--coverage-diagnostic", "1"]
    result = dict(request=request, command=command, status="unavailable", stdout=name+".json", stderr=name+".stderr")
    start = time.monotonic()
    try:
        if sha256(binary) != binary_hash:
            raise ValueError("binary changed before request")
        with (directory/result["stdout"]).open("x") as out, (directory/result["stderr"]).open("x") as err:
            completed = subprocess.run(command, stdout=out, stderr=err, stdin=subprocess.DEVNULL,
                                       timeout=timeout, check=False)
        result["exit_code"] = completed.returncode
        if completed.returncode:
            raise ValueError("sampler nonzero exit")
        if sha256(binary) != binary_hash:
            raise ValueError("binary changed during request")
        result["data"] = validate(read_json(directory/result["stdout"]), request, settings)
        result["status"] = "computed"
    except (ValueError, KeyError, TypeError, IndexError, OSError, subprocess.TimeoutExpired) as error:
        result["reason"] = str(error)
    result["elapsed_s"] = time.monotonic()-start
    if (directory/result["stdout"]).exists():
        result["stdout_sha256"] = sha256(directory/result["stdout"])
    print(json.dumps(dict(id=name, status=result["status"], elapsed_s=result["elapsed_s"])), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True, help="new directory, never overwritten")
    parser.add_argument("--histories", help="explicit profile:seed list; default is the original four-history pilot")
    parser.add_argument("--history-count", type=int, help="1..128 consecutive histories; requires --seed/--profile")
    parser.add_argument("--seed", type=int)
    parser.add_argument("--profile", choices=("drift", "missing"))
    parser.add_argument("--schemes", default="global,aligned", help="global, aligned, or global,aligned")
    parser.add_argument("--repeats", type=int, choices=(1, 2, 3), default=2)
    parser.add_argument("--chain-seed", type=int, default=881911)
    parser.add_argument("--steps", type=int, default=64)
    parser.add_argument("--draws", type=int, default=1024)
    parser.add_argument("--warmup", type=int, default=512)
    parser.add_argument("--pilot-draws", type=int, default=128)
    parser.add_argument("--pilot-warmup", type=int, default=128)
    parser.add_argument("--jobs", type=int, choices=(1, 2, 3), default=2)
    parser.add_argument("--timeout-s", type=int, default=600)
    args = parser.parse_args()
    try:
        if not 4 <= args.steps <= 64 or args.steps % 2 or not 64 <= args.draws <= 8192 or args.draws & (args.draws-1) or not 0 <= args.warmup <= 8192:
            raise ValueError("invalid sampling budget")
        if not 64 <= args.pilot_draws <= 1024 or args.pilot_draws & (args.pilot_draws-1) or not 0 <= args.pilot_warmup <= 2048 or not 1 <= args.timeout_s <= 3600:
            raise ValueError("invalid pilot/timeout budget")
        histories = history_list(args.histories, args.history_count, args.seed, args.profile)
        requested = requests(histories, args.repeats, args.chain_seed, tuple(args.schemes.split(",")))
        binary = args.binary.resolve(strict=True)
        binary_hash = sha256(binary)
        settings = dict(steps=args.steps, draws=args.draws, warmup=args.warmup,
                        pilot_draws=args.pilot_draws, pilot_warmup=args.pilot_warmup)
        args.output_dir.mkdir()  # fail if it already exists, even if empty
        manifest = dict(schema_version=1, diagnostic_only=True, binary=str(binary), binary_sha256=binary_hash,
                        runner_sha256=sha256(Path(__file__)), settings=settings, requests=requested,
                        timeout_s=args.timeout_s, jobs=args.jobs, automatic_retry=False,
                        seed_plan=audit_seed_plan(requested),
                        original_statistical_screens_not_MC_certificates=True)
        write_json(args.output_dir/"manifest.json", manifest)
        outcomes = []
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            pending = [pool.submit(execute, r, settings, binary, binary_hash, args.output_dir, args.timeout_s) for r in requested]
            for future in concurrent.futures.as_completed(pending):
                outcome = future.result()
                outcomes.append(outcome)
                # Independent outcome ledger survives interruption; no implicit resume.
                write_json(args.output_dir/(outcome["request"]["id"]+".outcome.json"), public_outcome(outcome))
        report = dict(schema_version=1, manifest=manifest, summary=aggregate(requested, outcomes),
                      outcomes=[public_outcome(o) for o in sorted(outcomes, key=lambda o: o["request"]["id"])])
        write_json(args.output_dir/"report.json", report)
        print(json.dumps(dict(report=str(args.output_dir/"report.json"),
                              computed=report["summary"]["computed_runs"], requested=len(requested))), flush=True)
        return 0 if report["summary"]["computed_runs"] == len(requested) else 1
    except (ValueError, OSError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
