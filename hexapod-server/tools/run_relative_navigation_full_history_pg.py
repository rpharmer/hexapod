#!/usr/bin/env python3
"""Fixed offline whole-history particle-Gibbs pilot; no production authority."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, value):
    with path.open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def close(a, b):
    assert math.isfinite(a) and math.isfinite(b) and abs(a-b) <= 2e-11*(1+abs(b)), (a, b)


def validate_result(raw, source, ancestor_sampling=False):
    assert raw["computed"] and raw["case"] == "full_history_particle_gibbs_original_law"
    assert raw["target"] == "original_Gaussian_input_prior_and_all_original_revisable_labels_with_original_domain_indicator"
    assert raw["ancestor_sampling"] is ancestor_sampling
    for flag in ("historical_PF_normalizers_reused", "mixing_qualified", "confidence_qualified",
                 "control_qualified", "deadline_qualified", "held_out_opened", "production_connected"):
        assert raw[flag] is False, flag
    for key in ("steps", "profile", "seed", "packet_ids", "stimulus_fnv1a64"):
        assert raw[key] == source[key], key
    assert raw["chains"] == len(raw["traces"]) == 4 and len(raw["axes"]) == 15
    draws, warmup = raw["draws_per_chain"], raw["warmup_per_chain"]
    assert 64 <= draws <= 8192 and 0 <= warmup <= 8192 and 2 <= raw["particles"] <= 256
    dimension = len(source["temperature_traces"][0]["rows"][-1]["cold_input_innovations"])
    retained = []
    for c, chain in enumerate(raw["traces"]):
        assert chain["chain"] == c and len(chain["rows"]) == warmup+draws
        for i, row in enumerate(chain["rows"]):
            assert row["iteration"] == i and row["retained"] is (i >= warmup)
            assert 0 <= row["model"] < 6 and len(row["input_innovations"]) == dimension
            assert all(math.isfinite(v) for v in row["input_innovations"])
            assert isinstance(row["labels"], str) and str(int(row["labels"])) == row["labels"]
            assert 0 <= int(row["labels"]) < 1 << len(raw["packet_ids"])
            assert len(row["model_probability"]) == 6 and all(0 <= p <= 1+1e-12 for p in row["model_probability"])
            close(sum(row["model_probability"]), 1)
            assert len(row["mean"]) == 15 and len(row["motion_covariance"]) == 6
            assert all(math.isfinite(v) for v in row["mean"]) and math.isfinite(row["log_likelihood"])
            for j in range(6):
                assert len(row["motion_covariance"][j]) == 6 and row["motion_covariance"][j][j] >= 0
                for k in range(6):
                    close(row["motion_covariance"][j][k], row["motion_covariance"][k][j])
            if i >= warmup:
                retained.append(row)
    total = len(retained)
    assert total == 4*draws
    means = [math.fsum(r["mean"][i] for r in retained)/total for i in range(15)]
    covariance = [[math.fsum((r["mean"][i]-means[i])*(r["mean"][j]-means[j]) +
                            (r["motion_covariance"][i][j] if i < 6 and j < 6 else 0.)
                            for r in retained)/total for j in range(15)] for i in range(15)]
    assert len(raw["mean"]) == len(raw["covariance"]) == 15 and len(raw["node_probability"]) == 6
    for i in range(15):
        close(raw["mean"][i], means[i])
        assert len(raw["covariance"][i]) == 15
        for j in range(15):
            close(raw["covariance"][i][j], covariance[i][j])
    for model in range(6):
        close(raw["node_probability"][model], sum(r["model"] == model for r in retained)/total)
    assert len(raw["label_probability"]) == len(raw["packet_ids"])
    for bit in range(len(raw["packet_ids"])):
        close(raw["label_probability"][bit], sum((int(r["labels"]) >> bit) & 1 for r in retained)/total)
    max_mean, max_cdf = 0., 0.
    for i, axis in enumerate(raw["axes"]):
        assert axis["axis"] == source["state_names"][i]
        truth = source["coverage_diagnostic"]["axes"][i]["truth"]

        def cdf(inclusive):
            def point(row):
                mean = row["mean"][i]
                variance = row["motion_covariance"][i][i] if i < 6 else 0.
                return .5*math.erfc((mean-truth)/math.sqrt(2*variance)) if variance > 0 else float(mean <= truth if inclusive else mean < truth)
            return math.fsum(point(row) for row in retained)/total

        left, right = cdf(False), cdf(True)
        close(axis["mean"], means[i]); close(axis["variance"], covariance[i][i])
        close(axis["cdf_left_at_truth"], left); close(axis["cdf_at_truth"], right)
        assert 0 <= left <= right <= 1+1e-12
        delta = abs(means[i]-source["mean"][i]); scale = math.sqrt(source["covariance"][i][i])
        assert scale > 0 or delta == 0
        normalized = delta/scale if scale else 0.
        error = max(abs(left-source["cdf_left_at_truth"][i]), abs(right-source["cdf_at_truth"][i]))
        close(axis["mean_difference_over_frozen_reference_SD"], normalized); close(axis["CDF_difference"], error)
        max_mean, max_cdf = max(max_mean, normalized), max(max_cdf, error)
    close(raw["maximum_mean_difference_over_frozen_reference_SD"], max_mean)
    close(raw["maximum_truth_CDF_difference"], max_cdf)
    assert raw["unchanged_short_point_screen_pass"] is (raw["maximum_mean_difference_over_frozen_reference_SD"] <= .25 and raw["maximum_truth_CDF_difference"] <= .05)
    return dict(retained_rows_reconstructed=total, full_covariance_checked=True, both_CDF_limits_checked=True,
                maximum_mean_difference_over_frozen_reference_SD=max_mean, maximum_truth_CDF_difference=max_cdf,
                reference_qualified=False, confidence_qualified=False)


def self_test():
    source = dict(steps=4, profile="drift", seed=1, packet_ids=[1, 2], stimulus_fnv1a64="1", state_names=[str(i) for i in range(15)],
                  mean=[0.]*15, covariance=[[float(i == j) for j in range(15)] for i in range(15)],
                  cdf_left_at_truth=[0.]*15, cdf_at_truth=[1.]*15,
                  coverage_diagnostic=dict(axes=[dict(truth=0.) for _ in range(15)]),
                  temperature_traces=[dict(rows=[dict(cold_input_innovations=[0.])])])
    raw = {k: source[k] for k in ("steps", "profile", "seed", "packet_ids", "stimulus_fnv1a64")}
    raw.update(computed=True, case="full_history_particle_gibbs_original_law", target="original_Gaussian_input_prior_and_all_original_revisable_labels_with_original_domain_indicator",
               chains=4, draws_per_chain=64, warmup_per_chain=1, particles=2, traces=[], mean=[0.]*15,
               covariance=[[0.]*15 for _ in range(15)], node_probability=[.25, 0., .25, .25, 0., .25], label_probability=[0., 0.],
               maximum_mean_difference_over_frozen_reference_SD=0., maximum_truth_CDF_difference=0., unchanged_short_point_screen_pass=True)
    for flag in ("ancestor_sampling", "historical_PF_normalizers_reused", "mixing_qualified", "confidence_qualified", "control_qualified", "deadline_qualified", "held_out_opened", "production_connected"):
        raw[flag] = False
    for c, model in enumerate((0, 2, 3, 5)):
        rows = [dict(iteration=i, retained=i >= 1, model=model, labels="0", input_innovations=[0.], mean=[0.]*15,
                     motion_covariance=[[0.]*6 for _ in range(6)], log_likelihood=0., model_probability=[float(j == model) for j in range(6)]) for i in range(65)]
        raw["traces"].append(dict(chain=c, rows=rows))
    raw["axes"] = [dict(axis=str(i), mean=0., variance=0., cdf_left_at_truth=0., cdf_at_truth=1.,
                       mean_difference_over_frozen_reference_SD=0., CDF_difference=0.) for i in range(15)]
    validate_result(raw, source)
    for case in range(5):
        wrong = copy.deepcopy(raw)
        if case == 0: wrong["mean"][0] = .01
        if case == 1: wrong["traces"][0]["rows"][1]["retained"] = False
        if case == 2: wrong["traces"][0]["rows"][1]["model_probability"].pop()
        if case == 3: wrong["axes"][7]["cdf_at_truth"] = 0.
        if case == 4: wrong["production_connected"] = True
        rejected = False
        try: validate_result(wrong, source)
        except AssertionError: rejected = True
        assert rejected, case
    ancestor = copy.deepcopy(raw); ancestor["ancestor_sampling"] = True
    validate_result(ancestor, source, True)
    rejected = False
    try: validate_result(ancestor, source)
    except AssertionError: rejected = True
    assert rejected
    print(json.dumps(dict(passed=True, controls=8, sampling_performed=False)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--ancestor-sampling", action="store_true", help="Separate full-future PGAS pilot; ordinary PG remains default")
    parser.add_argument("--source", type=Path)
    parser.add_argument("--build-dir", type=Path)
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    if args.self_test:
        assert args.source is None and args.build_dir is None and args.output_dir is None and not args.ancestor_sampling
        self_test(); return
    if args.source is None or args.build_dir is None or args.output_dir is None:
        parser.error("--source, --build-dir and --output-dir are required")
    source_path, build_dir, output = args.source.resolve(), args.build_dir.resolve(), args.output_dir.resolve()
    source = json.loads(source_path.read_text())
    assert sha(source_path) == "6b5b2306b85c76b27c68853d25209042c44d6660eb5b66bc181f34152606dc0a", "v1 pilot is bound to the predeclared h1 f16 source"
    build = json.loads((build_dir/"build-record.json").read_text())
    assert build["all_passed"] and build["original_model_source_matches"]
    binary = build_dir/"release/full-history-pg"
    release = next(r for r in build["results"] if r["mode"] == "release")
    assert sha(binary) == release["binary_sha256"] and sha(build_dir/"source.tar.xz") == build["source_archive_sha256"]
    output.mkdir(parents=True, exist_ok=False)
    domain = b"hexapod-full-history-pgas-pilot-v1:20261020" if args.ancestor_sampling else b"hexapod-full-history-pg-pilot-v1:20261020"
    root = int.from_bytes(hashlib.sha256(domain).digest()[:8], "little")
    command = [str(binary), "--source", str(source_path), "--particles", "32", "--draws", "1024", "--warmup", "256", "--root", str(root)]
    if args.ancestor_sampling:
        command.append("--ancestor-sampling")
    manifest = dict(schema_version=1, frozen_before_execution=True, source_sha256=sha(source_path), binary_sha256=sha(binary),
                    build_record_sha256=sha(build_dir/"build-record.json"), source_archive_sha256=sha(build_dir/"source.tar.xz"),
                    runner_sha256=sha(Path(__file__).resolve()), command=command, denominator=1, root=str(root),
                    ancestor_sampling=args.ancestor_sampling, automatic_retries=False, reference_qualified=False, deadline_qualified=False, production_changed=False, held_out_opened=False)
    write(output/"manifest.json", manifest); started = time.monotonic()
    with (output/"pilot.stdout").open("xb") as stdout, (output/"pilot.stderr").open("xb") as stderr:
        result = subprocess.run(command, stdout=stdout, stderr=stderr, timeout=900, check=False)
    write(output/"outcome.json", dict(exit_code=result.returncode, seconds=time.monotonic()-started, raw_sha256=sha(output/"pilot.stdout")))
    assert result.returncode == 0, "pilot failed; preserve outcome, no automatic retry"
    raw = json.loads((output/"pilot.stdout").read_text()); assert raw["root"] == str(root)
    audited = validate_result(raw, source, args.ancestor_sampling)
    assert sha(source_path) == manifest["source_sha256"] and sha(binary) == manifest["binary_sha256"]
    write(output/"report.json", dict(schema_version=1, case="whole_history_pgas_fixed_h1_f16_pilot_v1" if args.ancestor_sampling else "whole_history_pg_fixed_h1_f16_pilot_v1", computed=True,
        validation=audited, unchanged_short_point_screen_pass=raw["unchanged_short_point_screen_pass"], chain_audit=raw["chain_audit"],
        node_probability=raw["node_probability"], decision="short_point_pass_requires_remaining_development_suite" if raw["unchanged_short_point_screen_pass"] else "reject_fixed_bootstrap_pilot_as_short_accuracy_solution_no_long_campaign",
        source_sha256=manifest["source_sha256"], raw_sha256=sha(output/"pilot.stdout"), reference_qualified=False,
        confidence_qualified=False, control_qualified=False, deadline_qualified=False, production_changed=False))
    print(json.dumps(audited))


if __name__ == "__main__":
    main()
