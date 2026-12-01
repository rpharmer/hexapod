#!/usr/bin/env python3
"""Offline evidence-weighted reference precision pilot, never a runtime filter."""
import argparse
import hashlib
import json
import math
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


def logsum(values):
    maximum = max(values)
    return maximum + math.log(sum(math.exp(v-maximum) for v in values))


def audit(score):
    assert score["computed"] and len(score["nodes"]) == 12 and len(score["axes"]) == 15
    assert score["analytic_recent_fault_bits"] == 2
    assert not score["coupled_model_streams"] and not score["indexed_random_substreams"]
    for flag in ("confidence_qualified", "control_qualified", "held_out_opened"):
        assert not score[flag]
    logz = logsum([n["log_prior"]+n["log_evidence"] for n in score["nodes"]])
    assert math.isfinite(logz) and abs(logz-score["log_joint_evidence"]) < 1e-11
    assert abs(sum(math.exp(n["log_prior"]) for n in score["nodes"])-1) < 1e-12
    for node in score["nodes"]:
        assert abs(math.exp(node["log_prior"]+node["log_evidence"]-logz)-node["weight"]) < 1e-12
    for axis in score["axes"]:
        assert all(math.isfinite(axis[k]) for k in ("candidate_mean", "candidate_variance", "candidate_cdf_left_at_truth", "candidate_cdf_at_truth"))
        assert axis["candidate_variance"] >= 0
        assert 0 <= axis["candidate_cdf_left_at_truth"] <= axis["candidate_cdf_at_truth"] <= 1+1e-12


def pool(scores, scales):
    assert len(scores) >= 2 and len(scales) == 15
    peak = max(s["log_joint_evidence"] for s in scores)
    evidence = [math.exp(s["log_joint_evidence"]-peak) for s in scores]
    total = sum(evidence)
    weights = [z/total for z in evidence]

    def functional(values):
        mean = sum(w*v for w, v in zip(weights, values))
        centered = [z*(v-mean) for z, v in zip(evidence, values)]
        mcse = statistics.stdev(centered)/math.sqrt(len(values))/statistics.mean(evidence)
        return mean, mcse

    axes = []
    for i, scale in enumerate(scales):
        points = [s["axes"][i] for s in scores]
        mean, se = functional([a["candidate_mean"] for a in points])
        variance = sum(w*(a["candidate_variance"]+(a["candidate_mean"]-mean)**2) for w, a in zip(weights, points))
        left, left_se = functional([a["candidate_cdf_left_at_truth"] for a in points])
        right, right_se = functional([a["candidate_cdf_at_truth"] for a in points])
        ratio = se/scale if scale > 0 else (0 if se == 0 else None)
        axes.append(dict(axis=points[0]["axis"], mean=mean, variance=variance, mean_MCSE=se,
                         frozen_reference_SD_scale=scale, mean_MCSE_over_frozen_reference_SD=ratio,
                         cdf_left=left, cdf_right=right, cdf_left_MCSE=left_se, cdf_right_MCSE=right_se))
    node_weights = [sum(w*s["nodes"][i]["weight"] for w, s in zip(weights, scores)) for i in range(len(scores[0]["nodes"]))]
    model_weights = []
    if len(node_weights) == 12:
        for model in range(6):
            mean, se = functional([sum(s["nodes"][2*model+j]["weight"] for j in (0,1)) for s in scores])
            model_weights.append(dict(model=model,weight=mean,MCSE=se))
    return dict(streams=len(scores), log_joint_evidence=peak+math.log(total/len(scores)),
                evidence_contribution_weights=weights, maximum_evidence_contribution=max(weights),
                evidence_contribution_ESS_diagnostic=1/sum(w*w for w in weights),
                population_posterior_weights=node_weights, model_posterior_weights=model_weights, axes=axes,
                mean_precision_diagnostic=all(a["mean_MCSE_over_frozen_reference_SD"] is not None and a["mean_MCSE_over_frozen_reference_SD"] <= .025 for a in axes),
                CDF_precision_diagnostic=all(max(a["cdf_left_MCSE"], a["cdf_right_MCSE"]) <= .005 for a in axes))


def self_test():
    def score(z, mean, left, right):
        return dict(log_joint_evidence=math.log(z), nodes=[dict(weight=1.)],
                    axes=[dict(axis=str(i), candidate_mean=mean, candidate_variance=1., candidate_cdf_left_at_truth=left, candidate_cdf_at_truth=right) for i in range(15)])
    result = pool([score(2,-1,.1,.2), score(8,3,.9,1.)], [1.]*15)
    a = result["axes"][0]
    assert abs(a["mean"]-2.2) < 1e-14 and abs(a["variance"]-3.56) < 1e-14
    assert abs(a["cdf_left"]-.74) < 1e-14 and abs(a["cdf_right"]-.84) < 1e-14
    assert abs(a["mean_MCSE"]-1.28) < 1e-14
    assert abs(a["mean"]-1.) > 1, "equal normalized-posterior averaging must be detected as wrong"
    constant = pool([score(2,0,0,1), score(8,0,0,1)], [0.]*15)
    assert constant["axes"][0]["mean_MCSE_over_frozen_reference_SD"] == 0
    nonconstant = pool([score(2,-1,0,1), score(8,3,0,1)], [0.]*15)
    assert nonconstant["axes"][0]["mean_MCSE_over_frozen_reference_SD"] is None
    print(json.dumps(dict(passed=True, checks=8, reference_qualified=False)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--source", type=Path)
    parser.add_argument("--compare-candidate", type=Path)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--binary", type=Path, help="Isolated frozen-baseline binary; requires its build record")
    parser.add_argument("--build-record", type=Path)
    args = parser.parse_args()
    if args.self_test:
        assert args.source is None and args.compare_candidate is None and args.output_dir is None and args.binary is None and args.build_record is None
        self_test()
        return
    if args.source is None or args.output_dir is None:
        parser.error("--source and --output-dir are required")
    repo = Path(__file__).resolve().parents[2]
    source = args.source.resolve()
    reference = json.loads(source.read_text())
    assert reference["computed"] and reference["steps"] == 16 and not reference["mixing_qualified"]
    assert reference["target"] == "original_Gaussian_input_prior_and_all_original_revisable_labels_with_original_domain_indicator"
    scales = [math.sqrt(reference["covariance"][i][i]) for i in range(15)]
    target = "test_relative_navigation_nonlinear_rbpf_session"
    binary = args.binary.resolve() if args.binary else repo / "hexapod-server/build-tests" / target
    build = json.loads(args.build_record.read_text()) if args.build_record else None
    assert bool(args.binary) == bool(args.build_record), "explicit binaries require a frozen build record"
    if build:
        assert build["all_passed"] and build["release_binary_sha256"] == sha(binary)
        assert build["runner_sha256"] == sha(Path(__file__).resolve())
        assert sha(Path(build["source_archive_path"])) == build["source_archive_sha256"]
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    paths = {Path(__file__).resolve()} if build else {Path(__file__).resolve(), repo / "hexapod-server/CMakeLists.txt"}
    candidate_manifest = None
    if args.compare_candidate:
        candidate_manifest = args.compare_candidate.parent / "manifest.json"
        capture = json.loads(candidate_manifest.read_text())
        matches = [r for r in capture["requests"] if r["key"] == args.compare_candidate.stem]
        assert len(matches) == 1 and matches[0]["source_sha256"] == sha(source), "candidate/source capture identity mismatch"
    dependencies = [] if build else list((binary.parent / "CMakeFiles" / (target+".dir")).rglob("*.o.d"))
    assert build or dependencies, "build the session target before freezing"
    for dep in dependencies:
        for token in shlex.split(dep.read_text().replace("\\\n", " "))[1:]:
            path = Path(token)
            if path.is_absolute() and path.is_file() and path.resolve().is_relative_to(repo):
                paths.add(path.resolve())
    hashes = {str(p.relative_to(repo)):sha(p) for p in sorted(paths)}
    with tarfile.open(output / "source.tar.xz", "x:xz") as archive:
        for name in hashes:
            archive.add(repo/name, arcname=name, recursive=False)
        archive.add(source, arcname="inputs/frozen-reference.json", recursive=False)
        if args.compare_candidate:
            archive.add(args.compare_candidate, arcname="inputs/frozen-candidate.json", recursive=False)
            archive.add(candidate_manifest, arcname="inputs/frozen-candidate-manifest.json", recursive=False)
        if build:
            archive.add(args.build_record, arcname="isolated-build/build-record.json", recursive=False)
            archive.add(build["source_archive_path"], arcname="isolated-build/source.tar.xz", recursive=False)
    seeds = [0xBFEA1031+i*0x9E3779B1 for i in range(32)]
    manifest = dict(schema_version=1, case="offline_evidence_resolution_h1_f16_v1", date="2026-10-20", source=str(source),
                    fixture_sha256=sha(source), source_sha256=hashes, source_archive_sha256=sha(output/"source.tar.xz"),
                    binary_sha256=sha(binary), stream_seeds=seeds, groups=[seeds[:16],seeds[16:]],
                    prior_weighting="unnormalized_evidence_then_normalize", analytic_recent_fault_bits=2,
                    populations_per_stream=12, particles_per_population=256, coupled_model_streams=False, indexed_random_substreams=False,
                    mean_MCSE_over_frozen_reference_SD_limit=.025, CDF_MCSE_limit=.005, original_mean_gate=.25, original_CDF_gate=.05,
                    tree_revision=subprocess.check_output(["git","rev-parse","HEAD"],cwd=repo,text=True).strip(),
                    candidate_sha256=sha(args.compare_candidate) if args.compare_candidate else None,
                    candidate_manifest_sha256=sha(candidate_manifest) if candidate_manifest else None,
                    isolated_build_record_sha256=sha(args.build_record) if build else None,
                    frozen_before_execution=True, offline_reference_work_not_runtime_budget=True, automatic_retries=False,
                    reference_qualified=False, confidence_qualified=False, control_qualified=False, held_out_opened=False, production_changed=False)
    write(output/"manifest.json", manifest)
    outcomes = []
    for i, seed in enumerate(seeds):
        command = [str(binary),"--source",str(source),"--stream-seed",str(seed),"--declared-frontier-twin","--parallel-summary","--compact-output","--node-workers","6"]
        began = time.monotonic()
        with (output/f"run-{i}.stdout").open("xb") as stdout, (output/f"run-{i}.stderr").open("xb") as stderr:
            run = subprocess.run(command,stdout=stdout,stderr=stderr,timeout=180,check=False)
        score = json.loads((output/f"run-{i}.stdout").read_text()) if run.returncode == 0 else None
        if score is not None:
            audit(score)
            assert [a["axis"] for a in score["axes"]] == reference["state_names"]
        outcome = dict(index=i,stream_seed=seed,exit_code=run.returncode,seconds=time.monotonic()-began,score=score)
        write(output/f"run-{i}.outcome.json",outcome)
        outcomes.append(outcome)
        print(json.dumps(dict(index=i,exit_code=run.returncode,computed=score and score["computed"])),flush=True)
    assert sha(binary) == manifest["binary_sha256"] and sha(source) == manifest["fixture_sha256"]
    assert all(sha(repo/name) == digest for name,digest in hashes.items())
    assert all(o["score"] is not None for o in outcomes), "unresolved run retained; no partial pooling"
    scores = [o["score"] for o in outcomes]
    assert all([n["log_prior"] for n in s["nodes"]] == [n["log_prior"] for n in scores[0]["nodes"]] for s in scores)
    pooled = pool(scores,scales)
    groups = [pool(scores[:16],scales),pool(scores[16:],scales)]
    differences = []
    candidate = json.loads(args.compare_candidate.read_text()) if args.compare_candidate else None
    if args.compare_candidate:
        assert sha(args.compare_candidate) == manifest["candidate_sha256"]
        assert sha(candidate_manifest) == manifest["candidate_manifest_sha256"]
    for i, axis in enumerate(pooled["axes"]):
        mean_diff = abs(groups[0]["axes"][i]["mean"]-groups[1]["axes"][i]["mean"])
        normalized = mean_diff/scales[i] if scales[i] > 0 else (0 if mean_diff == 0 else None)
        row = dict(axis=axis["axis"],group_mean_difference_over_frozen_reference_SD=normalized,
                   group_CDF_difference=max(abs(groups[0]["axes"][i][k]-groups[1]["axes"][i][k]) for k in ("cdf_left","cdf_right")),
                   pooled_CDF_difference_from_frozen_reference=max(abs(axis["cdf_left"]-reference["cdf_left_at_truth"][i]),abs(axis["cdf_right"]-reference["cdf_at_truth"][i])))
        if candidate:
            assert candidate["axes"][i]["axis"] == axis["axis"]
            row["candidate_CDF_difference_from_pool"] = max(abs(axis["cdf_left"]-candidate["axes"][i]["candidate_cdf_left_at_truth"]),abs(axis["cdf_right"]-candidate["axes"][i]["candidate_cdf_at_truth"]))
        differences.append(row)
    write(output/"report.json",dict(schema_version=1,case=manifest["case"],outcomes=outcomes,pooled=pooled,disjoint_groups=groups,comparisons=differences,
        group_difference_diagnostic=all(r["group_mean_difference_over_frozen_reference_SD"] is not None and r["group_mean_difference_over_frozen_reference_SD"] <= .25 and r["group_CDF_difference"] <= .05 for r in differences),
        reference_qualified=False,confidence_qualified=False,control_qualified=False,held_out_opened=False,
        interpretation="Evidence-weighted ratio MCSE is diagnostic, not a reference convergence certificate; old scores remain unchanged"))


if __name__ == "__main__":
    main()
