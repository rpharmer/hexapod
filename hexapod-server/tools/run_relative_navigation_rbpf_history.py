#!/usr/bin/env python3
"""Freeze long-history computational repeats without certifying bias/coverage."""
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


def dispersion(values, scale=None):
    mean = statistics.mean(values)
    sd = statistics.stdev(values)
    result = dict(mean=mean, between_stream_SD=sd, mean_MCSE=sd/math.sqrt(len(values)),
                  minimum=min(values), maximum=max(values))
    if scale is not None:
        result["posterior_SD_scale"] = scale
        result["mean_MCSE_over_posterior_SD"] = result["mean_MCSE"]/scale if scale > 0 else None
        result["between_stream_SD_over_posterior_SD"] = sd/scale if scale > 0 else None
    return result


def summarize(outcomes):
    rows = []
    for profile in ("stochastic_drift", "stochastic_drift_gaps"):
        group = [o["score"] for o in outcomes if o["score"]["profile"] == profile]
        assert len(group) == 8 and len({o["stream_seed"] for o in group}) == 8
        assert len({o["fixture_fnv64"] for o in group}) == 1
        for index, checkpoint in enumerate(group[0]["checkpoints"]):
            points = [o["checkpoints"][index] for o in group]
            assert all(p["frame"] == checkpoint["frame"] and p["truth"] == checkpoint["truth"] for p in points)
            axes = []
            for axis in range(15):
                variance = [p["covariance"][axis][axis] for p in points]
                assert all(math.isfinite(v) and v >= 0 for v in variance)
                axes.append(dict(axis=axis, truth=checkpoint["truth"][axis],
                    posterior_mean=dispersion([p["mean"][axis] for p in points], math.sqrt(statistics.mean(variance))),
                    posterior_variance=dispersion(variance),
                    truth_CDF_left=dispersion([p["truth_cdf_limits"][axis][0] for p in points]),
                    truth_CDF_inclusive=dispersion([p["truth_cdf_limits"][axis][1] for p in points])))
            rows.append(dict(profile=profile, frame=checkpoint["frame"], axes=axes,
                minimum_initial_ancestors=min(n["initial_ancestors"] for p in points for n in p["nodes"]),
                maximum_initial_ancestor_mass=max(n["largest_ancestor_mass"] for p in points for n in p["nodes"]),
                log_evidence=dispersion([p["log_evidence"] for p in points])))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--one-label-delay", action="store_true")
    parser.add_argument("--coupled-model-streams", action="store_true", help="Explicit same-model-law common-start-stream experiment")
    parser.add_argument("--coupled-resampling", action="store_true", help="Marginal-preserving shared resampling uniforms; not combined with common-start")
    parser.add_argument("--path-rejuvenation", action="store_true", help="Prior-proposal path rejuvenation; not combined with coupling flags")
    parser.add_argument("--evidence-replicas", type=int, choices=(2, 8), default=2, help="Independent evidence replicas per model; 8 is the declared resolution budget")
    args = parser.parse_args()
    if args.coupled_model_streams and args.coupled_resampling:
        parser.error("--coupled-resampling is separate from --coupled-model-streams")
    if args.path_rejuvenation and (args.coupled_model_streams or args.coupled_resampling):
        parser.error("--path-rejuvenation is separate from the coupling experiments")
    if args.evidence_replicas != 2 and (args.path_rejuvenation or args.coupled_model_streams or args.coupled_resampling):
        parser.error("--evidence-replicas 8 is not a coupling or rejuvenation experiment")
    repo = Path(__file__).resolve().parents[2]
    target = "test_relative_navigation_rbpf_history"
    binary = repo / "hexapod-server/build-tests" / target
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    paths = {Path(__file__).resolve(), repo / "hexapod-server/CMakeLists.txt", repo / "hexapod-server/tests" / (target + ".cpp")}
    dependencies = list((binary.parent / "CMakeFiles" / (target + ".dir")).rglob("*.o.d"))
    if not dependencies:
        raise RuntimeError("Build the history target before freezing its transitive source closure")
    for dep in dependencies:
        for token in shlex.split(dep.read_text().replace("\\\n", " "))[1:]:
            path = Path(token)
            if path.is_absolute() and path.is_file() and path.resolve().is_relative_to(repo):
                paths.add(path.resolve())
    hashes = {str(path.relative_to(repo)): sha(path) for path in sorted(paths)}
    with tarfile.open(output / "source.tar.xz", "x:xz") as archive:
        for name in hashes:
            archive.add(repo / name, arcname=name, recursive=False)
    streams = [0x76402A13 + i*0x9E3779B1 for i in range(8)]
    manifest = dict(schema_version=1, case="rbpf_long_history_computational_repeats_v1", date="2026-10-20",
                    source_sha256=hashes, source_archive_sha256=sha(output / "source.tar.xz"), binary_sha256=sha(binary),
                    tree_revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip(),
                    frozen_before_execution=True, truth_seed=771263, stream_seeds=streams, frames=512,
                    profiles=["stochastic_drift", "stochastic_drift_gaps"], checkpoints=[4,16,64,128,512],
                    analytic_recent_fault_bits=1 if args.one_label_delay else 2, particles_per_population=256,
                    coupled_model_streams=args.coupled_model_streams,
                    coupled_resampling=args.coupled_resampling,
                    path_rejuvenation=args.path_rejuvenation,
                    evidence_replicas=args.evidence_replicas,
                    populations=12, node_workers=6, automatic_retries=False, independent_coverage_histories=False,
                    reference_resolved=False, confidence_qualified=False, control_qualified=False,
                    deadline_qualified=False, held_out_opened=False, production_changed=False)
    write(output / "manifest.json", manifest)
    outcomes = []
    for missing in (False, True):
        for index, seed in enumerate(streams):
            key = ("missing" if missing else "drift") + f"-mc{index}"
            command = [str(binary), "--frames", "512", "--stream-seed", str(seed)]
            if missing:
                command.append("--missing")
            if args.one_label_delay:
                command.append("--one-label-delay")
            if args.coupled_model_streams:
                command.append("--coupled-model-streams")
            if args.coupled_resampling:
                command.append("--coupled-resampling")
            if args.path_rejuvenation:
                command.append("--path-rejuvenation")
            if args.evidence_replicas != 2:
                command.extend(["--evidence-replicas", str(args.evidence_replicas)])
            began = time.monotonic()
            with (output / (key+".stdout")).open("xb") as stdout, (output / (key+".stderr")).open("xb") as stderr:
                run = subprocess.run(command, stdout=stdout, stderr=stderr, timeout=180 if args.evidence_replicas == 2 else 600, check=False)
            score = json.loads((output / (key+".stdout")).read_text()) if run.returncode == 0 else None
            outcome = dict(key=key, exit_code=run.returncode, command=command, seconds=time.monotonic()-began, score=score)
            write(output / (key+".outcome.json"), outcome)
            outcomes.append(outcome)
            print(json.dumps(dict(key=key, exit_code=run.returncode, committed=score and score["committed_windows"])), flush=True)
    assert sha(binary) == manifest["binary_sha256"]
    assert all(sha(repo / name) == digest for name, digest in hashes.items())
    completed = all(o["score"] is not None for o in outcomes)
    write(output / "report.json", dict(schema_version=1, case=manifest["case"], completed=completed, outcomes=outcomes,
        computational_dispersion=summarize(outcomes) if completed else None, automatic_retries=False,
        reference_resolved=False, accuracy_qualified=False, confidence_qualified=False, control_qualified=False,
        deadline_qualified=False, held_out_opened=False, interpretation="Computational dispersion cannot bound bias, establish coverage or replace a reference"))


if __name__ == "__main__":
    main()
