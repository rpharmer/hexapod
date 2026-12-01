#!/usr/bin/env python3
"""Frozen 24+8 offline PGAS development screen; never an authority gate alone."""
import argparse
import concurrent.futures
import hashlib
import json
from pathlib import Path
import subprocess
import tarfile
import time
import run_relative_navigation_full_history_pg as core

MASK = (1 << 64)-1
INCREMENT = 0x9E3779B97F4A7C15


def keys():
    result = []
    for history in range(4):
        profile = "drift" if history < 2 else "missing"
        for frames in (4, 8, 16):
            for repeat in range(2):
                result.append((f"h{history}-{profile}-f{frames}-r{repeat}", f"h{history}-{profile}-f{frames}.source.json", "accuracy"))
    result += [(f"h2-missing-f4-d{i}", "h2-missing-f4.source.json", "computational_diagnostic") for i in range(8)]
    return result


def role(root, chain):
    z = (root+chain*128*0xD1342543DE82EF95+INCREMENT) & MASK
    z = ((z ^ (z >> 30))*0xBF58476D1CE4E5B9) & MASK
    z = ((z ^ (z >> 27))*0x94D049BB133111EB) & MASK
    return z ^ (z >> 31)


def root_for(key):
    return int.from_bytes(hashlib.sha256(f"hexapod-full-history-pgas-screen-v1:20261020:{key}".encode()).digest()[:8], "little")


def separation(streams):
    inverse = pow(INCREMENT, -1, 1 << 64)
    positions = [(seed*inverse & MASK, name) for name, seed in streams.items()]
    gaps = {}
    for i, (a, an) in enumerate(positions):
        for b, bn in positions[i+1:]:
            category = "data_only" if an.startswith("data:") and bn.startswith("data:") else "sampler_data" if an.startswith("data:") or bn.startswith("data:") else "sampler_sampler"
            gap = min((a-b) & MASK, (b-a) & MASK)
            if category not in gaps or gap < gaps[category]["gap"]:
                gaps[category] = dict(gap=gap, roles=[an, bn])
    return gaps


def self_test():
    declared = keys()
    assert len(declared) == len(set(k[0] for k in declared)) == 32
    assert sum(k[2] == "accuracy" for k in declared) == 24
    assert role(5800155164748829686, 0) == 7993626809365438165
    samples = {f"sample:{key}:c{c}": role(root_for(key), c) for key, _, _ in declared for c in range(4)}
    assert separation(samples)["sampler_sampler"]["gap"] > 1 << 32
    assert separation({"sample:a": 0, "data:1": INCREMENT})["sampler_data"]["gap"] == 1
    print(json.dumps(dict(passed=True, controls=5, requests=32, sampling_performed=False)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--source-dir", type=Path)
    parser.add_argument("--build-dir", type=Path)
    parser.add_argument("--pilot-dir", type=Path)
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    if args.self_test:
        assert all(getattr(args, name) is None for name in ("source_dir", "build_dir", "pilot_dir", "output_dir"))
        self_test(); return
    if any(getattr(args, name) is None for name in ("source_dir", "build_dir", "pilot_dir", "output_dir")):
        parser.error("--source-dir, --build-dir, --pilot-dir and --output-dir are required")
    build_dir, pilot_dir, source_dir = args.build_dir.resolve(), args.pilot_dir.resolve(), args.source_dir.resolve()
    build = json.loads((build_dir/"build-record.json").read_text())
    assert build["all_passed"] and build["original_model_source_matches"]
    binary = build_dir/"release/full-history-pg"
    release = next(r for r in build["results"] if r["mode"] == "release")
    assert core.sha(binary) == release["binary_sha256"] and core.sha(build_dir/"source.tar.xz") == build["source_archive_sha256"]
    pilot = json.loads((pilot_dir/"report.json").read_text())
    pilot_manifest = json.loads((pilot_dir/"manifest.json").read_text())
    assert pilot["computed"] and pilot["unchanged_short_point_screen_pass"] and pilot_manifest["ancestor_sampling"]
    assert pilot_manifest["binary_sha256"] == core.sha(binary) and core.sha(pilot_dir/"pilot.stdout") == pilot["raw_sha256"]
    requests, streams, data_seeds = [], {}, set()
    for key, filename, group in keys():
        path = source_dir/filename; source = json.loads(path.read_text())
        assert source["computed"] and not source["mixing_qualified"] and source["steps"] in (4, 8, 16)
        root = root_for(key)
        for c in range(4): streams[f"sample:{key}:c{c}"] = role(root, c)
        data_seeds.add(source["seed"])
        command = [str(binary), "--source", str(path), "--particles", "32", "--draws", "1024", "--warmup", "256", "--root", str(root), "--ancestor-sampling"]
        requests.append(dict(key=key, group=group, source=str(path), source_sha256=core.sha(path), command=command, root=str(root)))
    assert len(data_seeds) == 4, "screen must reuse exactly the four declared truth histories"
    for seed in sorted(data_seeds):
        for mask in (0, 0x189235783A672C11, 0x47A25F1951296721, 0x733A02F99C1421): streams[f"data:{seed}:{mask}"] = seed ^ mask
    gaps = separation(streams)
    for category in ("sampler_sampler", "sampler_data"):
        assert gaps[category]["gap"] > 1 << 32, ("reservation overlap, no seed search", category, gaps[category])
    output = args.output_dir.resolve(); output.mkdir(parents=True, exist_ok=False)
    scripts = [Path(__file__).resolve(), Path(core.__file__).resolve()]
    with tarfile.open(output/"runner-source.tar.xz", "x:xz") as archive:
        for path in scripts: archive.add(path, arcname=path.name, recursive=False)
    manifest = dict(schema_version=1, case="whole_history_pgas_development_screen_v1", frozen_before_execution=True,
        requests=requests, denominator=32, accuracy_denominator=24, diagnostic_denominator=8, original_truth_histories=4,
        binary_sha256=core.sha(binary), source_archive_sha256=core.sha(build_dir/"source.tar.xz"), build_record_sha256=core.sha(build_dir/"build-record.json"),
        pilot_report_sha256=core.sha(pilot_dir/"report.json"), runner_sources={str(p): core.sha(p) for p in scripts},
        runner_archive_sha256=core.sha(output/"runner-source.tar.xz"), stream_reservations=streams, minimum_cycle_gaps=gaps,
        maximum_parallel_requests=4, automatic_retries=False, offline_timing_not_deadline_score=True, hypothesis_pruning=False,
        reference_qualified=False, confidence_qualified=False, control_qualified=False, deadline_qualified=False, held_out_opened=False)
    core.write(output/"manifest.json", manifest)

    def run(request):
        key = request["key"]; started = time.monotonic(); status = "process_failed"; code = None; audit = None; error = None; raw = None
        try:
            with (output/(key+".stdout")).open("xb") as stdout, (output/(key+".stderr")).open("xb") as stderr:
                result = subprocess.run(request["command"], stdout=stdout, stderr=stderr, timeout=900, check=False); code = result.returncode
            if code == 0:
                raw = json.loads((output/(key+".stdout")).read_text()); source = json.loads(Path(request["source"]).read_text())
                assert raw["root"] == request["root"]
                audit = core.validate_result(raw, source, True)
                assert core.sha(Path(request["source"])) == request["source_sha256"]
                status = "validated_complete"
        except subprocess.TimeoutExpired: status = "timeout_no_retry"
        except (AssertionError, ValueError, KeyError, TypeError) as exc: status = "invalid_output"; error = repr(exc)
        outcome = dict(key=key, group=request["group"], status=status, exit_code=code, seconds=time.monotonic()-started,
                       validation=audit, error=error, raw_sha256=core.sha(output/(key+".stdout")),
                       short_point_pass=bool(status == "validated_complete" and raw["unchanged_short_point_screen_pass"]))
        core.write(output/(key+".outcome.json"), outcome); print(json.dumps(outcome), flush=True); return outcome

    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as executor:
        outcomes = list(executor.map(run, requests))
    assert core.sha(binary) == manifest["binary_sha256"]
    for path, digest in manifest["runner_sources"].items(): assert core.sha(Path(path)) == digest
    accuracy = [o for o in outcomes if o["group"] == "accuracy"]
    diagnostics = [o for o in outcomes if o["group"] == "computational_diagnostic"]
    complete = all(o["status"] == "validated_complete" for o in outcomes)
    passed = complete and all(o["short_point_pass"] for o in outcomes)
    core.write(output/"report.json", dict(schema_version=1, case=manifest["case"], all_completed_and_validated=complete,
        accuracy_passes=sum(o["short_point_pass"] for o in accuracy), accuracy_denominator=24,
        diagnostic_passes=sum(o["short_point_pass"] for o in diagnostics), diagnostic_denominator=8, all_short_point_gates_pass=passed,
        outcomes=outcomes, decision="retain_for_exact_long_history_likelihood_adapter_not_promotion" if passed else "short_screen_not_cleared_no_long_campaign",
        new_independent_truth_histories=0, reference_qualified=False, confidence_qualified=False, control_qualified=False, deadline_qualified=False,
        held_out_opened=False, production_changed=False))


if __name__ == "__main__":
    main()
