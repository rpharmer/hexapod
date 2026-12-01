#!/usr/bin/env python3
"""Freeze sustained synthetic RBPF service diagnostics; never qualify accuracy."""
import argparse
import hashlib
import json
from pathlib import Path
import shlex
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
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--windows", type=int, choices=range(2, 257), default=256)
    parser.add_argument("--repeats", type=int, choices=range(1, 6), default=3)
    parser.add_argument("--one-label-delay", action="store_true")
    parser.add_argument("--binary", type=Path, help="Explicit independent-build binary; recorded, not assumed to match this source")
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    target = "test_relative_navigation_rbpf_sustained"
    binary = args.binary.resolve() if args.binary else repo / "hexapod-server/build-tests" / target
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    paths = {Path(__file__).resolve(), repo / "hexapod-server/CMakeLists.txt", repo / "hexapod-server/tests" / (target + ".cpp")}
    dependencies = list((repo / "hexapod-server/build-tests/CMakeFiles" / (target + ".dir")).rglob("*.o.d"))
    if not dependencies:
        raise RuntimeError("Build the target first: transitive source closure is required")
    for dep in dependencies:
        for token in shlex.split(dep.read_text().replace("\\\n", " "))[1:]:
            path = Path(token)
            if path.is_absolute() and path.is_file() and path.resolve().is_relative_to(repo):
                paths.add(path.resolve())
    hashes = {str(path.relative_to(repo)): sha(path) for path in sorted(paths)}
    with tarfile.open(output / "source.tar.xz", "x:xz") as archive:
        for name in hashes:
            archive.add(repo / name, arcname=name, recursive=False)
    command = [str(binary), "--windows", str(args.windows)]
    if args.one_label_delay:
        command.append("--one-label-delay")
    manifest = dict(schema_version=1, case="sustained_rbpf_worker_40ms_v1", date="2026-10-20",
                    source_sha256=hashes, source_archive_sha256=sha(output / "source.tar.xz"),
                    binary_path=str(binary), binary_sha256=sha(binary), command=command,
                    explicit_binary_source_binding_requires_independent_build_record=bool(args.binary),
                    tree_revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip(),
                    frozen_before_execution=True, truth_seed=771263, stream_seed=0x76402A13,
                    windows=args.windows, repeats=args.repeats, analytic_recent_fault_bits=1 if args.one_label_delay else 2,
                    cadence_us=40000, maximum_result_age_us=50000, node_workers=6,
                    queue_capacity=4, overflow_retention_capacity=1,
                    execution_repeats_not_independent_truths=True, automatic_retries=False,
                    accuracy_screen=False, deadline_qualified=False, confidence_qualified=False, control_qualified=False,
                    held_out_opened=False, production_changed=False)
    write(output / "manifest.json", manifest)
    outcomes = []
    for repeat in range(args.repeats):
        began = time.monotonic()
        with (output / f"run-{repeat}.stdout").open("xb") as stdout, (output / f"run-{repeat}.stderr").open("xb") as stderr:
            run = subprocess.run(command, stdout=stdout, stderr=stderr, timeout=60, check=False)
        score = json.loads((output / f"run-{repeat}.stdout").read_text()) if run.returncode == 0 else None
        outcome = dict(repeat=repeat, exit_code=run.returncode, seconds=time.monotonic()-began, score=score)
        write(output / f"run-{repeat}.outcome.json", outcome)
        outcomes.append(outcome)
        print(json.dumps(dict(repeat=repeat, exit_code=run.returncode, offered=score and score["offered_windows"],
                              stale=score and score["actual_stale_completions"], lost=score and score["lost"],
                              processing_us=score and score["processing_us"])), flush=True)
    assert sha(binary) == manifest["binary_sha256"]
    assert all(sha(repo / name) == digest for name, digest in hashes.items())
    write(output / "report.json", dict(schema_version=1, case=manifest["case"], outcomes=outcomes,
        loss_free_runs=sum(o["score"] is not None and o["score"]["lost"] == 0 and o["score"]["committed_windows"] == args.windows for o in outcomes),
        timely_runs=sum(o["score"] is not None and o["score"]["committed_windows"] == args.windows and o["score"]["actual_stale_completions"] == 0 for o in outcomes),
        accuracy_screen=False, deadline_qualified=False, confidence_qualified=False, control_qualified=False, held_out_opened=False))


if __name__ == "__main__":
    main()
