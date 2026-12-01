#!/usr/bin/env python3
"""Freeze real-clock, observation-only RBPF queue-pressure measurements."""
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
    parser.add_argument("--repeats", type=int, choices=range(1, 6), default=3)
    parser.add_argument("--one-label-delay", action="store_true", help="Explicit earlier-conditional-sampling candidate; two labels remain default")
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    target = "test_relative_navigation_rbpf_worker"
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
        for name in hashes:
            archive.add(repo / name, arcname=name, recursive=False)
    manifest = dict(schema_version=1, case="paced_rbpf_worker_40ms_v1", date="2026-10-20",
                    source_sha256=hashes, source_archive_sha256=sha(output / "source.tar.xz"),
                    binary_sha256=sha(binary), frozen_before_execution=True,
                    tree_revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip(),
                    repeats=args.repeats, truth_seed=771263, stream_seed=0x76402A13, planned_windows=32,
                    analytic_recent_fault_bits=1 if args.one_label_delay else 2,
                    node_workers=6, queue_capacity=4, overflow_retention_capacity=1,
                    cadence_us=40000, maximum_result_age_us=50000,
                    repeats_are_execution_measurements_not_independent_truths=True,
                    automatic_retries=False, deadline_qualified=False, accuracy_screen=False,
                    confidence_qualified=False, control_qualified=False, held_out_opened=False, production_changed=False)
    write(output / "manifest.json", manifest)
    outcomes = []
    for repeat in range(args.repeats):
        started = time.monotonic()
        with (output / f"run-{repeat}.stdout").open("xb") as stdout, (output / f"run-{repeat}.stderr").open("xb") as stderr:
            command = [str(binary), "--queue-benchmark"]
            if args.one_label_delay:
                command.append("--one-label-delay")
            run = subprocess.run(command, stdout=stdout, stderr=stderr, timeout=30, check=False)
        score = json.loads((output / f"run-{repeat}.stdout").read_text()) if run.returncode == 0 else None
        outcome = dict(repeat=repeat, exit_code=run.returncode, seconds=time.monotonic()-started,
                       status="completed" if run.returncode == 0 else "process_failure", score=score)
        write(output / f"run-{repeat}.outcome.json", outcome)
        outcomes.append(outcome)
        print(json.dumps(outcome), flush=True)
    assert sha(binary) == manifest["binary_sha256"]
    assert all(sha(repo / name) == digest for name, digest in hashes.items())
    report = dict(schema_version=1, case=manifest["case"], outcomes=outcomes,
                  completed_without_input_loss=sum(o["score"] is not None and o["score"]["lost"] == 0 and o["score"]["offered_windows"] == 32 for o in outcomes),
                  deadline_qualified=False, accuracy_screen=False, confidence_qualified=False,
                  control_qualified=False, held_out_opened=False)
    write(output / "report.json", report)


if __name__ == "__main__":
    main()
