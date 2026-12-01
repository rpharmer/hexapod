#!/usr/bin/env python3
"""Development-only persistent-window replay; never claims worker qualification."""
import argparse
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import time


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
    parser.add_argument("--block-algebra", action="store_true")
    parser.add_argument("--split-height", action="store_true")
    args = parser.parse_args()
    if args.split_height and not args.block_algebra:
        parser.error("--split-height requires --block-algebra")
    repo = Path(__file__).resolve().parents[2]
    target = "test_relative_navigation_physical_recursive_session"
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
    requests = []
    for history in range(4):
        profile = "drift" if history < 2 else "missing"
        for frames in (4, 8, 16):
            source = (args.source_dir / f"h{history}-{profile}-f{frames}.source.json").resolve()
            for repeat in range(2):
                requests.append(dict(key=f"h{history}-{profile}-f{frames}-r{repeat}",
                                     source=str(source), source_sha256=sha(source)))
    manifest = dict(schema_version=1, date="2026-10-20", case="persistent_physical_gaussian_sum_v1",
                    requests=requests, frozen_before_execution=True, source_sha256=hashes, binary_sha256=sha(binary),
                    tree_revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip(),
                    maximum_components=288 if args.split_height else 96, maximum_state_dimension_per_component=78,
                    block_algebra=args.block_algebra,
                    split_height=args.split_height, density_rule="fixed_GH3_half_height_variance" if args.split_height else "unsplit_Gaussian",
                    split_preserves_moments_through_degree=5 if args.split_height else None,
                    sixth_standardized_height_moment=14.25 if args.split_height else 15,
                    host_clock="fixture_acquisition_clock_at_window_admission_plus_measured_monotonic_elapsed",
                    publication_age_includes_summary=True, numerical_parity_control="cold_prefix_not_used_for_publication",
                    deterministic=True, repeats_are_timing_only=True, new_truth_histories=0, automatic_retries=False,
                    request_timeout_seconds=180, held_out_opened=False, production_changed=False,
                    deadline_seconds=.05, nominal_window_cadence_seconds=.04, live_worker_qualified=False)
    write(output / "manifest.json", manifest)
    outcomes = []
    for request in requests:
        key = request["key"]
        with (output / (key + ".stdout")).open("xb") as stdout, (output / (key + ".stderr")).open("xb") as stderr:
            started = time.monotonic()
            try:
                command = [str(binary), "--source", request["source"]]
                if args.block_algebra:
                    command.append("--block-algebra")
                if args.split_height:
                    command.append("--split-height")
                run = subprocess.run(command, stdout=stdout, stderr=stderr, timeout=180, check=False)
                status, code = ("completed" if run.returncode == 0 else "process_failure"), run.returncode
            except subprocess.TimeoutExpired:
                status, code = "timeout", None
        score = json.loads((output / (key + ".stdout")).read_text()) if status == "completed" else None
        item = dict(key=key, status=status, exit_code=code, process_seconds=time.monotonic()-started, score=score)
        write(output / (key + ".outcome.json"), item)
        outcomes.append(item)
        print(json.dumps(dict(key=key, status=status, accuracy=score and score["unchanged_mean_CDF_screen_pass"],
                              withheld_windows=score and score["withheld_windows"])), flush=True)
    if sha(binary) != manifest["binary_sha256"] or any(sha(repo / name) != digest for name, digest in hashes.items()):
        raise RuntimeError("source/binary changed during screen")
    if any(sha(Path(r["source"])) != r["source_sha256"] for r in requests):
        raise RuntimeError("frozen reference changed during screen")
    scores = [item["score"] for item in outcomes if item["score"]]
    windows = [window for score in scores for window in score["windows"]]
    report = dict(schema_version=1, case=manifest["case"], requests=24, completed=len(scores),
                  accuracy_passes=sum(score["unchanged_mean_CDF_screen_pass"] for score in scores),
                  parity_passes=sum(score["same_numerical_posterior_as_cold_prefix"] for score in scores),
                  windows=len(windows), publishable_windows=sum(w["publishable"] for w in windows),
                  already_stale_raw_windows=sum(w["raw_age_at_admission_seconds"] > .05 for w in windows),
                  processing_expired_windows=sum(not w["publishable"] and w["raw_age_at_admission_seconds"] <= .05 for w in windows),
                  peak_processing_seconds=max((w["processing_seconds"] for w in windows), default=None),
                  peak_publication_age_seconds=max((w["publication_age_seconds"] for w in windows), default=None),
                  live_worker_qualified=False, held_out_opened=False, confidence_qualified=False, control_qualified=False,
                  interpretation="Repeated overlapping prefixes are not independent p99, sustained queue or live-clock qualification.",
                  outcomes=outcomes)
    write(output / "report.json", report)
    print(json.dumps({k: v for k, v in report.items() if k != "outcomes"}))


if __name__ == "__main__":
    main()
