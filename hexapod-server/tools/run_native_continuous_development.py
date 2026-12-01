#!/usr/bin/env python3
"""Exclusive, software-only DEVELOPMENT campaign; no qualification launch mode."""
import argparse
import hashlib
import json
import os
import pathlib
import platform
import subprocess
import time

from audit_native_vertical_readiness import regular_bytes, unique_pairs
from score_native_continuous_development import score


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_new(path, value):
    with path.open("x", encoding="utf8") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=pathlib.Path, required=True)
    parser.add_argument("--output-dir", type=pathlib.Path, required=True)
    parser.add_argument("--seed", type=int, action="append", required=True)
    parser.add_argument("--cycles", type=int, default=600)
    parser.add_argument("--expanded", action="store_true", help="compound mounted motion with full input trace")
    parser.add_argument("--trace", action="store_true", help="retain/audit all original inputs in the legacy motion family")
    args = parser.parse_args()
    if len(set(args.seed)) != len(args.seed) or not all(0 < seed < 1_000_000_000 for seed in args.seed) or not 2 <= args.cycles <= 600 or len(args.seed) > 32:
        parser.error("unique bounded DEVELOPMENT seeds and cycles required")
    binary = args.binary.absolute()
    if binary.is_symlink() or not binary.is_file() or not os.access(binary, os.X_OK):
        parser.error("explicit regular executable required")
    root = pathlib.Path(__file__).resolve().parents[2]
    sources = sorted(set((root/"hexapod-server/include/observation").glob("native_*.hpp")) | {
        root/"hexapod-server/tests/support/native_qualification_forward.hpp", root/"hexapod-server/tests/support/native_qualification_adapter.hpp",
        root/"hexapod-server/tools/bench_native_continuous_qualification.cpp", pathlib.Path(__file__).resolve(),
        root/"hexapod-server/tools/score_native_continuous_development.py", root/"hexapod-server/tools/audit_native_vertical_readiness.py"})
    source_hashes = {str(path.relative_to(root)): digest(path) for path in sources}
    binary_hash = digest(binary)
    args.output_dir.mkdir(mode=0o700, parents=False, exist_ok=False)
    manifest = {"schema_version": 1, "scope": "independent_generator_development", "binary": str(binary), "binary_sha256": binary_hash,
                "source_sha256": source_hashes, "seeds": args.seed, "regimes": [0, 1, 2, 3], "cycles": args.cycles, "timeout_per_trial_s": 60,
                "host": platform.platform(), "expanded": args.expanded, "input_trace": args.expanded or args.trace, "qualification_trials": 0, "control_authority": False}
    write_new(args.output_dir/"manifest.json", manifest)
    results = []; started = time.monotonic()
    for seed in args.seed:
        for regime in range(4):
            stem = f"development-{seed}-{regime}"
            raw = args.output_dir/(stem+".jsonl"); stderr = args.output_dir/(stem+".stderr")
            entry = {"seed": seed, "regime": regime, "raw": raw.name}
            try:
                if digest(binary) != binary_hash or any(digest(root/p) != h for p, h in source_hashes.items()):
                    raise ValueError("candidate/harness changed during development run")
                with raw.open("x") as out, stderr.open("x") as err:
                    run = subprocess.run([str(binary), "--development", "--seed", str(seed), "--regime", str(regime), "--cycles", str(args.cycles)]+(["--expanded"] if args.expanded else (["--trace"] if args.trace else [])), stdout=out, stderr=err, timeout=60)
                if run.returncode:
                    raise ValueError(f"generator/estimator process exit {run.returncode}")
                data = regular_bytes(str(raw), 8_388_608)
                report = score([json.loads(line, object_pairs_hook=unique_pairs) for line in data.decode("utf8").splitlines()])
                report["input_sha256"] = hashlib.sha256(data).hexdigest()
                write_new(args.output_dir/(stem+"-score.json"), report)
                entry.update({"development_pass": report["development_pass"], "input_sha256": report["input_sha256"], "gates": report["gates"]})
            except (OSError, ValueError, subprocess.TimeoutExpired) as failure:
                entry.update({"development_pass": False, "harness_error": str(failure)})
            results.append(entry)
    unchanged = digest(binary) == binary_hash and all(digest(root/p) == h for p, h in source_hashes.items())
    summary = {"schema_version": 1, "scope": "independent_generator_development_campaign", "results": results, "sources_unchanged": unchanged,
               "complete": len(results) == 4*len(args.seed) and not any("harness_error" in r for r in results), "elapsed_s": time.monotonic()-started,
               "development_pass": unchanged and all(r["development_pass"] for r in results), "qualification_trials": 0,
               "conditional_software_set_qualified": False, "native_qualified": False, "uncertainty_qualified": False, "control_authority": False}
    write_new(args.output_dir/"summary.json", summary)
    print(json.dumps(summary, allow_nan=False))
    return 0 if summary["development_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
