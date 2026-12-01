#!/usr/bin/env python3
"""Offline deterministic branch integrals; no runtime or sensor connection."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import time

HISTORIES = ("h0-drift", "h1-drift", "h2-missing", "h3-missing")


def requests():
    slots = [{"id": f"{h}-f{f}-l{level}", "history": h, "frame": f,
              "level": level, "local_level": level if level < 5 else "none", "node": 2, "mask": 0}
             for h in HISTORIES for f in range(1, 5) for level in (3, 4, 5)]
    canary = next(x for x in slots if x["id"] == "h2-missing-f4-l3")
    return [canary] + [x for x in slots if x is not canary]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, value):
    with path.open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def complete(result, slot):
    if result.get("case") != "original_innovation_conditional_branch_stages":
        return False
    if any(result.get(key) != slot[key] for key in ("frame", "level", "node")):
        return False
    if result.get("original_fault_mask") != slot["mask"]:
        return False
    if result.get("local_level") != slot["local_level"]:
        return False
    if not result.get("rule_computed"):
        return False
    local = result.get("fixed_local_Gaussian_update")
    moments = [result.get("before_update", {}), result.get("after_update", {})]
    if slot["local_level"] == "none":
        if local is not None:
            return False
    else:
        if not isinstance(local, dict) or not local.get("rule_computed"):
            return False
        moments.append(local.get("posterior", {}))
    for value in moments:
        if not value.get("computed") or len(value.get("mean", [])) != 15 or len(value.get("covariance", [])) != 15:
            return False
        try:
            numbers = [value["log_evidence"], value["absolute_over_signed_evidence"], *value["mean"]]
            for row in value["covariance"]:
                if len(row) != 15:
                    return False
                numbers.extend(row)
            if not all(isinstance(x, (int, float)) and math.isfinite(x) for x in numbers):
                return False
        except (KeyError, TypeError):
            return False
    return True


def run_one(binary, source, slot, output, timeout=120):
    command = [str(binary), "--source", str(source), "--frame", str(slot["frame"]),
               "--level", str(slot["level"]), "--node", str(slot["node"]), "--mask", str(slot["mask"]),
               "--local-level", str(slot["local_level"])]
    start = time.monotonic()
    outcome = {**slot, "command": command, "status": "not_started", "timeout_seconds": timeout}
    stdout = output / (slot["id"] + ".stdout")
    stderr = output / (slot["id"] + ".stderr")
    try:
        with stdout.open("xb") as out, stderr.open("xb") as err:
            process = subprocess.run(command, stdout=out, stderr=err, timeout=timeout, check=False)
        outcome["returncode"] = process.returncode
        if process.returncode:
            outcome["status"] = "process_failed"
        else:
            result = json.loads(stdout.read_text())
            write(output / (slot["id"] + ".json"), result)
            outcome["status"] = "completed" if complete(result, slot) else "numerically_unresolved"
    except subprocess.TimeoutExpired:
        outcome["status"] = "timeout"
    except (OSError, ValueError, TypeError) as error:
        outcome["status"] = "invalid_output"
        outcome["error"] = str(error)
    outcome["wall_seconds"] = time.monotonic() - start
    write(output / (slot["id"] + ".outcome.json"), outcome)
    return outcome


def run(args):
    root = Path(__file__).resolve().parents[1]
    output = args.output_dir.resolve()
    output.mkdir(parents=False, exist_ok=False)
    binary = args.binary.resolve()
    slots = requests()
    source_paths = {h: args.reference_dir.resolve() / (h + "-f4.json") for h in HISTORIES}
    for h, path in source_paths.items():
        raw = json.loads(path.read_text())
        if raw.get("steps") != 4 or raw.get("profile") != ("missing" if "missing" in h else "drift"):
            raise ValueError("wrong frozen prefix source")
        shutil.copyfile(path, output / (h + ".source.json"))
    frozen = output / "stage-binary"
    shutil.copy2(binary, frozen)
    if digest(binary) != digest(frozen):
        raise ValueError("frozen binary hash differs")
    sources = [root / "tests/test_relative_navigation_branch_stages.cpp", Path(__file__).resolve()]
    sources.extend(sorted((root / "tests/support").glob("relative_navigation_*.hpp")))
    sources.extend(root / x for x in ("tests/support/relative_navigation_exposure.cpp", "tests/support/relative_navigation_filter.cpp", "src/kinematics/types.cpp"))
    source_hashes = {str(p.relative_to(root)): digest(p) for p in sources}
    manifest = {"schema_version": 2, "case": "fixed_branch_stage_screen", "date": "2026-10-19",
                "requests": slots, "request_count": 48, "canary": slots[0]["id"],
                "reference_sources": {h: {"path": str(p), "sha256": digest(p)} for h, p in source_paths.items()},
                "binary_sha256": digest(frozen), "source_hashes": source_hashes,
                "timeout_seconds_per_request": 120, "jobs": 1, "retries": 0,
                "new_random_streams": 0, "new_truth_histories": 0,
                "local_integral_denominator": 32, "original_levels": [3, 4, 5], "local_levels": [3, 4],
                "previous_failed_screen": "/var/tmp/hexapod-branch-stages-20261019-01",
                "previous_failure": "local_Gaussian_rank_14_exceeds_initial_sparse_backend_capacity_10",
                "all_original_innovation_directions": True, "sparse_weights_are_signed": True,
                "conditional_only": True, "confidence_qualified": False, "control_qualified": False}
    write(output / "manifest.json", manifest)
    outcomes = []
    for slot in slots:
        if outcomes and outcomes[0]["status"] != "completed":
            outcome = {**slot, "status": "blocked_by_canary"}
            write(output / (slot["id"] + ".outcome.json"), outcome)
        else:
            outcome = run_one(frozen, output / (slot["history"] + ".source.json"), slot, output)
        outcomes.append(outcome)
        print(json.dumps({"id": slot["id"], "status": outcome["status"]}), flush=True)
    unchanged = all(digest(root / p) == h for p, h in source_hashes.items())
    summary = {"schema_version": 1, "requests": outcomes, "denominator": 48,
               "completed": sum(x["status"] == "completed" for x in outcomes),
               "mathematical_sources_unchanged": unchanged, "binary_unchanged": digest(frozen) == manifest["binary_sha256"],
               "qualification_inferred": False}
    write(output / "outcomes.json", summary)
    return 0 if summary["completed"] == 48 and unchanged and summary["binary_unchanged"] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference-dir", type=Path, required=True)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    return run(parser.parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
