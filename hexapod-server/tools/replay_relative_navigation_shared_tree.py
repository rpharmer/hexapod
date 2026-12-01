#!/usr/bin/env python3
"""Same-stream algebra retention and phase timings; no new statistical trials."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import subprocess


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, data):
    with path.open("x") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    binary = repo / "hexapod-server/build-tests/test_relative_navigation_joint_proposal_integral"
    baseline = json.loads((args.baseline / "manifest.json").read_text())
    original = json.loads((args.baseline / "report.json").read_text())
    if not baseline["exact_node_summation"] or original["passes"] != 24:
        raise ValueError("the original passing exact-node baseline is required")
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    manifest = dict(schema_version=1, date="2026-10-20", case="shared_tree_same_stream_retention", before_execution=True,
                    binary_sha256=sha(binary), baseline_manifest_sha256=sha(args.baseline / "manifest.json"),
                    baseline_report_sha256=sha(args.baseline / "report.json"), requests=baseline["requests"],
                    new_sampling_trials=0, mean_abs_tolerance=1e-10, covariance_abs_tolerance=1e-10,
                    CDF_abs_tolerance=1e-8, log_evidence_abs_tolerance=1e-8, request_timeout_seconds=180,
                    source_sha256={str(p.relative_to(repo)): sha(p) for p in [
                        Path(__file__).resolve(), repo / "hexapod-server/tests/support/relative_navigation_fault_block_tree.hpp",
                        repo / "hexapod-server/tests/support/relative_navigation_joint_node_integral.hpp",
                        repo / "hexapod-server/tests/support/relative_navigation_joint_proposal_integral.hpp",
                        repo / "hexapod-server/tests/test_relative_navigation_joint_proposal_integral.cpp"]})
    write(output / "manifest.json", manifest)
    by_key = {o["key"]: o["score"] for o in original["outcomes"]}

    def run(request):
        key = request["key"]
        if sha(Path(request["source"])) != request["source_sha256"] or sha(Path(request["streams"])) != request["streams_sha256"]:
            raise ValueError("baseline input changed")
        command = [str(binary), "--source", request["source"], "--streams", request["streams"], "--shared-tree"]
        with (output / (key + ".stdout")).open("xb") as stdout, (output / (key + ".stderr")).open("xb") as stderr:
            process = subprocess.run(command, stdout=stdout, stderr=stderr, timeout=180, check=False)
        if process.returncode:
            return dict(key=key, retained=False, reason="process_failure", exit_code=process.returncode)
        score = json.loads((output / (key + ".stdout")).read_text())
        old = by_key[key]
        mean = max(abs(a-b) for a, b in zip(score["mean"], old["mean"]))
        covariance = max(abs(a-b) for x, y in zip(score["covariance"], old["covariance"]) for a, b in zip(x, y))
        cdf = max(abs(a[field]-b[field]) for a, b in zip(score["axes"], old["axes"]) for field in ("candidate_cdf_at_truth", "candidate_cdf_left_at_truth"))
        evidence = abs(score["log_evidence_estimate"]-old["log_evidence_estimate"])
        counts = all(score[field] == old[field] for field in ("attempted", "conditional_states", "input_groups", "domain_zeros", "allocations", "random_words"))
        result = dict(key=key, retained=mean<=1e-10 and covariance<=1e-10 and cdf<=1e-8 and evidence<=1e-8 and counts,
                      mean_abs_difference=mean, covariance_abs_difference=covariance, CDF_abs_difference=cdf,
                      log_evidence_abs_difference=evidence, identities_and_counts_match=counts,
                      unchanged_accuracy_gate_pass=score["unchanged_mean_CDF_screen_pass"],
                      phase_seconds=score["phase_seconds"], seconds=score["seconds"], baseline_seconds=old["seconds"])
        write(output / (key + ".outcome.json"), result)
        print(json.dumps(result), flush=True)
        return result

    with ThreadPoolExecutor(max_workers=2) as pool:
        results = list(pool.map(run, baseline["requests"]))
    if sha(binary) != manifest["binary_sha256"] or any(sha(repo / p) != d for p, d in manifest["source_sha256"].items()):
        raise RuntimeError("code changed during retention")
    write(output / "report.json", dict(schema_version=1, case=manifest["case"], requests=len(results),
          retained=sum(r["retained"] for r in results), new_sampling_trials=0,
          confidence_qualified=False, control_qualified=False, outcomes=results))


if __name__ == "__main__":
    main()
