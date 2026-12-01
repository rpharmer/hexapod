#!/usr/bin/env python3
"""Verify same-stream RBPF arithmetic retention; never count new accuracy trials."""
import argparse
import hashlib
import json
import math
from pathlib import Path


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def compare(baseline, candidate):
    manifests = [json.loads((path / "manifest.json").read_text()) for path in (baseline, candidate)]
    reports = [json.loads((path / "report.json").read_text()) for path in (baseline, candidate)]
    left, right = manifests
    assert left["requests"] == right["requests"], "Different fixtures, stream seeds, roles or order"
    assert left["gates"] == right["gates"] == dict(mean_over_reference_SD=.25, truth_CDF=.05, publication_age_seconds=.05), "Changed acceptance gates"
    # Only exact representation/execution changes may differ in this control.
    ignored = {"maximum_knots", "motion_dimension_max", "declared_capture_frontier", "frontier_source"}
    settings = [{key: value for key, value in manifest["settings"].items() if key not in ignored} for manifest in manifests]
    assert settings[0] == settings[1], "Different probabilistic algorithm or computational budget"
    for report in reports:
        assert len(report["outcomes"]) == len(left["requests"]), "Incomplete comparison"
        assert [o["key"] for o in report["outcomes"]] == [r["key"] for r in left["requests"]], "Changed request ordering"
        assert all(report[key] is False for key in ("held_out_opened", "confidence_qualified", "control_qualified", "deadline_qualified"))
    maxima = dict(mean=0.0, variance=0.0, cdf=0.0, log_evidence=0.0, node_weight=0.0)
    checks = 0

    def delta(kind, a, b):
        nonlocal checks
        assert math.isfinite(a) and math.isfinite(b), "Non-finite comparison"
        maxima[kind] = max(maxima[kind], abs(a-b))
        checks += 1

    for old, new in zip(reports[0]["outcomes"], reports[1]["outcomes"], strict=True):
        assert old["key"] == new["key"] and old["status"] == new["status"] == "completed"
        a, b = old["score"], new["score"]
        assert a["computed"] and b["computed"] and a["unchanged_mean_CDF_screen_pass"] == b["unchanged_mean_CDF_screen_pass"]
        assert len(a["axes"]) == len(b["axes"]) == 15
        assert len(a["nodes"]) == len(b["nodes"]) == left["settings"]["nodes"] * left["settings"]["replicas_per_model_node"]
        for x, y in zip(a["axes"], b["axes"], strict=True):
            assert x["axis"] == y["axis"], "Changed output-axis mapping"
            for kind, field in (("mean", "candidate_mean"), ("variance", "candidate_variance"),
                                ("cdf", "candidate_cdf_at_truth"), ("cdf", "candidate_cdf_left_at_truth")):
                delta(kind, x[field], y[field])
        for x, y in zip(a["nodes"], b["nodes"], strict=True):
            delta("log_evidence", x["log_evidence"], y["log_evidence"])
            delta("node_weight", x["weight"], y["weight"])
            for field in ("resamplings", "auxiliary_resamplings", "initial_ancestors", "domain_zeros", "sampled_faults", "raw_updates", "missing_updates"):
                assert x[field] == y[field], (old["key"], field)
                checks += 1
    for kind, tolerance in dict(mean=1e-8, variance=1e-10, cdf=1e-8, log_evidence=1e-7, node_weight=1e-8).items():
        assert maxima[kind] <= tolerance, (kind, maxima[kind], tolerance)
    return dict(schema_version=1, case="same_stream_rbpf_retention", passed=True,
                requests=len(reports[0]["outcomes"]), checks=checks, maximum_absolute_differences=maxima,
                new_accuracy_trials=False, full_covariance_claim=False,
                interpretation="Per-axis variance/CDF/evidence and exact genealogy control; full covariance has separate algebra contracts",
                baseline_manifest_sha256=digest(baseline / "manifest.json"), candidate_manifest_sha256=digest(candidate / "manifest.json"),
                baseline_report_sha256=digest(baseline / "report.json"), candidate_report_sha256=digest(candidate / "report.json"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = compare(args.baseline, args.candidate)
    with args.output.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
