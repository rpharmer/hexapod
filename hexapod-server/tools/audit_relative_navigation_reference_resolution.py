#!/usr/bin/env python3
"""Read-only A0 ledger. No draws, repaired scores, or convergence certificate."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def audit_reference(path):
    data = json.loads(path.read_text())
    names = data["state_names"]
    if len(names) != 15 or len(set(names)) != 15:
        raise ValueError("invalid reference axes")
    axes = []
    for i, axis in enumerate(data["coverage_diagnostic"]["axes"]):
        if axis["name"] != names[i]:
            raise ValueError("reference axis identity mismatch")
        errors = [axis[side]["batch_mean_mc_se_diagnostic"] for side in ("left_metric", "right_metric")]
        axes.append(dict(name=names[i], mean=data["mean"][i], physical_variance=data["covariance"][i][i],
                         mean_integration_diagnostic=data["mean_diagnostics"][i],
                         truth=axis["truth"], cdf_left=axis["cdf_left"], cdf_right=axis["cdf_right"],
                         left_integration_diagnostic=axis["left_metric"], right_integration_diagnostic=axis["right_metric"],
                         lower_025=axis["lower_025"], upper_975=axis["upper_975"],
                         quantile_MCSE_available=False,
                         both_CDF_MCSE_below_prospective_005=all(finite(x) and x <= .005 for x in errors),
                         precision_verdict="unresolved", precision_is_not_coverage=True))
    return dict(path=str(path.resolve()), sha256=sha(path), steps=data["steps"], profile=data["profile"], seed=data["seed"],
                stimulus_fnv1a64=data["stimulus_fnv1a64"], target=data["target"], axes=axes,
                node_probability=data["node_probability"], node_diagnostics=data["node_diagnostics"],
                packet_ids=data["packet_ids"], label_probability=data["label_probability"], label_diagnostics=data["label_diagnostics"],
                chain_summaries=data["chain_summaries"], chains=data["chains"], draws_per_chain=data["draws_per_chain"],
                warmup_per_chain=data["warmup_per_chain"], chain_seed_override=data["chain_seed_override"], stream_audit=data["stream_audit"],
                mixing_qualified=data["mixing_qualified"], independent_implementation_available=False,
                rank_normalized_folded_Rhat_available=False,
                missing="Ordered per-chain functional draws are not in this reference JSON; summaries cannot reconstruct rank/fold/tail diagnostics.",
                exact_oracle=False, resolution_verdict="unresolved")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-dir", type=Path, required=True)
    parser.add_argument("--candidate-dir", type=Path, action="append", default=[])
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    references = []
    for history in range(4):
        for frames in (4, 8, 16):
            profile = "drift" if history < 2 else "missing"
            references.append(audit_reference(args.source_dir / f"h{history}-{profile}-f{frames}.source.json"))
    screens = []
    for folder in args.candidate_dir:
        manifest_path, report_path = folder / "manifest.json", folder / "report.json"
        manifest, report = json.loads(manifest_path.read_text()), json.loads(report_path.read_text())
        # A different random seed is not an independent implementation.
        screens.append(dict(path=str(folder.resolve()), manifest_sha256=sha(manifest_path), report_sha256=sha(report_path),
                            experiment=report["experiment"], requests=report["requests"], completed=report["completed"],
                            original_passes=report["passes"], original_gates=manifest["gates"],
                            binary_sha256=manifest["binary_sha256"], source_sha256=manifest["source_sha256"],
                            roles_sha256=sha(folder / "roles.json"),
                            corrected_joint_block_density=bool(manifest.get("exact_node_summation")),
                            numerical_resolution_verdict="unresolved", gates_reclassified=False))
    result = dict(schema_version=1, batch="A0", date="2026-10-19", new_sampling_draws=0, new_truth_histories=0,
                  tree_revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip(),
                  audit_source_sha256=sha(Path(__file__)), references=references, screens=screens,
                  prospective_CDF_MCSE_target=.005, original_CDF_gate=.05, confidence_qualified=False, control_qualified=False,
                  reference_precision_verdict="unresolved",
                  multiplicity_policy="No simultaneous agreement/disagreement claims without ordered functional draws and a frozen comparison family; original binary gates remain.",
                  next="C1 independent elimination-order controls; A1 must freeze start/transition/budget/ordered-draw retention before any new reference draws.")
    with args.output.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps(dict(references=len(references), axes=sum(len(r["axes"]) for r in references),
                          CDF_MCSE_target_met=sum(a["both_CDF_MCSE_below_prospective_005"] for r in references for a in r["axes"]),
                          resolution="unresolved", output=str(args.output))))


if __name__ == "__main__":
    main()
