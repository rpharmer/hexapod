#!/usr/bin/env python3
"""Guarded shared force-transport continuation; --check rebuilds exact proofs.

The signed-rotation prior is independently rebuilt/replayed before adding
necessary force rows. Numerical proposal diagnostics never prove a history
impossible or authorize control. Existing source-bound implementations stay
unchanged; all monkey patches are scoped and restored, including on errors.
"""
import argparse
import contextlib
import io
import json
from pathlib import Path
import sys

import audit_native_signed_rotation as previous
from support import native_force_transport as force


def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--signed-prior", required=True, type=Path)
    parser.add_argument("--signed-prior-sha256", required=True)
    parser.add_argument("--diagnostic-proposal", type=Path)
    parser.add_argument("--diagnostic-proposal-sha256")
    args, rest = parser.parse_known_args()
    audit = previous.previous.previous.audit
    need, sha, load = audit.old.frozen.need, audit.old.frozen.sha, audit.old.frozen.load
    need(sha(args.signed_prior) == args.signed_prior_sha256, "signed prior checksum")
    report = load(args.signed_prior);artifact_path = Path(report["artifact"]["path"])
    need(report["new_constraints"].get("signed_gyro_rotation_transport") is True and
         "shared_two_endpoint_force" not in report["new_constraints"] and
         report["control_admission"] is False and sha(artifact_path) == report["artifact"]["sha256"],
         "expected frozen signed-rotation prior")
    artifact = load(artifact_path)
    need(artifact["source_and_input_sha256"] == report["source_and_input_sha256"], "crossed prior sources")
    proof = report["new_constraints"]["rotation_conditioning_proof"]
    base = ["--coefficient-prior", proof["report"], "--coefficient-prior-sha256", proof["sha256"]]
    proposal = None
    need(bool(args.diagnostic_proposal) == bool(args.diagnostic_proposal_sha256), "proposal requires checksum")
    if args.diagnostic_proposal:
        need(sha(args.diagnostic_proposal) == args.diagnostic_proposal_sha256, "proposal checksum")
        proposal = load(args.diagnostic_proposal)
        need(proposal["report_sha256"] == args.signed_prior_sha256 and
             proposal["artifact_sha256"] == sha(artifact_path) and proposal["control_admission"] is False,
             "crossed proposal source")
    argv = sys.argv
    try:
        sys.argv = [argv[0], *base, "--check", "--report", str(args.signed_prior),
                    "--report-sha256", args.signed_prior_sha256]
        with contextlib.redirect_stdout(io.StringIO()) as output:previous.main()
        need(json.loads(output.getvalue())["rational_Gram_certificates_replayed"] == 4,
             "missing signed-rotation certificates")
    finally:sys.argv = argv
    prior_proof = {"report": str(args.signed_prior.resolve()), "sha256": args.signed_prior_sha256,
        "artifact": str(artifact_path.resolve()), "artifact_sha256": sha(artifact_path),
        "exact_Gram_certificates_replayed": 4}
    append, guards = previous.signed.append_closure, audit.guards
    def extended(p, context, limits, records, prior, link_point_depth=False):
        added = append(p, context, limits, records, prior, link_point_depth)
        need(p.bounds == [tuple(x) for x in artifact["bounds"]] and
             force.shared.psd.row_digest(p.rows) == artifact["rows_sha256"],
             "signed prior model not exactly reproduced before force continuation")
        first = len(p.rows); details = force.append(p, context, limits, records)
        details["signed_prior_proof"] = prior_proof
        if proposal is not None:
            details["numeric_proposal_violations_not_history_exclusion"] = force.proposal_violations(p, first, proposal["values"])
        # Keep prior certificates explicitly, without recomputing their
        # conditioning envelopes or altering any already-frozen row.
        for var, bounds in zip(artifact["bindings"]["current_variables"], report["combined_enclosure_mps"]):
            p.row({var: 1}, bounds)
        added["new_rows"] += len(p.rows)-first
        added["shared_two_endpoint_force"] = details
        print(json.dumps({"stage": "two_endpoint_force_added", "rows": len(p.rows)-first,
            "proposal_violated_rows": len(details.get("numeric_proposal_violations_not_history_exclusion", []))}),
            file=sys.stderr, flush=True)
        return added
    def guarded(paths, path):
        result = previous.previous.previous.merge_guarded_sources(guards(paths, path),
                    report["source_and_input_sha256"], sha, need)
        for file, digest in ((args.signed_prior, args.signed_prior_sha256),
                             (artifact_path, prior_proof["artifact_sha256"]),
                             *(([(args.diagnostic_proposal, args.diagnostic_proposal_sha256)]) if proposal is not None else [])):
            need(sha(file) == digest, "force continuation input changed")
            result[str(file.resolve())] = digest
        return result
    try:
        previous.signed.append_closure, audit.guards = extended, guarded
        sys.argv = [argv[0], *base, *rest];previous.main()
    finally:previous.signed.append_closure, audit.guards, sys.argv = append, guards, argv


if __name__ == "__main__":main()
