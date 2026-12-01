#!/usr/bin/env python3
"""Replay a frozen force stage, then append per-exposure necessary identities.

The prior's final exact source rebuild is captured, not approximated from its
stored numeric rows. Every inherited certificate is replayed first. Numerical
failure retains the strongest independently proved prior. Offline only.
"""
import argparse
import contextlib
import io
import json
from pathlib import Path
import sys
import time

import audit_native_force_transport as previous
from support import native_exposure_closure as exposure
from support import native_shared_moment_conic as conic
import audit_native_shared_footprint as base
import check_native_shared_footprint as checker


@contextlib.contextmanager
def capture_rebuild():
    """Observe the actual final rebuilt model; restore hooks on every exit."""
    reconstruct, geometry, verify = base.graph.reconstruct, base.graph.SharedGeometry, checker.verify
    captured = {}
    def rebuilt(context, paths, bundle):
        value = reconstruct(context, paths, bundle)
        captured.update(context=context, records=value[2])
        return value
    def made(*args, **kwargs):
        value = geometry(*args, **kwargs);captured["geometry"] = value
        return value
    def verified(report, artifact, p, current, blocks, bindings, added, prior):
        result = verify(report, artifact, p, current, blocks, bindings, added, prior)
        captured.update(report=report, artifact=artifact, p=p, current=current,
                        blocks=blocks, bindings=bindings, added=added)
        return result
    try:
        base.graph.reconstruct, base.graph.SharedGeometry, checker.verify = rebuilt, made, verified
        yield captured
    finally:base.graph.reconstruct, base.graph.SharedGeometry, checker.verify = reconstruct, geometry, verify


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--force-prior", required=True, type=Path);p.add_argument("--force-prior-sha256", required=True)
    p.add_argument("--check", action="store_true")
    p.add_argument("--report", type=Path);p.add_argument("--report-sha256")
    p.add_argument("--bundle-output", type=Path)
    args = p.parse_args();need, sha, load = base.old.frozen.need, base.old.frozen.sha, base.old.frozen.load
    need(sha(args.force_prior) == args.force_prior_sha256, "force prior checksum")
    prior = load(args.force_prior);prior_path = Path(prior["artifact"]["path"])
    need(prior["status"] == "certified_shared_closure_outer_bound" and
         "shared_two_endpoint_force" in prior["new_constraints"] and prior["control_admission"] is False and
         sha(prior_path) == prior["artifact"]["sha256"], "unscored/wrong force prior")
    frozen = load(prior_path);proof = prior["new_constraints"]["shared_two_endpoint_force"]["signed_prior_proof"]
    signed = load(proof["report"]);signed_path = Path(signed["artifact"]["path"])
    argv = sys.argv;started = time.monotonic()
    proposal_args = []
    # The optional proposal is a source-bound diagnostic, not part of the
    # physics. Reproduce its metadata exactly when it existed at capture.
    if "numeric_proposal_violations_not_history_exclusion" in prior["new_constraints"]["shared_two_endpoint_force"]:
        matches = []
        for name, digest in prior["source_and_input_sha256"].items():
            if name.endswith(".proposal.json"):
                value = load(name)
                if value.get("artifact_sha256") == sha(signed_path):matches.append((name, digest))
        need(len(matches) == 1, "ambiguous/missing guarded diagnostic proposal")
        proposal_args = ["--diagnostic-proposal", matches[0][0], "--diagnostic-proposal-sha256", matches[0][1]]
    try:
        sys.argv = [argv[0], "--signed-prior", proof["report"], "--signed-prior-sha256", proof["sha256"],
                    *proposal_args, "--check", "--report", str(args.force_prior),
                    "--report-sha256", args.force_prior_sha256]
        with capture_rebuild() as captured, contextlib.redirect_stdout(io.StringIO()) as output:
            previous.main()
        need(json.loads(output.getvalue())["rational_Gram_certificates_replayed"] == 4 and
             captured["artifact"]["rows_sha256"] == frozen["rows_sha256"], "missing final force-stage rebuild")
    finally:sys.argv = argv
    model, current, blocks, bindings = (captured[k] for k in ("p", "current", "blocks", "bindings"))
    geo, context = captured["geometry"], captured["context"]
    need(geo.p is model and geo.c == context and
         model.bounds == [tuple(x) for x in frozen["bounds"]] and
         base.graph.psd.row_digest(model.rows) == frozen["rows_sha256"], "captured another model stage")
    guard = dict(prior["source_and_input_sha256"])
    guard.update({str(args.force_prior.resolve()): args.force_prior_sha256,
                  str(prior_path.resolve()): sha(prior_path)})
    for module in (sys.modules[__name__], exposure):
        file = Path(module.__file__).resolve();guard[str(file)] = sha(file)
    def validate():
        for name, digest in guard.items():need(sha(name) == digest, "exposure source/input changed")
    validate()
    details = exposure.append(model, context, geo.outer.limits,
                              captured["records"], geo, captured["added"])
    # Metadata includes the prior proof identity but never changes its rows.
    added = dict(captured["added"])
    details["force_prior_proof"] = {"report": str(args.force_prior.resolve()), "sha256": args.force_prior_sha256,
        "artifact": str(prior_path.resolve()), "artifact_sha256": sha(prior_path), "exact_Gram_certificates_replayed": 4}
    added["per_original_exposure_closure"] = details;added["new_rows"] += details["added_rows"]
    print(json.dumps({"stage": "per_exposure_closure_added", **{k:details[k] for k in ("added_rows", "added_variables")}}),
          file=sys.stderr, flush=True)
    if args.check:
        need(args.report and args.report_sha256 and not args.bundle_output and sha(args.report) == args.report_sha256,
             "guarded replay report required")
        report = load(args.report);path = Path(report["artifact"]["path"])
        need(sha(path) == report["artifact"]["sha256"], "exposure artifact checksum")
        artifact = load(path)
        need(report["source_and_input_sha256"] == artifact["source_and_input_sha256"] == guard and
             report["query_us_unchanged"] == context["query_us"] and
             report["source_trace_sha256"] == context["source_trace_sha256"] and
             report["attitude_error_factor"] == context["attitude_error_factor"], "changed exposure context/guards")
        result = checker.verify(report, artifact, model, current, blocks, bindings, added, prior)
        validate();print(json.dumps(dict(result, control_admission=False, physical_operations=False)))
        return
    need(args.bundle_output and not args.bundle_output.exists() and not args.report,
         "new bundle output required")
    certs, steps, intervals = [], [], [];failure = None
    try:
        oracle = conic.Oracle(model, blocks)
        for var in current:
            pair = []
            for sign in (1, -1):
                bound, info, _, cert = oracle.solve({var: 1}, sign)
                pair.append(bound);steps.append(info);certs.append(cert)
                print(json.dumps({"stage": "exposure_objective", "axis": len(intervals), "sign": sign, "bound": bound}),
                      file=sys.stderr, flush=True)
            intervals.append(pair)
        combined = [list(base.old.forces.a.intersection(a, b)) for a, b in zip(intervals, prior["combined_enclosure_mps"])]
        status = "certified_shared_closure_outer_bound"
    except (ValueError, RuntimeError) as error:
        failure = str(error);combined = prior["combined_enclosure_mps"];status = "unresolved_retain_prior"
    validate()
    artifact = dict(frozen, bindings=bindings, new_constraints=added, bounds=model.bounds,
        rows=base.stored_rows(model.rows), rows_sha256=base.graph.psd.row_digest(model.rows),
        certificates=certs, source_and_input_sha256=guard,
        prior_report=str(args.force_prior.resolve()), prior_sha256=args.force_prior_sha256)
    data = json.dumps(artifact, allow_nan=False, separators=(",", ":")).encode()
    with args.bundle_output.open("xb") as stream:stream.write(data)
    report = dict(prior, status=status, failure=failure, prior_enclosure_mps=prior["combined_enclosure_mps"],
        combined_enclosure_mps=combined, max_full_width_mps=base.graph.w.m.p.up(max(
            exposure.F(b)-exposure.F(a) for a, b in combined)), objective_results=steps,
        new_constraints=added, artifact={"path": str(args.bundle_output.resolve()), "sha256": sha(args.bundle_output)},
        source_and_input_sha256=guard, elapsed_s=time.monotonic()-started)
    print(json.dumps(report, allow_nan=False))


if __name__ == "__main__":main()
