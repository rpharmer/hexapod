#!/usr/bin/env python3
"""Sensor-conditioned coefficient-change pilot, or --check exact replay.

Both the shared-core and component-prior certificates are replayed. The
strongest inherited interval survives any unresolved numerical solve.
"""
import argparse
import contextlib
import io
import json
from pathlib import Path
import sys

import audit_native_component_image_rate as previous
from support import native_coefficient_change as change


@contextlib.contextmanager
def strengthened_scope(prior_report,prior_artifact,proof):
    audit,checker = previous.audit,previous.checker
    prepare,guards = audit.prepare,audit.guards
    need,sha = audit.old.frozen.need,audit.old.frozen.sha
    def strengthened_prepare(path,digest):
        need(str(path.resolve()) == prior_artifact["prior_report"] and digest == prior_artifact["prior_sha256"],"crossed component prior")
        old,paths,c,limits,receipts = prepare(path,digest)
        need(prior_report["sequence"] == c["sequence"] and prior_report["query_us_unchanged"] == c["query_us"] and
             prior_report["attitude_error_factor"] == c["attitude_error_factor"] and
             prior_report["source_trace_sha256"] == c["source_trace_sha256"],"component prior context changed")
        bounds = prior_report["combined_enclosure_mps"]
        need(all(a <= x <= y <= b for (a,b),(x,y) in zip(old["combined_enclosure_mps"],bounds)),"component prior not nested")
        return dict(old,combined_enclosure_mps=bounds,coefficient_conditioning_proof=proof),paths,c,limits,receipts
    def strengthened_guards(paths,path):
        result = previous.merge_guarded_sources(guards(paths,path),prior_report["source_and_input_sha256"],sha,need)
        for key in ("report","artifact"):
            file = Path(proof[key]);actual = sha(file)
            need(actual == proof["sha256" if key == "report" else "artifact_sha256"],"component prior changed during operation")
            result[str(file.resolve())] = actual
        return result
    try:
        audit.prepare,audit.guards = strengthened_prepare,strengthened_guards
        yield
    finally:audit.prepare,audit.guards = prepare,guards


def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--component-prior",required=True,type=Path)
    parser.add_argument("--component-prior-sha256",required=True)
    args,rest = parser.parse_known_args()
    need,sha = previous.audit.old.frozen.need,previous.audit.old.frozen.sha
    need(sha(args.component_prior) == args.component_prior_sha256,"component prior checksum")
    prior = previous.audit.old.frozen.load(args.component_prior)
    artifact_path = Path(prior["artifact"]["path"])
    need(sha(artifact_path) == prior["artifact"]["sha256"],"component prior artifact checksum")
    artifact = previous.audit.old.frozen.load(artifact_path)
    inherited = prior["new_constraints"]["conditioning_proof"]
    base_args = ["--conditioning-report",inherited["report"],"--conditioning-sha256",inherited["sha256"]]
    argv = sys.argv
    # Rebuild/replay the previous component graph before any new hook is
    # installed. The replay output is proof metadata, not numerical status.
    try:
        sys.argv = [argv[0],"--check",*base_args,"--report",str(args.component_prior),"--report-sha256",args.component_prior_sha256]
        with contextlib.redirect_stdout(io.StringIO()) as output:previous.main()
        replay = json.loads(output.getvalue())
        need(replay["rational_Gram_certificates_replayed"] == 4,"missing component prior certificates")
    finally:sys.argv = argv
    proof = {"report":str(args.component_prior.resolve()),"sha256":args.component_prior_sha256,
             "artifact":str(artifact_path.resolve()),"artifact_sha256":sha(artifact_path),
             "exact_Gram_certificates_replayed":4}
    audit,checker = previous.audit,previous.checker
    append,run,check = previous.component.append_closure,audit.main,checker.main
    def strengthened_run():
        with strengthened_scope(prior,artifact,proof):run()
    def strengthened_check():
        with strengthened_scope(prior,artifact,proof):check()
    try:
        previous.component.append_closure,audit.main,checker.main = change.append_closure,strengthened_run,strengthened_check
        sys.argv = [argv[0],*base_args,*rest]
        previous.main()
    finally:
        previous.component.append_closure,audit.main,checker.main,sys.argv = append,run,check,argv


if __name__ == "__main__":main()
