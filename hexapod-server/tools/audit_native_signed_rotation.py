#!/usr/bin/env python3
"""Signed gyro transport continuation; --check rebuilds and replays proofs."""
import argparse
import contextlib
import io
import json
from pathlib import Path
import sys

import audit_native_coefficient_change as previous
from support import native_signed_rotation as signed


@contextlib.contextmanager
def strongest_scope(report,artifact,proof):
    audit = previous.previous.audit;prepare,guards = audit.prepare,audit.guards
    need,sha = audit.old.frozen.need,audit.old.frozen.sha
    def prepared(path,digest):
        need(str(path.resolve()) == artifact["prior_report"] and digest == artifact["prior_sha256"],"crossed coefficient prior")
        old,paths,c,limits,receipts = prepare(path,digest)
        need(report["sequence"] == c["sequence"] and report["query_us_unchanged"] == c["query_us"] and
             report["attitude_error_factor"] == c["attitude_error_factor"] and
             report["source_trace_sha256"] == c["source_trace_sha256"],"coefficient prior context changed")
        bounds = report["combined_enclosure_mps"]
        need(all(a <= x <= y <= b for (a,b),(x,y) in zip(old["combined_enclosure_mps"],bounds)),"coefficient prior not nested")
        return dict(old,combined_enclosure_mps=bounds,rotation_conditioning_proof=proof),paths,c,limits,receipts
    def guarded(paths,path):
        result = previous.previous.merge_guarded_sources(guards(paths,path),report["source_and_input_sha256"],sha,need)
        for key in ("report","artifact"):
            file = Path(proof[key]);actual = sha(file)
            need(actual == proof["sha256" if key == "report" else "artifact_sha256"],"coefficient prior changed during operation")
            result[str(file.resolve())] = actual
        return result
    try:
        audit.prepare,audit.guards = prepared,guarded
        yield
    finally:audit.prepare,audit.guards = prepare,guards


def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--coefficient-prior",required=True,type=Path)
    parser.add_argument("--coefficient-prior-sha256",required=True)
    args,rest = parser.parse_known_args();audit = previous.previous.audit
    need,sha = audit.old.frozen.need,audit.old.frozen.sha
    need(sha(args.coefficient_prior) == args.coefficient_prior_sha256,"coefficient prior checksum")
    report = audit.old.frozen.load(args.coefficient_prior);path = Path(report["artifact"]["path"])
    need(sha(path) == report["artifact"]["sha256"],"coefficient prior artifact checksum")
    artifact = audit.old.frozen.load(path)
    need(report["new_constraints"].get("sensor_conditioned_coefficient_change") is True and
         not report["new_constraints"].get("signed_gyro_rotation_transport"),"expected the frozen coefficient-change stage")
    inherited = report["new_constraints"]["coefficient_conditioning_proof"]
    base_args = ["--component-prior",inherited["report"],"--component-prior-sha256",inherited["sha256"]]
    argv = sys.argv
    try:
        sys.argv = [argv[0],*base_args,"--check","--report",str(args.coefficient_prior),"--report-sha256",args.coefficient_prior_sha256]
        with contextlib.redirect_stdout(io.StringIO()) as output:previous.main()
        need(json.loads(output.getvalue())["rational_Gram_certificates_replayed"] == 4,"missing coefficient prior certificates")
    finally:sys.argv = argv
    proof = {"report":str(args.coefficient_prior.resolve()),"sha256":args.coefficient_prior_sha256,
             "artifact":str(path.resolve()),"artifact_sha256":sha(path),"exact_Gram_certificates_replayed":4}
    old_scope,append = previous.strengthened_scope,previous.change.append_closure
    @contextlib.contextmanager
    def scope(*args):
        with old_scope(*args):
            with strongest_scope(report,artifact,proof):yield
    try:
        previous.strengthened_scope,previous.change.append_closure = scope,signed.append_closure
        sys.argv = [argv[0],*base_args,*rest];previous.main()
    finally:previous.strengthened_scope,previous.change.append_closure,sys.argv = old_scope,append,argv


if __name__ == "__main__":main()
