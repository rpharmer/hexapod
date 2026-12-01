#!/usr/bin/env python3
"""Component image-rate pilot; --check independently rebuilds and replays it.

An inherited shared-core certificate is replayed before using its enclosure
for necessary backward conditioning. Original source-bound tools stay intact.
"""
import argparse
import sys
from pathlib import Path

import audit_native_shared_footprint as audit
import check_native_shared_footprint as checker
from support import native_component_image_rate as component


def merge_guarded_sources(current,inherited,sha,need):
    """Re-read inherited files; never overwrite a changed live hash with old data."""
    result = dict(current)
    for name,digest in inherited.items():
        actual = sha(name)
        need(actual == digest and (name not in result or result[name] == actual),
             "conditioning input/source changed during operation")
        result[name] = actual
    return result


def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--check",action="store_true")
    parser.add_argument("--conditioning-report",required=True,type=Path)
    parser.add_argument("--conditioning-sha256",required=True)
    args,rest = parser.parse_known_args()
    prepare,append,guards,argv = audit.prepare,audit.graph.append_closure,audit.guards,sys.argv
    need,sha = audit.old.frozen.need,audit.old.frozen.sha
    need(sha(args.conditioning_report) == args.conditioning_sha256,"conditioning report checksum")
    inherited = audit.old.frozen.load(args.conditioning_report)
    artifact_path = Path(inherited["artifact"]["path"])
    need(sha(artifact_path) == inherited["artifact"]["sha256"],"conditioning artifact checksum")
    artifact = audit.old.frozen.load(artifact_path)
    need(artifact["experiment"] == {"link_point_depth":False},"conditioning must be the useful shared core")
    need(artifact["source_and_input_sha256"] == inherited["source_and_input_sha256"],"crossed conditioning sources")
    for name,digest in inherited["source_and_input_sha256"].items():need(sha(name) == digest,"conditioning input/source changed")
    # Replay the old graph with its ORIGINAL implementation, before installing
    # the experimental hook. Numerical solve status is not inherited proof.
    p,current,blocks,bindings,added,prior,paths,context,_ = audit.build(Path(artifact["prior_report"]),artifact["prior_sha256"])
    checker.verify(inherited,artifact,p,current,blocks,bindings,added,prior)
    proof = {"report":str(args.conditioning_report.resolve()),"sha256":args.conditioning_sha256,
             "artifact":str(artifact_path.resolve()),"artifact_sha256":sha(artifact_path),
             "exact_Gram_certificates_replayed":4}

    def conditioned_prepare(path,digest):
        need(str(path.resolve()) == artifact["prior_report"] and digest == artifact["prior_sha256"],"crossed conditioning prior")
        old,paths,c,limits,receipts = prepare(path,digest)
        need(c == context,"conditioning context/query/errors changed")
        return dict(old,combined_enclosure_mps=inherited["combined_enclosure_mps"],component_conditioning_proof=proof),paths,c,limits,receipts

    def extended_guards(paths,path):
        result = merge_guarded_sources(guards(paths,path),inherited["source_and_input_sha256"],sha,need)
        for file in (args.conditioning_report,artifact_path):result[str(file.resolve())] = sha(file)
        return result

    try:
        audit.prepare,audit.graph.append_closure,audit.guards = conditioned_prepare,component.append_closure,extended_guards
        sys.argv = [argv[0],*rest]
        if args.check:checker.main()
        else:audit.main()
    finally:
        audit.prepare,audit.graph.append_closure,audit.guards,sys.argv = prepare,append,guards,argv


if __name__ == "__main__":main()
