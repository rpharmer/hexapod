#!/usr/bin/env python3
"""Solver-free deterministic replay of every whole-window interval operation."""
import argparse
import json
from pathlib import Path

import audit_native_whole_window as driver


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report",type=Path,required=True);parser.add_argument("--report-sha256",required=True)
    for name in ("export","trace","source-closure"):
        parser.add_argument("--"+name,type=Path);parser.add_argument("--"+name+"-sha256")
    args = parser.parse_args()
    driver.frozen.need(driver.frozen.sha(args.report) == args.report_sha256,"report checksum mismatch")
    recorded = driver.frozen.load(args.report)
    for name,digest in recorded["source_and_input_sha256"].items():driver.frozen.need(driver.frozen.sha(name) == digest,"report input/source changed")
    paths = {k:Path(v) for k,v in recorded["input_paths"].items()}
    replay = driver.calculate(paths,recorded["bundle_sha256"],recorded["prior_sha256"])
    expected = {k:v for k,v in recorded.items() if k != "elapsed_s"}
    driver.frozen.need(replay == expected,"whole-window interval replay differs; do not admit the bound")
    result = {"kind":"whole_window_interval_replay_not_qualification","report_sha256":args.report_sha256,
        "all_interval_operations_exactly_replayed":True,"status":recorded["status"],
        "checker_sha256":driver.frozen.sha(__file__),"control_admission":False,"physical_operations":False}
    names = ("export","trace","source_closure")
    present = [getattr(args,name) is not None or getattr(args,name+"_sha256") is not None for name in names]
    driver.frozen.need(not any(present) or all(present),"post-solve source check needs all three guarded inputs")
    if any(present):
        # Imported only AFTER interval replay. No motion knots, positions,
        # velocities or orientations from this file ever enter the audit.
        import check_native_dependency_bounds as reference
        data = {}
        for name in names:
            path = getattr(args,name);driver.frozen.need(path and getattr(args,name+"_sha256") == driver.frozen.sha(path),"post-solve input checksum")
            data[name] = path.read_bytes()
        header,knots,_,footer = reference.reference.motion.load_verified_motion(data["export"],data["trace"])
        closure = driver.forces.load(data["source_closure"])
        bundle = driver.frozen.load(paths["bundle"])
        driver.frozen.need(bundle["source_and_input_sha256"].get(str(args.source_closure.resolve())) == args.source_closure_sha256 and
            header["source_trace_sha256"] == recorded["source_trace_sha256"] == closure["source_trace_sha256"] and
            footer["payload_sha256"] == closure["export_payload_sha256"],"unbound/crossed exact source")
        actual = reference.local_velocity_at(knots,recorded["query_us_unchanged"])
        driver.frozen.need(reference.contains(recorded["combined_enclosure_mps"],actual),"whole-window bound excludes exact fixed-local source")
        result["post_solve_source_check"] = {"axes_contained_without_epsilon":2,
            "local_velocity_exact":[[str(v.numerator),str(v.denominator)] for v in actual[:2]],
            "frame":"fixed_local_gravity_frame_not_rotating_body","reference_used_only_after_solve":True,
            "input_sha256":{str(getattr(args,name).resolve()):getattr(args,name+"_sha256") for name in names}}
        result["post_solve_source_checker_sha256"] = {str(Path(module.__file__).resolve()):driver.frozen.sha(module.__file__)
            for module in (reference,reference.reference,reference.reference.reference,reference.reference.motion,reference.reference.motion.p)}
        driver.frozen.need(all(getattr(args,name).read_bytes() == value for name,value in data.items()),"post-solve input changed")
    driver.frozen.need(driver.frozen.sha(args.report) == args.report_sha256 and
        all(driver.frozen.sha(name) == digest for name,digest in recorded["source_and_input_sha256"].items()),"report/input changed during replay")
    print(json.dumps(result,allow_nan=False))


if __name__ == "__main__":main()
