#!/usr/bin/env python3
"""Bind an interval audit to the EXACT frozen eight-factor contract and curve.

The numerical fitter, candidate metadata and low-level interval auditor cannot
choose a different sequence, query, error context, geometry or support set.
This is artifact admission to a development study, never control admission.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path


def need(test,message):
    if not test:raise ValueError(message)


def load(data):
    def unique(items):
        out = {}
        for key,value in items:need(key not in out,"duplicate JSON key");out[key] = value
        return out
    return json.loads(data,object_pairs_hook=unique,parse_constant=lambda _:(_ for _ in ()).throw(ValueError("nonfinite JSON")))


def scope(candidate,bundle,frames,packet_header):
    need(candidate["kind"] == "sensor_constructed_retained_history_not_validated_or_qualified" and
         candidate["control_admission"] is False and candidate["physical_operations"] is False and
         candidate["truth_trajectory_read"] is False and candidate["candidate_family_replaces_all_explanations"] is False,
         "wrong construction scope/authority")
    for key in ("sequence","source_trace_sha256","attitude_error_factor"):
        need(candidate[key] == bundle[key],"frozen construction context changed")
    expected = list(range(bundle["sequence"]-7,bundle["sequence"]+1))
    need(candidate["selected_flow_sequences"] == expected and [r["sequence"] for r in frames] == expected,
         "different/partial original factors")
    need(all(a["latest_end_us"] == b["nodes"][0]["time_us"] and a["evaluated_us"] < b["evaluated_us"] for a,b in zip(frames,frames[1:])),
         "gapped/reordered original history")
    need(candidate["query_us"] == bundle["query_us_unchanged"] == frames[-1]["evaluated_us"] and
         candidate["end_us"] == frames[-1]["latest_end_us"] and candidate["flow_start_us"] == frames[0]["nodes"][0]["time_us"],
         "retimed/shortened construction")
    need(candidate["geometry"] == packet_header["geometry"] and packet_header["source_trace_sha256"] == bundle["source_trace_sha256"],"geometry/source changed")
    knots = candidate["knots"]
    need(2 <= len(knots) <= 64 and knots[0]["time_us"] == candidate["start_us"] and knots[-1]["time_us"] == candidate["query_us"],"curve domain/count")
    previous = 0
    for row in knots:
        need(type(row["time_us"]) is int and row["time_us"] > previous,"duplicate/invalid knot time")
        previous = row["time_us"]
        for key,n in (("position",3),("velocity",3),("acceleration",3),("raw_quaternion",4),("raw_quaternion_dot",4),("raw_quaternion_ddot",4)):
            need(len(row[key]) == n and all(type(v) in (int,float) and math.isfinite(v) for v in row[key]),"curve coefficient dimensions/finiteness")
    return {"frozen_context_matches":True,"all_eight_original_factors_retained":True,
            "query_and_geometry_unchanged":True,"earlier_epoch_extension_proved":False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("candidate","interval-report"):
        parser.add_argument("--"+name,required=True,type=Path);parser.add_argument("--"+name+"-sha256",required=True)
    args = parser.parse_args();guards = {}
    def read(path,digest):
        path = Path(path).resolve();data = path.read_bytes()
        need(hashlib.sha256(data).hexdigest() == digest,"source/artifact checksum mismatch")
        need(str(path) not in guards or guards[str(path)] == digest,"conflicting guard")
        guards[str(path)] = digest;return data
    candidate = load(read(args.candidate,args.candidate_sha256));report = load(read(args.interval_report,args.interval_report_sha256))
    need(report["kind"] == "independent_retained_history_interval_validation_not_qualification" and
         report["sampled_peaks_used_as_proof"] is False and report["truth_trajectory_read"] is False and
         report["control_admission"] is False and report["source_and_input_sha256"].get(str(args.candidate.resolve())) == args.candidate_sha256,
         "unbound/non-interval validation report")
    for container in (candidate,report):
        for path,digest in container["source_and_input_sha256"].items():read(path,digest)
    paths = candidate["input_paths"]
    need(set(paths) == {"bundle","graph","packets","force_report","parent","policy"},"unexpected construction inputs")
    bundle = load(read(paths["bundle"],candidate["source_and_input_sha256"][paths["bundle"]]))
    for name in ("graph","packets","force_report","parent"):
        need(candidate["source_and_input_sha256"].get(paths[name]) == bundle["source_and_input_sha256"].get(paths[name]),"input not in frozen model")
    for path,digest in bundle["source_and_input_sha256"].items():read(path,digest)
    graph = [load(row) for row in Path(paths["graph"]).read_bytes().splitlines()]
    packets = [load(row) for row in Path(paths["packets"]).read_bytes().splitlines()]
    frames = [r for r in graph[1:-1] if bundle["sequence"]-7 <= r["sequence"] <= bundle["sequence"]]
    checked = scope(candidate,bundle,frames,packets[0])
    need(report["sequence"] == candidate["sequence"] and report["attitude_error_factor"] == candidate["attitude_error_factor"],"interval report context changed")
    low_level = Path(__file__).resolve().parent/"check_native_constructed_history.py"
    need(report["source_and_input_sha256"].get(str(low_level)) == hashlib.sha256(low_level.read_bytes()).hexdigest(),"unknown low-level interval checker")
    guards[str(Path(__file__).resolve())] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    for path,digest in guards.items():need(hashlib.sha256(Path(path).read_bytes()).hexdigest() == digest,"input changed during verification")
    return {"schema_version":1,"kind":"frozen_scope_and_interval_retained_history_validation_not_qualification",
        **checked,"all_selected_constraints_validated":report["all_selected_constraints_validated"],"failures":report["failures"],
        "query_velocity_interval_mps":report["query_velocity_interval_mps"],"sequence":candidate["sequence"],
        "attitude_error_factor":candidate["attitude_error_factor"],"source_and_input_sha256":guards,
        "physical_robot_feasibility":"unresolved","whole_model_uniqueness_proved":False,"control_admission":False,"physical_operations":False}


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
