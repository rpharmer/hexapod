#!/usr/bin/env python3
"""Independent exact polynomial-source containment, never observer input/admission."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path

import audit_native_motion_enclosure as motion
import audit_native_source_closure as reference


def need(value, reason):
    if not value:raise ValueError(reason)


def body_velocity(knot):
    # Exact normalized quaternion rotation; independent of the LP graph.
    w,x,y,z = map(F,knot["quaternion"])
    n = w*w+x*x+y*y+z*z
    need(n > 0,"singular source orientation")
    rotation = [[w*w+x*x-y*y-z*z,2*(x*y-w*z),2*(x*z+w*y)],
                [2*(x*y+w*z),w*w-x*x+y*y-z*z,2*(y*z-w*x)],
                [2*(x*z-w*y),2*(y*z+w*x),w*w-x*x-y*y+z*z]]
    velocity = list(map(F,knot["velocity"]))
    return [sum(rotation[j][i]*velocity[j] for j in range(3))/n for i in range(3)]


def at(knots,time_us):
    """Legacy BODY-axis reference utility; not the fixed-local graph target."""
    matching = [k for k in knots if k["time_us"] == time_us]
    if len(matching) == 1:
        return body_velocity(matching[0])
    segments = [(left,right) for left,right in zip(knots,knots[1:]) if left["time_us"] < time_us < right["time_us"]]
    need(len(segments) == 1,"source query outside verified polynomial support")
    left,right = segments[0]
    pc,qc,dt = reference.reference_segment(left,right)
    u = F(time_us-left["time_us"],right["time_us"]-left["time_us"])
    velocity = [sum(j*pc[j][axis]*u**(j-1) for j in range(1,6))/dt for axis in range(3)]
    quaternion = [sum(qc[j][axis]*u**j for j in range(6)) for axis in range(4)]
    return body_velocity({"quaternion":quaternion,"velocity":velocity})


def local_velocity_at(knots,time_us):
    """Exact FIXED-local velocity for the pinned identity local_from_vendor replay."""
    matching = [k for k in knots if k["time_us"] == time_us]
    if len(matching) == 1:return list(map(F,matching[0]["velocity"]))
    segments = [(a,b) for a,b in zip(knots,knots[1:]) if a["time_us"] < time_us < b["time_us"]]
    need(len(segments) == 1,"source query outside verified polynomial support")
    first,last = segments[0];pc,_,dt = reference.reference_segment(first,last)
    u = F(time_us-first["time_us"],last["time_us"]-first["time_us"])
    return [sum(j*pc[j][axis]*u**(j-1) for j in range(1,6))/dt for axis in range(3)]


def check(report, export, trace, closure):
    need(report["kind"] == "calibrated_historical_conditioning_pilot_not_qualification" and
         report["control_admission"] is False,"wrong changed-contract report")
    header,knots,_,footer = motion.load_verified_motion(export,trace)
    need(header["source_trace_sha256"] == report["source_trace_sha256"] == closure["source_trace_sha256"] and
         footer["payload_sha256"] == closure["export_payload_sha256"],"independent source/compatibility identity mismatch")
    actual = local_velocity_at(knots,report["query_us_unchanged"]);rows = []
    for row in report["results"]:
        if row["status"] != "hypothetical_conditional_outer_bound_not_qualification":continue
        need(row["original_source_compatible"] is True,"incompatible source was scored")
        intervals = row["combined_enclosure"]
        need(len(intervals) == 2,"wrong planar enclosure dimension")
        for axis,(lo,hi) in enumerate(intervals):
            need(F(lo) <= actual[axis] <= F(hi),"exact independent source excluded by calibrated-history interval")
        rows.append({"factor":row["attitude_error_factor"],"axes_contained_without_epsilon":2})
    return {"schema_version":2,"kind":"calibrated_history_fixed_local_source_containment_not_qualification",
        "sequence":report["sequence"],"query_us":report["query_us_unchanged"],"checks":rows,
        "reference_local_velocity_exact":[[str(x.numerator),str(x.denominator)] for x in actual[:2]],
        "velocity_frame":"fixed_local_gravity_frame_identity_local_from_vendor_not_body",
        "reference_used_only_after_solve":True,"control_admission":False,"physical_operations":False}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("report","export","trace","source-closure"):
        p.add_argument("--"+name,required=True,type=Path)
        p.add_argument("--"+name+"-sha256",required=True)
    args = p.parse_args();guard = {}
    for name in ("report","export","trace","source_closure"):
        path = getattr(args,name).resolve();data = path.read_bytes()
        need(hashlib.sha256(data).hexdigest() == getattr(args,name+"_sha256"),name+" checksum mismatch")
        guard[path] = data
    report = json.loads(guard[args.report.resolve()])
    for name,digest in report["source_and_input_sha256"].items():
        path = Path(name)
        need(path.is_absolute() and hashlib.sha256(path.read_bytes()).hexdigest() == digest,"pilot source/input changed")
        guard[path] = path.read_bytes()
    need(report["source_and_input_sha256"].get(str(args.source_closure.resolve())) == args.source_closure_sha256,
         "unbound source-compatibility proof")
    tools = Path(__file__).resolve().parent
    adapter = tools.parent/"tests/support/native_qualification_adapter.hpp"
    need(hashlib.sha256(adapter.read_bytes()).hexdigest() ==
        "5adb63fcfed7cf85161beb51d0e3cd1b716bb8628f197d6b65689e3c19da0aa9","fixed-frame candidate declaration changed")
    for path in (adapter,tools/"replay_native_gait_packets.cpp",tools/"score_native_source_declaration.py",
                 tools.parent/"include/observation/native_geometry.hpp"):
        guard[path.resolve()] = path.read_bytes()
    for path in (Path(__file__).resolve(),Path(motion.__file__).resolve(),Path(motion.p.__file__).resolve(),
                 Path(reference.__file__).resolve()):
        guard[path] = path.read_bytes()
    result = check(report,guard[args.export.resolve()],guard[args.trace.resolve()],json.loads(guard[args.source_closure.resolve()]))
    need(all(path.read_bytes() == data for path,data in guard.items()),"source/input changed during independent check")
    result["source_and_input_sha256"] = {str(path):hashlib.sha256(data).hexdigest() for path,data in guard.items()}
    return result


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
