#!/usr/bin/env python3
"""Guarded, offline whole-window footprint bound. No qualification/authority."""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import sys
import time

import audit_native_gait_force_graph as forces
from support import native_constructed_history as frozen
from support import native_historical_conditioning as history
from support import native_whole_window as window

PATHS = ("bundle","graph","packets","force_report","parent","policy","motion_report","force_norm_report","prior_report")
TOOLS = Path(__file__).resolve().parent
ADAPTER = TOOLS.parent/"tests/support/native_qualification_adapter.hpp"
# Freeze the audit's dependency closure before a post-solve checker imports
# any truth/reference code. Such imports must never become audit inputs.
SOURCE_FILES = frozenset(Path(filename).resolve() for module in tuple(sys.modules.values())
    if (filename := getattr(module,"__file__",None)) and Path(filename).resolve().is_relative_to(TOOLS)
    and Path(filename).name != "check_native_whole_window.py")


def prepare(paths,bundle_sha256,prior_sha256):
    frozen.need(set(paths) == set(PATHS),"missing/extra whole-window input")
    frozen.need(frozen.sha(ADAPTER) == "5adb63fcfed7cf85161beb51d0e3cd1b716bb8628f197d6b65689e3c19da0aa9","fixed-local frame declaration changed")
    frozen.need(frozen.sha(paths["bundle"]) == bundle_sha256 and frozen.sha(paths["prior_report"]) == prior_sha256,"changed frozen bundle/prior")
    context = frozen.context(*(paths[k] for k in ("bundle","graph","packets","force_report","parent","policy")))
    bundle = frozen.load(paths["bundle"]);prior = frozen.load(paths["prior_report"])
    frozen.need(prior["relaxed_extremum_bundle"] == {"path":str(paths["bundle"].resolve()),"sha256":bundle_sha256,
                  "bytes":paths["bundle"].stat().st_size,"physical_witness":False},"prior is not the frozen bound's report")
    frozen.need(prior["status"] in ("certified_Gram_outer_bounds_only","certified_partial_psd_outer_bounds_only") and
                prior["sequence"] == context["sequence"] and prior["source_trace_sha256"] == context["source_trace_sha256"] and
                prior["query_us_unchanged"] == context["query_us"] and
                F(prior["attitude_error_factor"]) == F(context["attitude_error_factor"]) and
                prior["control_admission"] is False,"wrong prior context/status")
    for name,digest in prior["source_and_input_sha256"].items():frozen.need(frozen.sha(name) == digest,"prior source/input changed")
    guards = bundle["source_and_input_sha256"]
    for key in ("motion_report","force_norm_report"):
        frozen.need(guards.get(str(paths[key].resolve())) == frozen.sha(paths[key]),"unbound declared cap input")
    graph = [json.loads(line) for line in paths["graph"].read_text().splitlines()]
    packets = [json.loads(line) for line in paths["packets"].read_text().splitlines()]
    history.canonical(graph[0],context["frames"])
    receipts = history.packet_admissions(context["frames"],packets)
    inputs = forces.force_inputs(frozen.load(paths["force_report"]),paths["force_report"].read_bytes(),
        paths["packets"].read_bytes(),paths["motion_report"].read_bytes(),graph[0],two_anchor=True)
    inputs = forces.refine_inputs(inputs,paths["force_norm_report"].read_bytes())
    proof = frozen.load(paths["motion_report"])["continuous_reference_bounds"]
    frozen.need(inputs["force_norm_bound_mps2"] == frozen.load(paths["parent"])["force_norm_bound_mps2"],"force cap changed")
    limits = {"angular_speed":context["model"]["attitude_rate_radps"],
        "angular_acceleration":max(f["angular_acceleration_bound_radps2"] for f in context["frames"]),
        "force_norm":inputs["force_norm_bound_mps2"],"range_rate":proof["range_rate_mps"],
        "body_acceleration":max(abs(v) for f in context["frames"] for e in f["edges"] for b in e["body_a"] for v in b)}
    for lo,hi in prior["combined_enclosure"]:window.box((lo,hi))
    return context,limits,prior,receipts


def source_guards(paths):
    files = set(SOURCE_FILES)|{ADAPTER.resolve()}|set(path.resolve() for path in paths.values())
    for path in (forces.POLICY,forces.NORM_POLICY):files.add(path.resolve())
    return {str(p):frozen.sha(p) for p in sorted(files)}


def calculate(paths,bundle_sha256,prior_sha256):
    context,limits,prior,receipts = prepare(paths,bundle_sha256,prior_sha256)
    guards = source_guards(paths)
    try:
        analysis = window.audit(context,limits,prior["combined_enclosure"])
        new = list(map(window.box,analysis["current_velocity_enclosure_mps"]))
        combined = [window.intersect(a,window.box(b)) for a,b in zip(new,prior["combined_enclosure"])]
        combined = window.intervals(combined)
        improved = any(F(b)-F(a) < F(y)-F(x) for (a,b),(x,y) in zip(combined,prior["combined_enclosure"]))
        status = "certified_interval_intersection" if improved else "no_gain_retain_prior"
        failure = None
    except ValueError as error:
        analysis,combined,status,failure = None,prior["combined_enclosure"],"unresolved_retain_prior",str(error)
    frozen.need(source_guards(paths) == guards,"input/source changed during bound")
    return {"schema_version":1,"kind":"whole_window_ground_footprint_outer_bound_not_qualification",
        "sequence":context["sequence"],"source_trace_sha256":context["source_trace_sha256"],
        "attitude_error_factor":context["attitude_error_factor"],"query_us_unchanged":context["query_us"],
        "status":status,"failure":failure,"analysis":analysis,"declared_limits":limits,"original_receipts":receipts,
        "prior_enclosure_mps":prior["combined_enclosure"],"combined_enclosure_mps":combined,
        "max_full_width_mps":window.m.p.up(max(F(hi)-F(lo) for lo,hi in combined)),
        "input_paths":{k:str(v.resolve()) for k,v in paths.items()},"bundle_sha256":bundle_sha256,"prior_sha256":prior_sha256,
        "source_and_input_sha256":guards,"true_source_trajectory_read":False,
        "all_retained_explanations_preserved_as_necessary_outer_relaxation":True,
        "hypothetical_force_integrals_are_extra_measurements":True,"earlier_epoch_extension_proved":False,
        "physical_model_calibration_proved":False,"uncertainty_qualified":False,"control_admission":False,"physical_operations":False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in PATHS:parser.add_argument("--"+name.replace("_","-"),type=Path,required=True)
    parser.add_argument("--bundle-sha256",required=True);parser.add_argument("--prior-sha256",required=True)
    args = parser.parse_args();started = time.monotonic()
    result = calculate({name:getattr(args,name) for name in PATHS},args.bundle_sha256,args.prior_sha256)
    result["elapsed_s"] = time.monotonic()-started
    print(json.dumps(result,allow_nan=False))


if __name__ == "__main__":main()
