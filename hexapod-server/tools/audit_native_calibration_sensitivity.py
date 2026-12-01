#!/usr/bin/env python3
"""C2 hypothetical angular-calibration sensitivity, not qualification.

Rebuild coupled angular/force/gyro/camera hulls under a nested attitude-error
hypothesis. Original conservative projected inputs remain necessary bounds.
This is a partial conservative sensitivity, not a recalibrated physical source.
"""
import argparse
import copy
from fractions import Fraction as F
from pathlib import Path
import json
import time

import audit_native_gait_force_graph as a
import audit_native_attitude_norm as norm
from support import native_shared_angular_graph as angular
from support import native_temporal_angular_graph as temporal


FAMILIES = {"attitude": "attitude_base_error_rad",
            "imu-mount": "imu_mount_angle_error_rad",
            "camera-mount": "camera_mount_angle_error_rad"}


def hypothesis(model, factor, family="attitude"):
    a.a.require(factor in (F(1), F(3, 4), F(1, 2), F(1, 4)), "unsupported hypothesis level")
    a.a.require(family in FAMILIES, "unsupported calibration family")
    key=FAMILIES[family]
    result = copy.deepcopy(model)
    result[key] = float(F(model[key])*factor)
    expected = dict(result);expected[key] = model[key]
    a.a.require(expected == model, "unrelated calibration/motion assumption changed")
    return result


def compatible(closure, target):
    a.a.require(closure["full_packet_motion_contract_certified"] is True and
                closure["zero_injected_noise_point_source_only"] is True and
                closure["observer_invoked"] is False and closure["control_admission"] is False,
                "unsupported source compatibility proof")
    error = F(closure["numerical_plus_time_residual_norm_bounds"]["attitude_angle_rad"])
    return error <= F(target)


def challenge(solver=False, family="attitude"):
    model = {"attitude_base_error_rad": .004, "reference_angle_error_rad": .001, "unchanged": [1, 2],
             "imu_mount_angle_error_rad":.001,"camera_mount_angle_error_rad":.001}
    for chosen in FAMILIES:
        for factor in (F(1), F(3, 4), F(1, 2), F(1, 4)):
            changed = hypothesis(model, factor, chosen)
            a.a.require(changed["reference_angle_error_rad"] == model["reference_angle_error_rad"] and
                        changed["unchanged"] == model["unchanged"], "hypothesis leaked to other parameters")
    proof = {"full_packet_motion_contract_certified":True,"zero_injected_noise_point_source_only":True,
             "observer_invoked":False,"control_admission":False,"numerical_plus_time_residual_norm_bounds":{"attitude_angle_rad":.002}}
    a.a.require(compatible(proof,.003) and not compatible(proof,.001), "incompatible tighter source was scored")
    for wrong in (F(0), F(2)):
        try:hypothesis(model,wrong)
        except ValueError:pass
        else:raise ValueError("unsupported/widened hypothesis accepted")
    rows = []
    if solver:
        import audit_native_temporal_angular_graph as source
        from support import native_small_angle_lift as l
        for nonzero in (False, True):
            context,frames,attitudes,old_model,forces,sources = source.fixture(nonzero)
            actual = (F(1,1000),F(-1,500),F(1,1000)) if nonzero else (F(0),)*3
            for factor in (F(1),F(3,4),F(1,2),F(1,4)):
                changed = hypothesis(old_model,factor,family)
                cap = F(changed["attitude_base_error_rad"])
                row = {"nonzero_attitude_error_source":nonzero,"factor":str(factor),"family":family,
                       "mount_error_source":"nominal_zero_mount_error_only"}
                if sum(x*x for x in actual) > l.radius(cap)**2:
                    row["status"] = "fixed_source_incompatible_not_scored";rows.append(row);continue
                base = a.a.h.HorizonProgram
                try:
                    a.a.h.HorizonProgram = norm.NormProgram
                    p,current,_ = temporal.build(context,frames,attitudes,changed,forces,30,common_moment_refinement=True)
                    truth = sources[2][0](frames[-1]["evaluated_us"])[2]
                    for axis,var in enumerate(current):
                        lo,_ = p.solve({var:1});hi,_ = p.solve({var:1},-1)
                        a.a.require(F(lo) <= truth[axis] <= F(hi), "tighter compatible hypothesis excluded continuous source")
                    fixed = source.consistency_witness(sources);seen=set()
                    bounds = l.rounded_box(-l.radius(cap+F(changed["reference_angle_error_rad"])),
                                           l.radius(cap+F(changed["reference_angle_error_rad"])))
                    def witness(program,state,frame):
                        fixed(program,state,frame)
                        for variable,box in enumerate(program.bounds):
                            if box == bounds and variable not in seen:
                                value = actual[len(seen)%3];seen.add(variable)
                                program.row({variable:1},l.rounded_box(value,value))
                    p,current,_ = temporal.build(context,frames,attitudes,changed,forces,30,witness=witness,common_moment_refinement=True)
                    a.a.require(len(seen)==27, "acquisition-error sharing changed")
                    p.solve({current[0]:1})
                finally:a.a.h.HorizonProgram = base
                row["status"] = "continuous_source_and_fixed_state_consistent";rows.append(row)
    print(json.dumps({"kind":"C2_nested_hypothesis_challenge_not_qualification","rows":rows,
                      "source_incompatibility_not_scored":True,"family":family,
                      "nonzero_mount_error_challenge_complete":False,
                      "control_admission":False,"physical_operations":False},allow_nan=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    parser.add_argument("--family",choices=tuple(FAMILIES),default="attitude")
    for name in ("report", "baseline", "graph", "packets", "force-report", "motion-report", "force-norm-report", "source-closure"):
        parser.add_argument("--"+name, type=Path)
    parser.add_argument("--report-sha256");parser.add_argument("--sequence",type=int)
    args = parser.parse_args()
    if args.self_test or args.self_test_solver:
        challenge(args.self_test_solver,args.family);raise SystemExit(0)
    names = ("report", "baseline", "graph", "packets", "force_report", "motion_report", "force_norm_report", "source_closure")
    paths = [getattr(args,key) for key in names]
    a.a.require(all(p is not None for p in paths), "all explicit baseline/source paths required")
    paths += [Path(__file__)]
    guard = {str(p.resolve()):a.sha(p.read_bytes()) for p in paths}
    data = args.report.read_bytes();report = a.load(data);baseline = a.load(args.baseline.read_bytes())
    a.a.require(a.sha(data) == args.report_sha256 and report["common_physical_moments"] is True and report["temporal_exposures"] == 2 and
                report["failures"] == [] and report["control_admission"] is False, "wrong E35 parent/checksum")
    parent_guard = report["source_and_input_sha256"]
    a.a.require(all(a.sha(Path(p).read_bytes()) == digest for p,digest in parent_guard.items()), "parent source/input changed")
    a.a.require(all(parent_guard.get(str(p.resolve())) == a.sha(p.read_bytes()) for p in paths[2:8]), "unbound source inputs")
    a.a.require(baseline["pilot_sha256"] == a.sha(data) and baseline["sequence"] == args.sequence and
                baseline["auditor_sha256"] == a.sha(Path(norm.__file__).read_bytes()), "baseline context/source mismatch")
    header,frames = a.a.validate([a.load(row) for row in args.graph.read_bytes().splitlines()])
    index = next((k for k,frame in enumerate(frames) if frame["sequence"] == args.sequence), None)
    a.a.require(index is not None and args.sequence in report["selected_sequence_ids"], "unscored original query")
    history = frames[max(0,index-1):index+1]
    fdata,pdata,mdata = args.force_report.read_bytes(),args.packets.read_bytes(),args.motion_report.read_bytes()
    inputs = a.refine_inputs(a.force_inputs(a.load(fdata),fdata,pdata,mdata,header),args.force_norm_report.read_bytes())
    raw = {row["start_us"]:row for row in inputs["observations"]}
    projected = {row["start_us"]:row for row in report["projection"]["rows"]}
    forces = {}
    for frame in history:
        chosen = a.selected(frame,projected)
        forces[frame["sequence"]] = {"projected":chosen,"raw":[raw[row["start_us"]] for row in chosen]}
    attitudes = angular.source_index([a.load(row) for row in pdata.splitlines()])
    closure = a.load(args.source_closure.read_bytes())
    a.a.require(closure["source_trace_sha256"] == report["source_trace_sha256"], "compatibility proof source mismatch")
    model,cap = report["projection"]["lift_model"],inputs["force_norm_bound_mps2"]
    results = [];started = time.perf_counter()
    for level,factor in enumerate((F(1),F(3,4),F(1,2),F(1,4))):
        changed = hypothesis(model,factor,args.family)
        row = {"hypothetical_analysis_profile":2300+100*tuple(FAMILIES).index(args.family)+level,
               "family":args.family,"changed_parameter":FAMILIES[args.family],"error_factor":str(factor),
               "changed_error_rad":changed[FAMILIES[args.family]],
               "attitude_base_error_rad":changed["attitude_base_error_rad"],"reference_error_unchanged_rad":changed["reference_angle_error_rad"],
               "source_compatible":compatible(closure,changed["attitude_base_error_rad"])}
        if args.family=="attitude": row["attitude_error_factor"]=str(factor)
        else: row["source_compatibility_scope"]="guarded zero-injected-noise nominal-mount source; not measured physical alignment"
        if not row["source_compatible"]:
            row["status"] = "incompatible_not_scored";results.append(row);continue
        base = a.a.h.HorizonProgram
        try:
            a.a.h.HorizonProgram = norm.NormProgram
            p,current,_ = temporal.build(header,history,attitudes,changed,forces,cap,common_moment_refinement=True)
        finally:a.a.h.HorizonProgram = base
        solved = a.solve_program(p,current,time.perf_counter())
        for axis,old in zip(solved["axes"],baseline["same_ball_polytope"]["axes"]):
            axis["same_packet_broader_hypothesis_intersection"] = old["enclosure"]
            axis["enclosure"] = list(a.a.intersection(axis["enclosure"],old["enclosure"]))
        if factor == 1:
            a.a.require([x["enclosure"] for x in solved["axes"]] == [x["enclosure"] for x in baseline["same_ball_polytope"]["axes"]],
                        "unchanged hypothesis failed exact baseline reproduction")
        row.update(status="hypothetical_partial_outer_graph_only",solve=solved);results.append(row)
    a.a.require(guard == {str(p.resolve()):a.sha(p.read_bytes()) for p in paths} and
                all(a.sha(Path(p).read_bytes()) == digest for p,digest in parent_guard.items()), "sources changed during sensitivity")
    print(json.dumps({"schema_version":1,"kind":"C2_angular_calibration_partial_sensitivity_not_qualification",
        "family":args.family,
        "sequence":args.sequence,"source_trace_sha256":report["source_trace_sha256"],"results":results,
        "changed_assumptions":["hypothetical "+FAMILIES[args.family]+" only"],
        "unchanged_original_projected_outer_inputs_retained":True,"source_scope":"zero-injected-noise synthetic reference only",
        "physical_calibration_or_accuracy_proved":False,"E36_pair_reaudited_under_new_hypothesis":False,
        "nonzero_mount_error_challenge_complete":False,
        "source_and_input_sha256":guard,"parent_guards_verified":True,"elapsed_s":time.perf_counter()-started,
        "control_admission":False,"physical_operations":False},allow_nan=False))
