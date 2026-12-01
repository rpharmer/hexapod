#!/usr/bin/env python3
"""Bounded sensor-only continuous-history construction, never qualification.

The fitting family has nominal shared calibration/bias, four initial-state
parameters and nine shared three-vector attitude-error controls. It retains
all eight flow factors and original raw/attitude/sonar supports. Independent
interval validation is required even when numerical fitting succeeds.
"""
import argparse
import json
import math
from pathlib import Path
import time

from support import native_constructed_history as h


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("bundle","graph","packets","force-report","parent","policy"):
        p.add_argument("--"+name,required=True,type=Path);p.add_argument("--"+name+"-sha256",required=True)
    p.add_argument("--output-dir",required=True,type=Path)
    p.add_argument("--fit-call-budget",type=int,default=384)
    args = p.parse_args();h.need(not args.output_dir.exists() and 64 <= args.fit_call_budget <= 512,"new output directory / bounded fit budget required")
    names = ("bundle","graph","packets","force_report","parent","policy")
    guards = {str(getattr(args,n).resolve()):getattr(args,n+"_sha256") for n in names}
    for name,digest in guards.items():h.need(h.sha(name) == digest,"input checksum mismatch")
    own = (Path(__file__).resolve(),Path(h.__file__).resolve())
    guards.update({str(path):h.sha(path) for path in own})
    context = h.context(*(getattr(args,n) for n in names));model = h.Model(context)
    import numpy as np
    from scipy.optimize import least_squares
    started = time.perf_counter();calls = 0;trials = [];best = None
    class Budget(Exception):pass
    def residual(x):
        nonlocal calls,best
        if calls >= args.fit_call_budget:raise Budget()
        calls += 1
        value = model.residual(x);maximum = float(np.max(np.abs(value)))
        if best is None or maximum < best[0]:best = maximum,list(map(float,x)),calls
        # Proposal regularization only, not a physical constraint or admission.
        return np.r_[value,np.asarray(x[4:])/context["attitude_family_radius_rad"]*.01]
    z0 = next(row["values"][0] for row in context["supports"] if row["role"] == "sonar")+context["geometry"]["imu_origin_body_m"][2]-context["geometry"]["sonar_origin_body_m"][2]-context["geometry"]["range_bias_m"]
    low = [.08,-.8,-.8,-.5];high = [.3,.8,.8,.5]
    try:
        initial = least_squares(residual,[z0,0.,0.,0.],bounds=(low,high),max_nfev=24)
        trials.append({"family":"four_initial_state_parameters","parameters":initial.x.tolist(),
                       "max_scaled_numerical_residual":float(np.max(np.abs(model.residual(initial.x))))})
        initial_velocity = model.predictions(initial.x)[2]
        for index,row in enumerate(context["proposal_extrema"]):
            var,_ = row["objective"][0];seed = initial.x.copy();axis = index//2
            seed[1+axis] += row["values"][var]-initial_velocity[axis]
            seed = np.minimum(high,np.maximum(low,seed));value = residual(seed)
            trials.append({"family":"relaxed_velocity_initial_proposal_only","parameters":seed.tolist(),
                           "max_scaled_numerical_residual":float(np.max(np.abs(value)))})
        cap = context["attitude_family_radius_rad"]/math.sqrt(3.)
        while 3*h.F(cap)**2 > h.F(context["attitude_family_radius_rad"])**2:cap = math.nextafter(cap,0.)
        seed = [*initial.x,*([0.]*27)]
        fitted = least_squares(residual,seed,bounds=(low+[-cap]*27,high+[cap]*27),max_nfev=24,
                               x_scale=[.1,.1,.1,.1]+[context["attitude_family_radius_rad"]]*27)
        trials.append({"family":"shared_nine_node_attitude_error_function","parameters":fitted.x.tolist(),
                       "max_scaled_numerical_residual":float(np.max(np.abs(model.residual(fitted.x))))})
        budget_exhausted = False
    except Budget:budget_exhausted = True
    h.need(best is not None,"no finite construction proposal")
    maximum,parameters,best_call = best
    # A relaxed extremum is an initial-velocity proposal only. Do not feed
    # its unrelated products/accelerations into this one continuous history.
    relaxed = []
    for row in context["proposal_extrema"]:
        var,coefficient = row["objective"][0]
        relaxed.append({"sign":row["sign"],"variable":var,"coefficient":coefficient,"value":row["values"][var]})
    knots = model.knots(parameters);_,_,velocity = model.predictions(parameters)
    for name,digest in guards.items():h.need(h.sha(name) == digest,"source/input changed during construction")
    candidate = {"schema_version":1,"kind":"sensor_constructed_retained_history_not_validated_or_qualified",
        "source_trace_sha256":context["source_trace_sha256"],"sequence":context["sequence"],
        "start_us":context["start_us"],"flow_start_us":context["flow_start_us"],"end_us":context["end_us"],"query_us":context["query_us"],
        "attitude_error_factor":context["attitude_error_factor"],"geometry":context["geometry"],"knots":knots,
        "input_paths":{n:str(getattr(args,n).resolve()) for n in names},
        "parameters":parameters,"source_and_input_sha256":guards,"original_admissions_and_query_unchanged":True,
        "selected_flow_sequences":[f["sequence"] for f in context["frames"]],
        "relaxed_extrema_proposals":relaxed,"geometry_and_bias_nominal_in_family_only":True,
        "candidate_family_replaces_all_explanations":False,"earlier_epoch_extension_proved":False,
        "truth_trajectory_read":False,"control_admission":False,"physical_operations":False}
    report = {"schema_version":1,"kind":"retained_history_construction_numerical_screen_not_feasibility",
        "max_scaled_numerical_observation_residual":maximum,"numerical_observation_screen_pass":maximum <= 1.,
        "initial_only_and_richer_family_fits":trials,"best_call":best_call,"residual_calls_including_jacobians":calls,
        "call_budget":args.fit_call_budget,"budget_exhausted":budget_exhausted,"best_parameters":parameters,
        "query_velocity_mps":velocity.tolist(),"elapsed_s":time.perf_counter()-started,
        "integrals_are_hypothetical_observations_not_IMU_point_samples":True,"truth_trajectory_read":False,
        "all_time_or_quadrature_certificate":False,"physical_robot_feasibility":"unresolved",
        "source_and_input_sha256":guards,"control_admission":False,"physical_operations":False}
    args.output_dir.mkdir()
    (args.output_dir/"candidate.json").write_text(json.dumps(candidate,allow_nan=False)+"\n")
    report["candidate_sha256"] = h.sha(args.output_dir/"candidate.json")
    (args.output_dir/"report.json").write_text(json.dumps(report,allow_nan=False)+"\n")
    return report


if __name__ == "__main__":
    print(json.dumps(main(),allow_nan=False))
