#!/usr/bin/env python3
"""Bounded software-only selectivity study of conditional dynamics constraints.

Perturbations are EQUATION controls, not new integrated robot trajectories or
sensor witnesses. Settings are predeclared here; none are fit to observed error.
No physical parameter/error bound, encoder, torque or force measurement exists.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import time

import audit_native_committed_mechanics as mechanics

a = mechanics.a


def contract():
    return {"schema_version":1,"kind":"synthetic_conditional_dynamics_uncertainty_not_physical_bounds",
            "physical_bounds_available":False,"torque_scale":[.98,1.02],"impulse_scale":[.98,1.02],
            "bounds":{key:(1e-10 if key == "numerical_velocity_residual" else 0.) for key in mechanics.FIELDS}}


def run(records, model):
    started = time.perf_counter()
    checked = mechanics.audit(records,model)
    _,journal_report = mechanics.journal.uniform_source_view(records)
    mechanics.model_schema.validate(model)
    # Reuses the independently checked mechanics, not the old least-squares
    # force reconstruction. Every input transition remains in every case.
    results = [mechanics.transition(row,row["accepted_substeps"][0],model,records[0]) for row in records[1:-1]]
    cases = []
    for name in ("nominal", "shared_1pct_scales", "time_varying_scale_conflict",
                 "undeclared_acceleration_mismatch", "declared_acceleration_mismatch"):
        c = contract()
        if name == "declared_acceleration_mismatch":
            c["bounds"]["unmodelled_acceleration_component_bound"] = .25
        polygon = mechanics.initial_polygon(c)
        individually_empty = 0;first_empty = None;constraints = 0
        for index,(outer,result) in enumerate(zip(records[1:-1],results)):
            value = copy.copy(result)
            if name in ("shared_1pct_scales","time_varying_scale_conflict"):
                alpha = .99 if name == "time_varying_scale_conflict" and index >= len(results)//2 else 1.01
                value["observed"] = [alpha*x+.99*y for x,y in zip(result["torque_velocity"],result["contact_velocity"])]
            elif "acceleration_mismatch" in name:
                value["observed"] = [x+result["dt_s"]*.2*(1 if (index+k)%2 else -1)
                                     for k,x in enumerate(result["observed"])]
            context = mechanics.error_context(value,c)
            radii = [mechanics.radius(outer,value,c,k,context) for k in range(24)]
            single,_ = mechanics.intersect_transition(mechanics.initial_polygon(c),value,radii)
            individually_empty += not bool(single)
            if polygon:
                polygon,failed = mechanics.intersect_transition(polygon,value,radii)
                if failed is not None:first_empty = {"index":index,"component":failed}
            constraints += 48
        nonempty = bool(polygon)
        expected = name in ("nominal","shared_1pct_scales","declared_acceleration_mismatch")
        a.need(nonempty == expected,"conditional selectivity control failed: "+name)
        if name == "time_varying_scale_conflict":
            a.need(individually_empty == 0,"not the intended shared-vs-per-step nuisance control")
        cases.append({"case":name,"outer_relaxation_nonempty":nonempty,
            "individually_empty_transitions":individually_empty,"first_empty_shared_constraint":first_empty,
            "transitions":len(results),"half_plane_constraints":constraints,
            "shared_polygon_exact_binary_rational":[[[str(x.numerator),str(x.denominator)] for x in p] for p in polygon],
            "shared_polygon_display":[[float(x) for x in p] for p in polygon],"contract":c,
            "integrated_robot_trajectory":False,"physical_exclusion_proved":False})
    return {"schema_version":1,"kind":"conditional_dynamics_uncertainty_selectivity_not_motion_witness",
        "cases":cases,"committed_journal":journal_report,
        "mechanical_positive_control":{k:v for k,v in checked.items() if k != "transitions"},
        "elapsed_s":time.perf_counter()-started,
        "development_settings_predeclared_not_fit_to_data":True,"physical_bounds_available":False,
        "joint_and_contact_histories_are_simulated_latents":True,"unknown_physical_history_remains_unresolved":True,
        "qualified_control_width_reduction_claimed":False,"control_admission":False,"physical_operations":False}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("window","model"):
        p.add_argument("--"+name,required=True,type=Path)
        p.add_argument("--"+name+"-sha256",required=True)
    args = p.parse_args()
    inputs = {}
    for name in ("window","model"):
        path = getattr(args,name).resolve();data = path.read_bytes()
        a.need(hashlib.sha256(data).hexdigest() == getattr(args,name+"_sha256"),name+" checksum mismatch")
        inputs[path] = data
    sources = {Path(x.__file__).resolve() for x in (mechanics,mechanics.journal,a,mechanics.model_schema)} | {Path(__file__).resolve()}
    guarded = {**inputs,**{path:path.read_bytes() for path in sources}}
    result = run(a.load(inputs[args.window.resolve()]),json.loads(inputs[args.model.resolve()],object_pairs_hook=a.unique))
    a.need(all(path.read_bytes() == data for path,data in guarded.items()),"input/source changed during study")
    result["source_and_input_sha256"] = {str(path):hashlib.sha256(data).hexdigest() for path,data in guarded.items()}
    return result


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
