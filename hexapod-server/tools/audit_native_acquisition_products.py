#!/usr/bin/env python3
"""D0 acquisition-specific POINT-product gaps at E38 LP extrema.

No constraints or errors change. LP-point product gaps rank possible research
targets; they are not physical noise contributions or impossibility proofs.
Integrated covariance moments are deliberately not compared to product means.
"""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import time

import audit_native_gait_force_graph as a
import audit_native_attitude_norm as norm
from support import native_shared_angular_graph as angular
from support import native_temporal_angular_graph as temporal
from support import native_moment_registry as moments
from support import native_small_angle_lift as lift


def partition_pilot(header,history,attitudes,model,forces,cap,baseline,acquisition,axis):
    """Closed halves of one acquisition coordinate; union retains both."""
    answers=[];base_program=a.a.h.HorizonProgram;base_angles=lift.AttitudeVariables
    original=[row["enclosure"] for row in baseline["solve"]["axes"]]
    for half in (-1,1):
        seen=set()
        class Angles(base_angles):
            def get(self,source,context,quaternion,term):
                variables=super().get(source,context,quaternion,term)
                if source["sequence"]==acquisition:
                    variable=variables[axis]
                    if variable not in seen:
                        lo,hi=self.program.bounds[variable]
                        bounds=(lo,min(0.,hi)) if half<0 else (max(0.,lo),hi)
                        a.a.require(bounds[0]<=bounds[1],"invalid branch interval")
                        a.a.require(self.program.h.changeColBounds(variable,*bounds)==self.program.hs.HighsStatus.kOk,"branch domain rejected")
                        self.program.bounds[variable]=bounds;seen.add(variable)
                return variables
        branch={"half":half,"closed_split_at":0,"selected_acquisition":acquisition,"axis":axis}
        try:
            a.a.h.HorizonProgram=norm.NormProgram;lift.AttitudeVariables=Angles
            p,current,_=temporal.build(header,history,attitudes,model,forces,cap,common_moment_refinement=True)
            a.a.require(len(seen)==1,"branch did not restrict exactly one shared acquisition coordinate")
            solved=a.solve_program(p,current,time.perf_counter())
            for item,old in zip(solved["axes"],original):
                item["enclosure"]=list(a.a.intersection(item["enclosure"],old))
            branch.update(status="certified_outer_bounds_no_nonlinear_feasibility_claim",solve=solved,
                          enclosure=[r["enclosure"] for r in solved["axes"]])
        except ValueError as error:
            # No independently verified infeasibility certificate: retain the
            # complete original outer interval for this branch, never prune it.
            branch.update(status="unresolved_retained_original_outer_interval",error=str(error),enclosure=original)
        finally:a.a.h.HorizonProgram=base_program;lift.AttitudeVariables=base_angles
        answers.append(branch)
    union=[[min(b["enclosure"][i][0] for b in answers),max(b["enclosure"][i][1] for b in answers)] for i in range(2)]
    before=max(hi-lo for lo,hi in original);after=max(hi-lo for lo,hi in union)
    return {"kind":"D1_two_closed_half_acquisition_pilot_not_qualification","selected_acquisition":acquisition,"axis":axis,
            "source_acquired_us":attitudes[acquisition]["acquired_us"],"branches":answers,"union_enclosure":union,
            "original_enclosure":original,"original_max_full_width_mps":before,"union_max_full_width_mps":after,
            "relative_width_improvement":1-after/before,"ten_percent_effort_screen_passed":after<=.9*before,
            "all_branches_retained":True,"numerically_failed_branch_would_use_original_outer_interval":True,
            "branch_domains_cover_original_coordinate":True,"sensor_error_allowance_changed":False,
            "partition_count":2,"nonlinear_physical_feasibility_proved":False,"control_admission":False,"physical_operations":False}


def inspect_products(program,registry,values):
    angles={}
    for (_,family),group in program.angle_groups.items():
        identity,sharing=family
        for axis,variable in enumerate(group["variables"]):
            angles[variable]={"acquisition_sequence":identity[-1],"epoch":identity[2],"profile_revision":identity[3],
                              "axis":axis,"sharing":sharing,"variable":variable}
    products=[]
    for key,output in registry.variables.items():
        if key[0]!="product":continue
        left,right=key[1];x,y,z=(F(values[k]) for k in (left,right,output))
        gap=abs(z-x*y);domain=(F(program.bounds[left][1])-F(program.bounds[left][0]))*(F(program.bounds[right][1])-F(program.bounds[right][0]))
        products.append({"left_variable":left,"right_variable":right,"product_variable":output,
                         "angle_coordinates":[angles[k] for k in (left,right) if k in angles],
                         "absolute_point_product_gap":float(gap),"exact_binary64_point_product_gap":str(gap),
                         "gap_over_domain_width_product":float(gap/domain) if domain else 0.,
                         "left_domain":program.bounds[left],"right_domain":program.bounds[right]})
    return sorted(products,key=lambda x:(-x["gap_over_domain_width_product"],x["product_variable"]))


def self_test():
    class Program:
        bounds=[[-1,1],[-2,2],[-2,2]]
        angle_groups={(0,((("clock",),("stream",),1,2,3),"shared")):{"variables":[0],"radius":1}}
    class Registry: variables={("product",(0,1)):2,("integrated_product","not_a_product_of_means"):2}
    rows=inspect_products(Program(),Registry(),[0,0,2])
    a.a.require(len(rows)==1 and rows[0]["absolute_point_product_gap"]==2 and rows[0]["angle_coordinates"][0]["acquisition_sequence"]==3,
                "point/integral distinction or acquisition identity lost")
    return {"kind":"D0_acquisition_product_self_test_not_qualification","integrated_covariance_not_misclassified":True,
            "control_admission":False,"physical_operations":False}


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument("--self-test",action="store_true")
    parser.add_argument("--two-branch-pilot",action="store_true")
    parser.add_argument("--target-acquisition",type=int);parser.add_argument("--target-axis",type=int,choices=(0,1,2))
    for name in ("sensitivity","parent","graph","packets","force-report","motion-report","force-norm-report"):
        parser.add_argument("--"+name,type=Path)
    parser.add_argument("--sensitivity-sha256")
    args=parser.parse_args()
    if args.self_test:return self_test()
    paths=[getattr(args,k) for k in ("sensitivity","parent","graph","packets","force_report","motion_report","force_norm_report")]
    a.a.require(all(p is not None for p in paths),"explicit original inputs required")
    guard={str(p.resolve()):a.sha(p.read_bytes()) for p in paths+[Path(__file__)]}
    sensitivity=a.load(args.sensitivity.read_bytes())
    a.a.require(a.sha(args.sensitivity.read_bytes())==args.sensitivity_sha256 and sensitivity["control_admission"] is False
                and sensitivity["kind"]=="C2_angular_calibration_partial_sensitivity_not_qualification",
                "wrong sensitivity checksum/scope")
    for p,h in sensitivity["source_and_input_sha256"].items():
        a.a.require(a.sha(Path(p).read_bytes())==h,"sensitivity source/input changed")
    for p in paths[1:]:
        a.a.require(sensitivity["source_and_input_sha256"].get(str(p.resolve()))==a.sha(p.read_bytes()),"input not pinned by sensitivity")
    baseline=next(r for r in sensitivity["results"] if r["error_factor"]=="1")
    report=a.load(args.parent.read_bytes());seq=sensitivity["sequence"]
    for path,digest in report["source_and_input_sha256"].items():
        a.a.require(a.sha(Path(path).read_bytes())==digest,"parent graph source/input changed")
    header,frames=a.a.validate([a.load(row) for row in args.graph.read_bytes().splitlines()])
    index=next(k for k,f in enumerate(frames) if f["sequence"]==seq);history=frames[max(0,index-1):index+1]
    fdata,pdata,mdata=args.force_report.read_bytes(),args.packets.read_bytes(),args.motion_report.read_bytes()
    inputs=a.refine_inputs(a.force_inputs(a.load(fdata),fdata,pdata,mdata,header),args.force_norm_report.read_bytes())
    raw={r["start_us"]:r for r in inputs["observations"]};projected={r["start_us"]:r for r in report["projection"]["rows"]}
    forces={}
    for frame in history:
        chosen=a.selected(frame,projected)
        forces[frame["sequence"]]={"projected":chosen,"raw":[raw[r["start_us"]] for r in chosen]}
    attitudes=angular.source_index([a.load(row) for row in pdata.splitlines()]);model=report["projection"]["lift_model"]
    if args.two_branch_pilot:
        a.a.require(args.target_acquisition in attitudes and args.target_axis is not None,"explicit original target acquisition/axis required")
        started=time.perf_counter()
        value=partition_pilot(header,history,attitudes,model,forces,inputs["force_norm_bound_mps2"],baseline,args.target_acquisition,args.target_axis)
        a.a.require(guard=={str(p.resolve()):a.sha(p.read_bytes()) for p in paths+[Path(__file__)]},"source changed during partition pilot")
        a.a.require(all(a.sha(Path(path).read_bytes())==digest for path,digest in report["source_and_input_sha256"].items()),"parent changed during partition pilot")
        value.update(sequence=seq,source_and_input_sha256=guard,parent_guards_verified=True,elapsed_s=time.perf_counter()-started)
        return value
    captured=[];base_program=a.a.h.HorizonProgram;base_registry=moments.MomentRegistry
    class Registry(base_registry):
        def __init__(self):super().__init__();captured.append(self)
    started=time.perf_counter()
    try:
        a.a.h.HorizonProgram=norm.NormProgram
        normal,current,_=temporal.build(header,history,attitudes,model,forces,inputs["force_norm_bound_mps2"],common_moment_refinement=True)
        moments.MomentRegistry=Registry
        program,other,_=temporal.build(header,history,attitudes,model,forces,inputs["force_norm_bound_mps2"],common_moment_refinement=True)
        normal.apply_cuts();program.apply_cuts()
    finally:a.a.h.HorizonProgram=base_program;moments.MomentRegistry=base_registry
    a.a.require(len(captured)==1 and current==other and program.bounds==normal.bounds and program.rows==normal.rows,
                "diagnostic instrumentation changed the model")
    registry=captured[0];extrema=[];ranking={}
    for axis,variable in enumerate(current):
        enclosure=[]
        for sign in (1,-1):
            bound,info=program.solve({variable:1},sign);enclosure.append(bound)
            products=inspect_products(program,registry,program.h.getSolution().col_value)
            for product in products:
                for coordinate in product["angle_coordinates"]:
                    acquisition=attitudes.get(coordinate["acquisition_sequence"])
                    a.a.require(acquisition is not None,"angle acquisition absent from original packet stream")
                    coordinate["acquired_us"]=acquisition["acquired_us"]
                    key=(coordinate["acquisition_sequence"],coordinate["axis"])
                    score=product["gap_over_domain_width_product"]
                    if key not in ranking or ranking[key]["score"]<score:
                        ranking[key]={**coordinate,"score":score,"point_product_variable":product["product_variable"],
                                      "axis_objective":axis,"objective_sign":sign}
            extrema.append({"axis":axis,"sign":sign,"certificate_bound":bound,"solver":info,"point_products":products})
        a.a.require(enclosure==baseline["solve"]["axes"][axis]["enclosure"],"exact original baseline not reproduced")
    a.a.require(guard=={str(p.resolve()):a.sha(p.read_bytes()) for p in paths+[Path(__file__)]},"input/source changed during audit")
    a.a.require(all(a.sha(Path(path).read_bytes())==digest for path,digest in report["source_and_input_sha256"].items()),
                "parent source changed during audit")
    return {"schema_version":1,"kind":"D0_exact_acquisition_point_product_gap_census_not_qualification","sequence":seq,
            "model_identical_with_and_without_instrumentation":True,"original_baseline_exactly_reproduced":True,
            "ranking_scope":"LP extreme-point nonlinear point-product residual heuristic; not physical noise or guaranteed partition benefit",
            "integrated_covariance_compared_to_product_of_means":False,
            "all_point_products_retained":True,"extrema":extrema,
            "candidate_acquisition_coordinates":sorted(ranking.values(),key=lambda r:(-r["score"],r["acquisition_sequence"],r["axis"])),
            "source_and_input_sha256":guard,"parent_guards_verified":True,"elapsed_s":time.perf_counter()-started,
            "constraints_changed":False,"branches_pruned":False,"native_qualification":False,"control_admission":False,"physical_operations":False}


if __name__=="__main__":print(json.dumps(main(),allow_nan=False))
