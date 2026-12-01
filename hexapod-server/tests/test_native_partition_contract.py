#!/usr/bin/env python3
"""Coverage/failure-retention tests; optional independent continuous sources."""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import time
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import audit_native_acquisition_products as d


def run(solver=False):
    beta=F(1,400);points=[beta*F(i,8) for i in range(-8,9)]
    for value in points:
        assert -beta<=value<=0 or 0<=value<=beta
    class BaseAngles:
        def __init__(self,p):self.program=p
        def get(self,*_):return (0,1,2)
    class Program:
        def __init__(self):
            self.bounds=[[-.0025,.0025] for _ in range(3)]
            self.hs=SimpleNamespace(HighsStatus=SimpleNamespace(kOk="ok"))
            self.h=SimpleNamespace(changeColBounds=lambda *_:"ok")
    def build(*_,**__):
        p=Program();d.lift.AttitudeVariables(p).get({"sequence":7},{},[1,0,0,0],"shared")
        return p,[3,4],{}
    def solve(p,*_):
        positive=p.bounds[2][0]==0
        return {"axes":[{"enclosure":[0,1] if positive else [-1,0]},
                        {"enclosure":[0,2] if positive else [-2,0]}]}
    baseline={"solve":{"axes":[{"enclosure":[-2,2]},{"enclosure":[-3,3]}]}}
    original_angles=d.lift.AttitudeVariables
    with patch.object(d.lift,"AttitudeVariables",BaseAngles),patch.object(d.temporal,"build",build),patch.object(d.a,"solve_program",solve):
        result=d.partition_pilot({},[],{7:{"acquired_us":1000}},{},{},30,baseline,7,2)
        assert result["union_enclosure"]==[[-1,1],[-2,2]] and len(result["branches"])==2
        def fail_one(p,*args):
            if p.bounds[2][0]<0:raise ValueError("injected unresolved branch, not an infeasibility proof")
            return solve(p,*args)
        with patch.object(d.a,"solve_program",fail_one):
            unresolved=d.partition_pilot({},[],{7:{"acquired_us":1000}},{},{},30,baseline,7,2)
        assert unresolved["union_enclosure"]==[[-2,2],[-3,3]]
        assert unresolved["branches"][0]["status"]=="unresolved_retained_original_outer_interval"
        assert unresolved["all_branches_retained"] and unresolved["relative_width_improvement"]==0
    assert d.lift.AttitudeVariables is original_angles
    sources=[]
    if solver:
        import audit_native_temporal_angular_graph as source
        for nonzero in (False,True):
            context,frames,attitudes,model,forces,witnesses=source.fixture(nonzero)
            attitudes={key:dict(value,acquired_us=value["earliest_end_us"]) for key,value in attitudes.items()}
            base=d.a.a.h.HorizonProgram
            try:
                d.a.a.h.HorizonProgram=d.norm.NormProgram
                p,current,_=d.temporal.build(context,frames,attitudes,model,forces,30,common_moment_refinement=True)
            finally:d.a.a.h.HorizonProgram=base
            solved=d.a.solve_program(p,current,time.perf_counter())
            target=min(family[0][-1] for _,family in p.angle_groups)
            result=d.partition_pilot(context,frames,attitudes,model,forces,30,{"solve":solved},target,2)
            truth=witnesses[2][0](frames[-1]["evaluated_us"])[2]
            for axis,bounds in enumerate(result["union_enclosure"]):assert F(bounds[0])<=truth[axis]<=F(bounds[1])
            if not nonzero:
                for branch in result["branches"]:
                    for axis,bounds in enumerate(branch["enclosure"]):assert F(bounds[0])<=truth[axis]<=F(bounds[1])
            sources.append({"nonzero_attitude_error":nonzero,"independent_velocity_contained":True,
                            "branch_status":[b["status"] for b in result["branches"]]})
    return {"kind":"D1_complete_cover_failure_retention_tests_not_qualification","closed_half_coverage_including_boundaries":True,
            "unresolved_branch_retains_original_interval":True,"no_global_registry_leak":True,
            "continuous_source_checks":sources,"control_admission":False,"physical_operations":False}


if __name__=="__main__":
    parser=argparse.ArgumentParser();parser.add_argument("--solver",action="store_true")
    print(json.dumps(run(parser.parse_args().solver),allow_nan=False))
