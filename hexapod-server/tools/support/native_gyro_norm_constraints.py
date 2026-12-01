"""Necessary SAME vector-norm gyro/rate bounds, not new derivative limits.

For ||w||<=W, ||w'||<=A on an entire cell of length T:
 ||mean(w)||<=W; ||w1-w0||<=A*T;
 ||mean(w)-w0||, ||mean(w)-w1||<=A*T/2.
Support halfspaces preserve every vector in these balls. Integral means stay
means: none is equated with an instantaneous gyro or a midpoint sample.
"""
from fractions import Fraction as F

from support import native_shared_angular_graph as angular
from support import native_small_angle_lift as l
from support import native_projected_product_cuts as shared
import audit_native_attitude_norm as norm

BASE = angular.AngularHook


def build_recorded(build):
    l.require(angular.AngularHook is BASE,"nested/foreign gyro graph capture")
    instances = []
    class Recorder(BASE):
        def __init__(self,*args,**kwargs):
            super().__init__(*args,**kwargs);instances.append(self)
        def __call__(self,program,state):
            super().__call__(program,state)
            self.captured_program = program;self.captured_state = state
    try:
        angular.AngularHook = Recorder
        result = build()
    finally:
        angular.AngularHook = BASE
    l.require(instances and all(h.captured_program is result[0] for h in instances),"foreign/missing gyro capture")
    return result,[(h.frame,h.captured_state,h.model) for h in instances]


def families(program,records):
    result = []
    for frame,state,model in records:
        rate = l.number(model["attitude_rate_radps"])
        alpha = l.number(frame["angular_acceleration_bound_radps2"])
        l.require(rate >= 0 and alpha >= 0,"invalid original norm bounds")
        def add(tag,vector,radius):
            l.require(len(vector) == 3,"gyro vector dimension")
            result.append({"tag":tag,"vector":vector,"radius":radius,"sequence":frame["sequence"]})
        for node in state["gyro"]:
            add("instantaneous_rate",[{k:F(1)} for k in node],rate)
        for k,mean in enumerate(state["gyro_mean"]):
            duration = F(frame["nodes"][k+1]["time_us"]-frame["nodes"][k]["time_us"],1000000)
            l.require(duration > 0,"nonpositive original gyro cell")
            left,right = state["gyro"][k:k+2]
            add("integral_mean_rate",[{j:F(1)} for j in mean],rate)
            add("endpoint_rate_change",[{right[a]:F(1),left[a]:F(-1)} for a in range(3)],alpha*duration)
            for tag,node in (("mean_minus_start",left),("mean_minus_end",right)):
                add(tag,[{mean[a]:F(1),node[a]:F(-1)} for a in range(3)],alpha*duration/2)
    return result


def rows(program,records,mode="pairs"):
    result = []
    for number,family in enumerate(families(program,records)):
        for direction in shared.directions(mode):
            entries = {}
            for u,axis in zip(direction,family["vector"]):
                for variable,value in axis.items():l.add_term(entries,variable,u*value)
            radius = F(norm.radius_in_direction(family["radius"],direction))
            result.append((entries,(-radius,radius),{"family":number,"tag":family["tag"],
                "direction":direction,"sequence":family["sequence"]}))
    return result


def census(cuts,primal):
    worst = F(0);violated = 0;tags = {};families_seen = set()
    for entries,(lo,hi),identity in cuts:
        value = sum(v*F(primal[k]) for k,v in entries.items())
        violation = max(F(0),lo-value,value-hi)
        if violation > 0:
            violated += 1;worst = max(worst,violation);families_seen.add(identity["family"])
            tags[identity["tag"]] = tags.get(identity["tag"],0)+1
    return {"violated_norm_halfspaces":violated,"violated_vector_relations":len(families_seen),
            "maximum_raw_angular_halfspace_violation":float(worst),"by_relation":tags,
            "scope":"stored numerical LP extremum only, not a physical trajectory or velocity attribution"}


def apply(program,cuts):
    result = shared.apply(program,cuts)
    result.update(original_gyro_norm_changed=False,original_acceleration_norm_changed=False,
                  integral_mean_used_as_instantaneous_sample=False)
    return result
