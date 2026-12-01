#!/usr/bin/env python3
"""Outward interval certificate for a restricted unobserved-tail witness.

Only candidates identical to the original source through the latest arrived
acquisition are supported. All-time bounds on the subsequent 2ms tail use
exact rational polynomials, bounded trig series, normalized source derivatives
and interval integration. No quadrature agreement substitutes for a proof.
This does not certify general search candidates or articulated robot dynamics.
"""
import argparse
import bisect
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path

import native_acquisition_contract as ac
import audit_native_source_closure as source
from support import native_angular_witness_contract as contract

m,p,I=source.m,source.p,source.m.I
sha=lambda data:hashlib.sha256(data).hexdigest()


def add(a,b):return [x+y for x,y in zip(a,b)]
def sub(a,b):return [x-y for x,y in zip(a,b)]
def scale(a,k):return [x*k for x in a]
def mv(a,v):return [sum((x*y for x,y in zip(row,v)),I()) for row in a]
def tr(a):return list(map(list,zip(*a)))
def mm(a,b):return [[sum((x*y for x,y in zip(row,col)),I()) for col in tr(b)] for row in a]


def ipow(value,n):
    result=I(1)
    for _ in range(n):result=result*value
    return result


def outward_dyadic(value):
    # Directed rational rounding controls denominator growth without shrinking
    # a single interval. This is not an added physical error allowance.
    unit=2**80
    lo=value.lo*unit;hi=value.hi*unit
    return I(F(lo.numerator//lo.denominator,unit),F(-((-hi.numerator)//hi.denominator),unit))


def trig(x):
    ac.need(x.abs_max()<=F(1,50),"tail angle outside proved trig domain")
    def sine(v):
        value=sum(((-1)**k*v**(2*k+1)/math.factorial(2*k+1) for k in range(8)),F(0))
        error=abs(v)**17/math.factorial(17)
        return I(value-error,value+error)
    def cosine(v):
        value=sum(((-1)**k*v**(2*k)/math.factorial(2*k) for k in range(9)),F(0))
        error=abs(v)**18/math.factorial(18)
        return I(value-error,value+error)
    near=F(0) if x.lo<=0<=x.hi else min(abs(x.lo),abs(x.hi))
    far=x.abs_max()
    return I(sine(x.lo).lo,sine(x.hi).hi),I(cosine(far).lo,cosine(near).hi)


def polynomial(power,u,dt,order=3):
    return [[sum((power[k][j]*F(math.factorial(k),math.factorial(k-d))*ipow(u,k-d)
                  for k in range(d,len(power))),I())/dt**d
             for j in range(len(power[0]))] for d in range(order+1)]


def power_value(coeff,u,dt,order):
    return sum((v*F(math.factorial(k),math.factorial(k-order))*ipow(u,k-order)
                for k,v in enumerate(coeff) if k>=order),I())/dt**order


def source_panel(pc,qc,dt,u,geometry):
    position=polynomial(pc,u,dt)
    (q,q1,q2,q3),_=m.normalized_derivatives(polynomial(qc,u,dt))
    w=scale(m.product(m.conjugate(q),q1)[1:],2)
    alpha=scale(add(m.product(m.conjugate(q1),q1)[1:],m.product(m.conjugate(q),q2)[1:]),2)
    jerk=scale(add(add(m.product(m.conjugate(q2),q1)[1:],
                       scale(m.product(m.conjugate(q1),q2)[1:],2)),
                       m.product(m.conjugate(q),q3)[1:]),2)
    r=m.matrix(q);ri=[I(p.fraction(v)) for v in geometry["imu_origin_body_m"]]
    world_specific=list(position[2]);world_specific[2]+=p.fraction(geometry["gravity_mps2"])
    body_specific=mv(tr(r),world_specific)
    force=add(body_specific,add(m.cross(alpha,ri),m.cross(w,m.cross(w,ri))))
    force_rate=add(sub(mv(tr(r),position[3]),m.cross(w,body_specific)),
                   add(m.cross(jerk,ri),add(m.cross(alpha,m.cross(w,ri)),m.cross(w,m.cross(alpha,ri)))))
    return position,r,w,alpha,jerk,force,force_rate,ri


def candidate_panel(pc,qc,source_dt,source_u,tail_u,x,sign,axis,dp,dv,width,geometry):
    pos,r,w,alpha,jerk,f,df,ri=source_panel(pc,qc,source_dt,source_u,geometry)
    h=F(1,500)
    # theta(0)=theta'(0)=theta''(0)=theta''(1)=0.
    end,rate=sign*x[8],sign*x[9]
    coefficients=[F(0),F(0),F(0),10*end-4*h*rate,-15*end+7*h*rate,6*end-3*h*rate]
    theta,dt1,dt2,dt3=[power_value(coefficients,tail_u,h,k) for k in range(4)]
    sine,cosine=trig(theta);z,o=I(),I(1)
    rotation=([[o,z,z],[z,cosine,-sine],[z,sine,cosine]] if axis==0 else
              [[cosine,z,sine],[z,o,z],[-sine,z,cosine]])
    delta_rotation=([[z,z,z],[z,cosine-1,-sine],[z,sine,cosine-1]] if axis==0 else
                    [[cosine-1,z,sine],[z,z,z],[-sine,z,cosine-1]])
    rn=mm(rotation,r);dr=mm(delta_rotation,r)
    b=mv(tr(r),[I(int(j==axis)) for j in range(3)])
    bd=scale(m.cross(w,b),-1);bdd=add(scale(m.cross(alpha,b),-1),m.cross(w,m.cross(w,b)))
    dw=scale(b,dt1);da=add(scale(b,dt2),scale(bd,dt1))
    wn=add(w,dw);an=add(alpha,da)
    jn=add(jerk,add(add(scale(b,dt3),scale(bd,2*dt2)),scale(bdd,dt1)))
    ramp=3*tail_u.square()-2*tail_u*tail_u*tail_u
    ramp_d=(6*tail_u-6*tail_u.square())/h
    extra=[ramp*sign*x[10],ramp*sign*x[11],I()]
    extra_d=[ramp_d*sign*x[10],ramp_d*sign*x[11],I()]
    delta_accel=add(mv(dr,f),extra)
    # Enclose every interior time, not just panel endpoints. Interval
    # integration includes the whole admissible acceleration over the panel.
    vspan=add(dv,scale(delta_accel,I(0,width)))
    pspan=add(add(dp,scale(dv,I(0,width))),scale(delta_accel,I(0,width*width/2)))
    pn=add(sub(pos[0],mv(dr,ri)),pspan)
    vn=add(sub(sub(pos[1],mv(dr,m.cross(w,ri))),mv(rn,m.cross(dw,ri))),vspan)
    old_lever=add(m.cross(alpha,ri),m.cross(w,m.cross(w,ri)))
    change=add(m.cross(da,ri),add(add(m.cross(dw,m.cross(w,ri)),m.cross(w,m.cross(dw,ri))),
                                              m.cross(dw,m.cross(dw,ri))))
    acc=add(pos[2],sub(delta_accel,add(mv(dr,old_lever),mv(rn,change))))
    fn=add(f,mv(tr(rn),extra))
    dfn=add(df,sub(mv(tr(rn),extra_d),m.cross(wn,mv(tr(rn),extra))))
    rs=[I(p.fraction(v)) for v in geometry["sonar_origin_body_m"]]
    beam_body=[I(),I(),I(-1)];beam=mv(rn,beam_body);offset=mv(rn,rs)
    down=-beam[2];height=pn[2]+offset[2]
    ac.need(down.lo>F(1,10) and height.lo>0,"tail ray/height not proved positive")
    height_rate=vn[2]+mv(rn,m.cross(wn,rs))[2]
    down_rate=-mv(rn,m.cross(wn,beam_body))[2]
    range_rate=(height_rate/down-height*down_rate/(down*down)).abs_max()
    bounds={"body_acceleration":max(v.abs_max() for v in acc[:2]),"angular_speed":m.norm_bound(wn),
        "angular_acceleration":m.norm_bound(an),"angular_jerk":m.norm_bound(jn),
        "force_rate":m.norm_bound(dfn),"range_rate":range_rate,"force_norm":m.norm_bound(fn)}
    next_dv=list(map(outward_dyadic,add(dv,scale(delta_accel,width))))
    next_dp=list(map(outward_dyadic,add(add(dp,scale(dv,width)),scale(delta_accel,width*width/2))))
    return bounds,next_dp,next_dv,vn


def certify(export,trace,config,parameters,scale_factor=F(1),panel_us=10):
    ac.need(len(parameters)==14 and all(v==0 for v in parameters[:8]+parameters[12:]),
            "certificate supports only an identical-observation unobserved tail")
    ac.need(config["query_us"]-config["end_us"]==2000 and 2000%panel_us==0,
            "unsupported tail/time partition")
    header,knots,_,_=m.load_verified_motion(export,trace);times=[k["time_us"] for k in knots]
    geometry=header["geometry"];end,query=config["end_us"],config["query_us"]
    x=[p.fraction(v)*scale_factor for v in parameters]
    all_signs=[];velocities=[]
    for sign in (-1,1):
        dp,dv=[I() for _ in range(3)],[I() for _ in range(3)]
        peaks={};passed=True;last_velocity=None
        for left in range(end,query,panel_us):
            right=left+panel_us
            k=min(len(knots)-2,bisect.bisect_right(times,left)-1)
            ac.need(right<=times[k+1],"certificate panel crosses source knot")
            pc,qc,dt=source.reference_segment(knots[k],knots[k+1])
            u=I(F(left-times[k],times[k+1]-times[k]),F(right-times[k],times[k+1]-times[k]))
            tail_u=I(F(left-end,2000),F(right-end,2000));width=F(panel_us,1000000)
            bounds,next_dp,next_dv,_=candidate_panel(pc,qc,dt,u,tail_u,x,sign,config["world_axis"],dp,dv,width,geometry)
            for name,value in bounds.items():
                peaks[name]=max(peaks.get(name,F(0)),value)
                passed &= value<=p.fraction(config["limits"][name])
            dp,dv=next_dp,next_dv
            if right==query:
                # Endpoint integration interval, evaluated at the exact query,
                # not the full final panel's range of possible times.
                point=I(F(right-times[k],times[k+1]-times[k]))
                _,_,_,last_velocity=candidate_panel(pc,qc,dt,point,I(1),x,sign,config["world_axis"],
                                                   dp,dv,F(0),geometry)
        ac.need(last_velocity is not None,"missing endpoint certificate")
        velocities.append(last_velocity)
        all_signs.append({"sign":sign,"all_time_tail_bounds_pass":bool(passed),
            "bounds":{key:p.up(v) for key,v in peaks.items()},
            "endpoint_velocity_intervals_mps":[[m.down(v.lo),p.up(v.hi)] for v in last_velocity]})
    separation=[a-b for a,b in zip(velocities[1],velocities[0])]
    lower=[F(0) if v.lo<=0<=v.hi else min(abs(v.lo),abs(v.hi)) for v in separation]
    return {"scale_exact":str(scale_factor),"panels_per_sign":2000//panel_us,"panel_us":panel_us,
        "branches":all_signs,"all_time_tail_bounds_pass":all(v["all_time_tail_bounds_pass"] for v in all_signs),
        "pair_component_separation_mps_lower_bound":list(map(m.down,lower)),
        "intervals_and_trig_remainders_outward":True,"numerical_quadrature_used_as_proof":False}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report",type=Path);parser.add_argument("--report-sha256")
    parser.add_argument("--export",type=Path);parser.add_argument("--export-sha256")
    args=parser.parse_args()
    ac.need(args.report and args.export,"explicit pinned search report and source export required")
    raw=args.report.read_bytes();export=args.export.read_bytes()
    ac.need(sha(raw)==args.report_sha256 and sha(export)==args.export_sha256,"input checksum mismatch")
    report=ac.load(raw);paths=contract.validate_report(report)
    witness=ac.load(paths["witness"].read_bytes())
    ac.need(witness["source_and_input_sha256"].get(str(args.export.resolve()))==sha(export),"unbound original export")
    config=report["configuration"];parameters=report["best_numerical"]["parameters"]
    ac.need(report["tail_only_search_family"] is True,"general search requires a different all-time proof")
    packets=[ac.load(line) for line in paths["packets"].read_bytes().splitlines()][1:]
    arrived=[r for r in packets if r["arrival_us"]<=config["query_us"]]
    ac.need(arrived and max(r["acquired_us"] for r in arrived)==config["end_us"],
            "observed packet inside purported unobserved tail")
    guards={str(path.resolve()):sha(path.read_bytes()) for path in
            (Path(__file__),Path(ac.__file__),Path(contract.__file__),*source._SOURCE_PATHS,args.report,args.export,*paths.values())}
    attempts=[]
    for factor in (F(1),F(49,50),F(19,20),F(9,10),F(4,5),F(1,2),F(0)):
        value=certify(export,paths["trace"].read_bytes(),config,parameters,factor)
        attempts.append(value)
        if value["all_time_tail_bounds_pass"]:break
    ac.need(guards=={name:sha(Path(name).read_bytes()) for name in guards},"source/input changed during certificate")
    return {"kind":"restricted_original_history_angular_tail_certificate_not_control_qualification","schema_version":1,
        "search_report_sha256":sha(raw),"source_and_input_sha256":guards,"attempts":attempts,
        "arrived_original_packets_unchanged_by_construction":len(arrived),
        "all_hypothetical_pre_tail_force_integrals_unchanged":True,
        "all_time_tail_certificate_pass":attempts[-1]["all_time_tail_bounds_pass"],
        "nonzero_pair_certified":attempts[-1]["all_time_tail_bounds_pass"] and
            max(attempts[-1]["pair_component_separation_mps_lower_bound"])>0,
        "scope":"restricted sensor-level tail family conditional on unchanged original source admission proofs",
        "articulated_robot_feasibility":"unresolved_no_joint_command_contact_history",
        "upper_bound_on_ambiguity":False,"control_admission":False,"physical_operations":False}


if __name__=="__main__":print(json.dumps(main(),allow_nan=False))
