#!/usr/bin/env python3
"""Independent numerical replay of the richer pre-acquisition error family.

Uses exact source coefficients, different normalized-quaternion derivative
identities, explicit rotation matrices, and fixed-step RK4/Simpson instead of
the worker's Gauss integrals. No worker/search import. No interval certificate
or qualification is implied by numerical agreement.
"""
import argparse
import bisect
import hashlib
import json
import math
from pathlib import Path

import native_acquisition_contract as ac
import audit_native_source_closure as original
from support import native_preacquisition_contract as contract
from fractions import Fraction as F


def add(a,b): return [x+y for x,y in zip(a,b)]
def sub(a,b): return [x-y for x,y in zip(a,b)]
def scale(a,k): return [k*x for x in a]
def dot(a,b): return sum(x*y for x,y in zip(a,b))
def norm(a): return math.sqrt(dot(a,a))
def cross(a,b): return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
def mv(a,v): return [dot(row,v) for row in a]
def tr(a): return list(map(list,zip(*a)))
def mm(a,b): return [[dot(row,col) for col in tr(b)] for row in a]
def rotation(q):
    w,x,y,z=q
    return [[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
            [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
            [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]


def vector_conjugate_product(q,d):
    # Vector part of conjugate(q)*d; no normalized q derivatives required.
    return sub(sub(scale(d[1:],q[0]),scale(q[1:],d[0])),cross(q[1:],d[1:]))


class Reference:
    def __init__(self, export, trace, start, query):
        header,knots,_,_=original.m.load_verified_motion(export,trace)
        self.geometry=header["geometry"];self.knots=knots
        self.origin=knots[0]["time_us"];self.times=[k["time_us"] for k in knots]
        self.coefficients={}
        for k in range(len(knots)-1):
            if self.times[k+1]<start or self.times[k]>query: continue
            p,q,dt=original.reference_segment(knots[k],knots[k+1])
            self.coefficients[k]=([[float(x) for x in row] for row in p],
                                  [[float(x) for x in row] for row in q],float(dt))

    def state(self,time):
        k=min(len(self.times)-2,max(0,bisect.bisect_right(self.times,time)-1))
        p,q,dt=self.coefficients[k];u=(time-self.times[k])/(self.times[k+1]-self.times[k])
        def derivatives(power):
            return [[sum(power[j][a]*math.factorial(j)/math.factorial(j-order)*u**(j-order)/dt**order
                         for j in range(order,6)) for a in range(len(power[0]))] for order in range(3)]
        pos=derivatives(p);raw,d,dd=derivatives(q)
        n2=dot(raw,raw);r=rotation(scale(raw,1/math.sqrt(n2)))
        omega=scale(vector_conjugate_product(raw,d),2/n2)
        alpha=sub(scale(vector_conjugate_product(raw,dd),2/n2),scale(omega,2*dot(raw,d)/n2))
        return {"p":pos[0],"v":pos[1],"a":pos[2],"r":r,"w":omega,"alpha":alpha}


def scalar_angle(t,config,x,sign):
    start,end=config["start_us"],config["end_us"]
    if t<=start:return 0.,0.,0.
    if t<end:
        k=min(7,int((t-start)//5000));u=(t-start-k*5000)/5000
        a=x[k-1] if k else 0.;b=x[k];h=.005
        va=x[14+k-1] if k else 0.;vb=x[14+k]
    else:
        a=x[7];b=x[8];u=(t-end)/2000;h=.002;va=x[21];vb=x[9]
    shape=10*u**3-15*u**4+6*u**5
    dshape=30*u*u-60*u**3+30*u**4
    ddshape=60*u-180*u*u+120*u**3
    h10=u-6*u**3+8*u**4-3*u**5
    dh10=1-18*u*u+32*u**3-15*u**4
    ddh10=-36*u+96*u*u-60*u**3
    h11=-4*u**3+7*u**4-3*u**5
    dh11=-12*u*u+28*u**3-15*u**4
    ddh11=-24*u+84*u*u-60*u**3
    return tuple(sign*v for v in (
        a+(b-a)*shape+h*va*h10+h*vb*h11,
        (b-a)*dshape/h+va*dh10+vb*dh11,
        (b-a)*ddshape/(h*h)+(va*ddh10+vb*ddh11)/h))


def force_coefficients(a,b,pulse):
    # Expanded basis, unlike the worker's factored bubble/smoothstep.
    return [a,0,3*(b-a)-15*(a+b)-32*pulse,
            -2*(b-a)+30*(a+b)+128*pulse,-15*(a+b)-160*pulse,64*pulse]


def force_error(t,config,x,sign):
    if t<=config["start_us"]:return [0.,0.,0.]
    if t>=config["end_us"]:return [sign*x[45],sign*x[53],0.]
    local=t-config["start_us"];k=min(7,int(local//5000));u=(local-k*5000)/5000
    result=[]
    for axis in range(2):
        a=x[38+axis*8+k-1] if k else 0.;b=x[38+axis*8+k]
        coeff=force_coefficients(a,b,x[22+axis*8+k])
        result.append(sign*sum(value*u**j for j,value in enumerate(coeff)))
    return [*result,0.]


def exact_integral_identity(x):
    checks=0
    for axis in range(2):
        for k in range(8):
            a=F(x[38+axis*8+k-1]) if k else F(0)
            b=F(x[38+axis*8+k]);pulse=F(x[22+axis*8+k])
            coefficients=force_coefficients(a,b,pulse)
            ac.need(sum((c/F(j+1) for j,c in enumerate(coefficients)),F(0))==0,
                    "sensor-axis force perturbation does not have exact zero integral")
            checks+=1
    return checks


def axis_rotation(axis,theta):
    c,s=math.cos(theta),math.sin(theta)
    return [[1,0,0],[0,c,-s],[0,s,c]] if axis==0 else [[c,0,s],[0,1,0],[-s,0,c]]


def setup_state(ref,t,config,x,sign):
    old=ref.state(t);theta,rate,accel=scalar_angle(t,config,x,sign)
    r=mm(axis_rotation(config["world_axis"],theta),old["r"])
    unit=[float(j==config["world_axis"]) for j in range(3)]
    axis=mv(tr(old["r"]),unit)
    w=add(old["w"],scale(axis,rate))
    alpha=add(old["alpha"],sub(scale(axis,accel),scale(cross(old["w"],axis),rate)))
    ri=ref.geometry["imu_origin_body_m"];gravity=[0,0,-ref.geometry["gravity_mps2"]]
    old_lever_a=mv(old["r"],add(cross(old["alpha"],ri),cross(old["w"],cross(old["w"],ri))))
    old_i_a=add(old["a"],old_lever_a)
    f=mv(tr(old["r"]),sub(old_i_a,gravity))
    candidate_i_a=add(mv(r,add(f,force_error(t,config,x,sign))),gravity)
    if t>config["end_us"]:
        u=(t-config["end_us"])/2000
        candidate_i_a=add(candidate_i_a,[sign*x[10]*u*u*(3-2*u),sign*x[11]*u*u*(3-2*u),0])
    return old,r,w,alpha,sub(candidate_i_a,old_i_a)


def body_state(ref,t,config,x,sign,dp,dv,prepared=None):
    old,r,w,alpha,da=prepared or setup_state(ref,t,config,x,sign)
    ri=ref.geometry["imu_origin_body_m"]
    p=add(add(old["p"],dp),sub(mv(old["r"],ri),mv(r,ri)))
    v=add(add(old["v"],dv),sub(mv(old["r"],cross(old["w"],ri)),mv(r,cross(w,ri))))
    ac_old=mv(old["r"],add(cross(old["alpha"],ri),cross(old["w"],cross(old["w"],ri))))
    ac_new=mv(r,add(cross(alpha,ri),cross(w,cross(w,ri))))
    acceleration=sub(add(add(old["a"],da),ac_old),ac_new)
    gravity=[0,0,-ref.geometry["gravity_mps2"]]
    force=mv(tr(r),sub(add(acceleration,ac_new),gravity))
    rs=ref.geometry["sonar_origin_body_m"];rc=ref.geometry["camera_origin_body_m"]
    sonar=(p[2]+mv(r,rs)[2])/r[2][2]+ref.geometry["range_bias_m"]
    depth=(p[2]+mv(r,rc)[2])/r[2][2]
    camera_v=add(mv(tr(r),v),cross(w,rc))
    image=[camera_v[0]/depth-w[1],-camera_v[1]/depth-w[0]]
    return {"p":p,"v":v,"a":acceleration,"w":w,"alpha":alpha,"force":force,
            "range":sonar,"image":image,"angle":abs(scalar_angle(t,config,x,sign)[0])}


def replay(ref,config,x,rows,step=25):
    start,end,query=config["start_us"],config["end_us"],config["query_us"]
    ac.need((query-start)%step==0 and 5000%step==0 and 20000%(2*step)==0,"misaligned independent grid")
    exact_integral_identity(x)
    all_signs=[]
    for sign in (-1,1):
        dv=[sign*x[12],sign*x[13],0.]
        dp=scale(dv,(start-ref.origin)*1e-6)
        states={};prepared=setup_state(ref,start,config,x,sign)
        for t in range(start,query+1,step):
            states[t]=body_state(ref,t,config,x,sign,dp,dv,prepared)
            if t==query:break
            middle=setup_state(ref,t+step/2,config,x,sign)
            finish=setup_state(ref,t+step,config,x,sign)
            a0,am,a1=prepared[-1],middle[-1],finish[-1];h=step*1e-6
            dp=add(add(dp,scale(dv,h)),scale(add(a0,scale(am,2)),h*h/6))
            dv=add(dv,scale(add(add(a0,scale(am,4)),a1),h/6))
            prepared=finish
        peak={key:0. for key in config["limits"] if key!="source_height_lo"}
        earlier=0;active=0;flow_residuals=[]
        depth=config["limits"]["source_height_lo"]-norm(ref.geometry["camera_origin_body_m"])
        for row in rows:
            if row["arrival_us"]>query:continue
            t=row["acquired_us"];role=row["role"]
            if t<=start:
                if role=="flow":
                    peak["earlier_flow"]=max(peak["earlier_flow"],.02*norm([x[12],x[13],0])/depth)
                    earlier+=1
                if t<start:continue
            active+=1;s=states[t];values=row["values"]
            if role=="imu_raw":
                peak["point_force"]=max(peak["point_force"],norm(sub(s["force"],values[:3])))
                peak["point_gyro"]=max(peak["point_gyro"],norm(sub(s["w"],values[3:6])))
            elif role=="imu_quaternion":peak["point_angle"]=max(peak["point_angle"],s["angle"])
            elif role=="sonar":peak["point_range"]=max(peak["point_range"],abs(s["range"]-values[0]))
            elif role=="flow" and t>start:
                first=t-20000;ac.need(first>=start,"partial original exposure")
                residual=[]
                for axis in (0,1):
                    terms=[states[u]["image"][axis] for u in range(first,t+1,step)]
                    integral=(terms[0]+terms[-1]+4*sum(terms[1:-1:2])+2*sum(terms[2:-1:2]))*step*1e-6/3
                    peak["flow"]=max(peak["flow"],abs(integral-values[axis]*.001))
                    residual.append(integral-values[axis]*.001)
                flow_residuals.append({"sequence":row["sequence"],"acquired_us":t,"residual_rad":residual})
        old=None;position_derivative_error=0.
        for t,s in states.items():
            peak["body_acceleration"]=max(peak["body_acceleration"],max(abs(v) for v in s["a"][:2]))
            peak["angular_speed"]=max(peak["angular_speed"],norm(s["w"]))
            peak["angular_acceleration"]=max(peak["angular_acceleration"],norm(s["alpha"]))
            peak["force_norm"]=max(peak["force_norm"],norm(s["force"]))
            if old:
                peak["angular_jerk"]=max(peak["angular_jerk"],norm(sub(s["alpha"],old["alpha"]))/(step*1e-6))
                peak["force_rate"]=max(peak["force_rate"],norm(sub(s["force"],old["force"]))/(step*1e-6))
                peak["range_rate"]=max(peak["range_rate"],abs(s["range"]-old["range"])/(step*1e-6))
            if start<t<query:
                numerical=scale(sub(states[t+step]["p"],states[t-step]["p"]),1/(2*step*1e-6))
                position_derivative_error=max(position_derivative_error,norm(sub(numerical,s["v"])))
            old=s
        ratio=max(value/config["limits"][key] for key,value in peak.items())
        all_signs.append({"sign":sign,"peak":peak,"max_limit_ratio":ratio,
            "numerical_screen_pass":ratio<=1,"query_velocity_world_mps":states[query]["v"],
            "latest_acquisition_velocity_world_mps":states[end]["v"],
            "signed_original_flow_residuals":flow_residuals,
            "position_derivative_check_max_error_mps":position_derivative_error,
            "earlier_flow_constraints":earlier,"active_packet_constraints":active})
    return all_signs


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report",type=Path);parser.add_argument("--report-sha256")
    parser.add_argument("--export",type=Path);parser.add_argument("--export-sha256")
    args=parser.parse_args()
    ac.need(args.report and args.export,"explicit search and original export required")
    raw=args.report.read_bytes();export=args.export.read_bytes()
    sha=lambda data:hashlib.sha256(data).hexdigest()
    ac.need(sha(raw)==args.report_sha256 and sha(export)==args.export_sha256,"input checksum mismatch")
    report=ac.load(raw);paths=contract.validate_report(report)
    witness=ac.load(paths["witness"].read_bytes())
    ac.need(witness["source_and_input_sha256"].get(str(args.export.resolve()))==sha(export),"unbound original export")
    config=report["configuration"];parameters=report["best_numerical"]["parameters"]
    trace=paths["trace"].read_bytes();rows=[ac.load(line) for line in paths["packets"].read_bytes().splitlines()][1:]
    reference=Reference(export,trace,config["start_us"],config["query_us"])
    before={str(p.resolve()):sha(p.read_bytes()) for p in (Path(__file__),Path(ac.__file__),Path(contract.__file__),*original._SOURCE_PATHS,args.report,args.export,*paths.values())}
    branches=replay(reference,config,parameters,rows,25)
    difference=max(abs(x-y) for a,b in zip(branches,report["finer_replay_50us"]["branches"])
                   for x,y in zip(a["query_velocity_world_mps"],b["query_velocity_world_mps"]))
    ac.need(before=={name:sha(Path(name).read_bytes()) for name in before},"source/input changed during check")
    separation=[abs(x-y) for x,y in zip(branches[1]["query_velocity_world_mps"],branches[0]["query_velocity_world_mps"])]
    return {"kind":"independent_preacquisition_error_numerical_check_not_certificate","schema_version":1,
        "search_report_sha256":sha(raw),"export_sha256":sha(export),"branches":branches,
        "pair_component_separation_mps":separation,"Cxx_50us_vs_independent_25us_query_velocity_max_difference_mps":difference,
        "independent_numerical_screen_pass":all(b["numerical_screen_pass"] for b in branches),
        "zero_integral_polynomial_identity_exact_checks":exact_integral_identity(parameters),
        "normalization_derivative_implementation":"raw_conjugate_product_over_norm_squared",
        "integrator":"RK4_delta_position_velocity_and_Simpson_image_exposure",
        "source_and_input_sha256":before,"all_time_or_quadrature_certificate":False,
        "control_admission":False,"physical_operations":False}


if __name__=="__main__":print(json.dumps(main(),allow_nan=False))
