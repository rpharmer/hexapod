#!/usr/bin/env python3
"""Independent matrix/quadrature checks of paired discrete-source observations.

This checker does not import the sensor generator during normal operation.
Numerical quadrature consistency is NOT a certified physical error bound.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile

import audit_native_dynamics_window as w

C=[[0,0,-1],[1,0,0],[0,1,0]]


def transpose(a):return list(map(list,zip(*a)))
def multiply(a,b):return [[sum(x*y for x,y in zip(row,col)) for col in zip(*b)] for row in a]
def mv(a,v):return [sum(x*y for x,y in zip(row,v)) for row in a]
def add(a,b):return [x+y for x,y in zip(a,b)]
def sub(a,b):return [x-y for x,y in zip(a,b)]
def times(v,s):return [x*s for x in v]


def rotation(q):  # Explicit matrix, wxyz; independent of generator's rotation.
    a,b,c,d=q
    return [[1-2*(c*c+d*d),2*(b*c-a*d),2*(b*d+a*c)],
            [2*(b*c+a*d),1-2*(b*b+d*d),2*(c*d-a*b)],
            [2*(b*d-a*c),2*(c*d+a*b),1-2*(b*b+c*c)]]


def state(records,t,left=True):
    dt=records[0]["dt_us"];rows=records[1:-1]
    j=int(t//dt)
    if left and t>0 and t%dt==0:j-=1
    j=min(j,len(rows)-1);row=rows[j]
    q=w.integrate(row["q"],row["v_next"],(t-j*dt)*1e-6)
    v=records[0]["initial_v"] if t==0 and left else row["v_next"]
    r=multiply(C,multiply(rotation([q[6]]+q[3:6]),transpose(C)))
    return mv(C,q[:3]),r,mv(C,v[:3]),times(mv(C,v[3:6]),-1)


def sensor_values(records,t,g):
    pos,r,v,omega=state(records,t)
    bi=rotation(g["body_from_imu_wxyz"]);bc=rotation(g["body_from_camera_wxyz"]);bs=rotation(g["body_from_sonar_wxyz"])
    a=add(w.cross(omega,v),w.cross(omega,w.cross(omega,g["imu_origin_body_m"])))
    f=mv(transpose(bi),sub(a,mv(transpose(r),[0,0,-g["gravity_mps2"]])))
    gyro=mv(transpose(bi),omega)
    sonar_pos=add(pos,mv(r,g["sonar_origin_body_m"]));sonar_beam=mv(r,mv(bs,[0,0,-1]))
    sonar=-sonar_pos[2]/sonar_beam[2]+g["range_bias_m"]
    cp=add(pos,mv(r,g["camera_origin_body_m"]));beam=mv(r,mv(bc,[0,0,1]));depth=-cp[2]/beam[2]
    vc=mv(transpose(bc),add(v,w.cross(omega,g["camera_origin_body_m"])));wc=mv(transpose(bc),omega)
    return f,gyro,sonar,[vc[0]/depth+wc[1],vc[1]/depth-wc[0]],pos,r,mv(r,v)


def quadrature(records,start,end,g):
    # Different subdivision (12 instead of generator's 4/8). No smoothing.
    dt=records[0]["dt_us"];answer=[0.]*8;left=start
    while left<end:
        right=min(end,(left//dt+1)*dt)
        for i in range(12):
            center=left+(i+.5)*(right-left)/12;radius=(right-left)/24
            for sign in (-1,1):
                f,gyro,_,flow,*_=sensor_values(records,center+sign*radius/math.sqrt(3),g)
                answer=add(answer,times(f+gyro+flow,radius*1e-6))
        left=right
    impulse=[0.]*3;bi=transpose(rotation(g["body_from_imu_wxyz"]))
    for i,row in enumerate(records[1:-1]):
        if not start<=i*dt<end:continue
        dv=mv(C,sub(row["v_next"][:3],row["v"][:3]));dw=times(mv(C,sub(row["v_next"][3:6],row["v"][3:6])),-1)
        impulse=add(impulse,mv(bi,add(dv,w.cross(dw,g["imu_origin_body_m"]))))
    answer[:3]=add(answer[:3],impulse)
    return answer


def payloads(records):
    for record in records:w.all_finite(record)
    w.need(len(records)>=2 and records[-1]["kind"]=="complete" and records[-1]["rows"]==len(records)-2,"incomplete paired artifact")
    header=records[0]
    w.need(header["schema_version"]==1 and header["native_profile_admitted"] is False
           and header["control_admission"] is False and header["physical_operations"] is False
           and header["smooth_original_sensor_motion_contract_satisfied"] is False,"unjustified admission/smoothness")
    return header,records[1:-1]


def audit(window,packets,exposures,references,contract):
    mechanical=w.audit(window)
    w.need(mechanical["unresolved_transitions"]==0,"paired window has unresolved transitions")
    hp,ps=payloads(packets);he,es=payloads(exposures);hr,rs=payloads(references)
    kinds=["W2_impulse_aware_sensor_packets_not_native_admission","W2_sensor_exposures_diagnostic_only","W2_discrete_reference_never_observer_input"]
    for header,kind in zip((hp,he,hr),kinds):
        w.need(header["kind"]==kind and header["geometry"]==hp["geometry"],"wrong paired source kind/geometry")
        w.need(header["source_window_sha256"]==hp["source_window_sha256"] and header["contract_sha256"]==hp["contract_sha256"],"crossed pairing context")
        w.need(header["dt_us"]==window[0]["dt_us"] and header["steps"]==window[0]["steps"]
               and header["duration_us"]==window[0]["dt_us"]*window[0]["steps"],"source duration mismatch")
        w.need(header["delivery_delay_us"]==2000 and header["raw_and_attitude_period_us"]==5000
               and header["initial_point_imu_available"] is False,"changed acquisition/startup semantics")
        w.need(header["polar_native_from_sim"]==C and header["basis_determinant"]==-1
               and header["angular_native_from_sim"]=="det(C) C omega; rotation C R C^T","wrong reflected/axial convention")
    geometry=hp["geometry"]
    for key,value in contract["geometry"].items():w.need(geometry[key]==value,"nominal sensor geometry changed")
    w.need(geometry["gravity_mps2"]==9.80665,"nominal gravity changed")
    duration=hp["duration_us"];expected=[]
    for t in range(0,duration+1,5000):
        if t%100000==0:expected.append(("sonar",t,0))
        if t:expected.extend([("imu_raw",t,0),("imu_quaternion",t,0)])
        if t>=20000 and t%20000==0:expected.append(("flow",t,20000))
    w.need(len(ps)==len(expected),"missing or extra packet")
    counts={};worst_point=worst_flow=0.
    for row,(role,t,integration) in zip(ps,expected):
        w.need(set(row)=={"type","role","sequence","acquired_us","earliest_end_us","latest_end_us","arrival_us","integration_us","values","quality"},"truth/command leakage or unknown payload field")
        counts[role]=counts.get(role,0)+1
        w.need(row["type"]=="packet" and row["role"]==role and row["sequence"]==counts[role],"packet role/sequence changed")
        w.need(row["acquired_us"]==row["earliest_end_us"]==row["latest_end_us"]==1000000+t
               and row["arrival_us"]==1002000+t and row["integration_us"]==integration,"retimed packet")
        w.need(row["quality"]==(100 if role=="flow" else 0),"changed packet quality")
        values=w.vector(row["values"],6);f,gyro,sonar,_,_,r,_=sensor_values(window,t,geometry)
        if role=="sonar":error=w.distance(values,[sonar,0,0,0,0,0])
        elif role=="imu_raw":error=w.distance(values,f+gyro)
        elif role=="imu_quaternion":
            w.need(values[4:]==[0,0] and abs(sum(x*x for x in values[:4])-1)<1e-10,"invalid attitude packet")
            error=max(abs(a-b) for ra,rb in zip(rotation(values[:4]),multiply(r,rotation(geometry["body_from_imu_wxyz"]))) for a,b in zip(ra,rb))
        else:
            integral=quadrature(window,t-20000,t,geometry)[6:]
            decoded=mv(geometry["raw_to_angular_integral"],values[:2])
            w.need(values[2:]==[0]*4,"extra flow payload")
            error=w.distance(decoded,integral);worst_flow=max(worst_flow,error)
        w.need(error<1e-9,"independent sensor point/flow mismatch");worst_point=max(worst_point,error)
    w.need(len(es)==duration//5000 and len(rs)==duration//5000+1,"missing exposure/reference")
    worst_exposure=0.;exceeds=0
    force_allowance=contract["errors"]["force_base_error_mps2"]+contract["errors"]["bias_norm_error_mps2"]
    for i,row in enumerate(es):
        start,end=i*5000,(i+1)*5000
        w.need(row["start_us"]==start and row["end_us"]==end,"exposure timing changed")
        q=quadrature(window,start,end,geometry)
        for key in ("mean_specific_force_sensor_mps2","mean_gyro_sensor_radps","regular_specific_force_integral_sensor_mps",
                    "boundary_specific_force_integral_sensor_mps","world_specific_force_integral_mps"):w.vector(row[key],3)
        w.need(w.distance(times(add(row["regular_specific_force_integral_sensor_mps"],row["boundary_specific_force_integral_sensor_mps"]),200),
                          row["mean_specific_force_sensor_mps2"])<1e-9,"exposure decomposition mismatch")
        error=max(w.distance(row["mean_specific_force_sensor_mps2"],times(q[:3],200)),
                  w.distance(row["mean_gyro_sensor_radps"],times(q[3:6],200)))
        w.need(error<1e-8,"independent boxcar quadrature mismatch");worst_exposure=max(worst_exposure,error)
        point=sensor_values(window,end,geometry)[0]
        gap=math.sqrt(sum(x*x for x in sub(point,row["mean_specific_force_sensor_mps2"])))
        w.need(abs(gap-row["point_vs_boxcar_force_gap_mps2"])<1e-9,"point/boxcar mismatch censored")
        exceeds+=int(gap>force_allowance)
        expected_jumps=list(range(((start+hp["dt_us"]-1)//hp["dt_us"])*hp["dt_us"],end,hp["dt_us"]))
        w.need(row["net_velocity_jump_times_us"]==expected_jumps,"lost or moved boundary impulse")
        velocities=[]
        for t in (start,end):
            _,r,v,omega=state(window,t)
            velocities.append(mv(r,add(v,w.cross(omega,geometry["imu_origin_body_m"]))))
        expected_world=sub(sub(velocities[1],velocities[0]),[0,0,-geometry["gravity_mps2"]*.005])
        w.need(w.distance(expected_world,row["world_specific_force_integral_mps"])<1e-10,"independent world delta-velocity identity failed")
    for i,row in enumerate(rs):
        t=i*5000;_,_,_,_,pos,r,vel=sensor_values(window,t,geometry)
        w.need(row["time_us"]==1000000+t and row["not_an_observer_input"] is True,"reference authority/time changed")
        w.vector(row["position_world_m"],3);w.vector(row["velocity_world_mps"],3)
        w.vector(row["quaternion_world_from_body_wxyz"],4)
        w.need(max(abs(a-b) for ra,rb in zip(rotation(row["quaternion_world_from_body_wxyz"]),r) for a,b in zip(ra,rb))<1e-12,
               "reference quaternion mapping mismatch")
        w.need(w.distance(row["position_world_m"],pos)<1e-12 and w.distance(row["velocity_world_mps"],vel)<1e-12,"reference mapping mismatch")
    return {"kind":"W2_independent_paired_source_audit_not_native_qualification","packet_counts":counts,
            "worst_matrix_point_or_flow_residual":worst_point,"worst_optical_quadrature_difference_rad":worst_flow,
            "worst_boxcar_quadrature_residual":worst_exposure,
            "exposures_point_vs_boxcar_exceeds_original_force_base_plus_bias":exceeds,"force_base_plus_bias_mps2":force_allowance,
            "point_and_boxcar_semantics_interchangeable":False,"smooth_original_sensor_motion_contract_satisfied":False,
            "quadrature_error_certified":False,"original_native_qualification":False,"control_admission":False,"physical_operations":False}


def self_test(capture=None,native_replay=None):
    w.need(multiply(C,transpose(C))==[[1,0,0],[0,1,0],[0,0,1]],"improper frame")
    rejections=0;summary=None
    if capture:
        import pair_native_dynamics_packets as generator  # Test arrangement only.
        raw=subprocess.check_output([str(capture.resolve()),"--development-only","--scenario","tripod-stroke","--steps","500","--dt-us","2000"])
        window=w.load(raw);_,g=generator.fixture()
        ps,es,rs,_=generator.generate(window,g)
        contract={"geometry":{k:v for k,v in g.items() if k!="gravity_mps2"},"errors":{"force_base_error_mps2":.01,"bias_norm_error_mps2":.002}}
        common={"schema_version":1,"geometry":g,"source_window_sha256":"test","contract_sha256":"test","dt_us":2000,"steps":500,"duration_us":1000000,
                "delivery_delay_us":2000,"raw_and_attitude_period_us":5000,"initial_point_imu_available":False,
                "polar_native_from_sim":C,"basis_determinant":-1,"angular_native_from_sim":"det(C) C omega; rotation C R C^T",
                "smooth_original_sensor_motion_contract_satisfied":False,"native_profile_admitted":False,"control_admission":False,"physical_operations":False}
        wrap=lambda kind,rows:[dict(common,kind=kind)]+rows+[{"kind":"complete","rows":len(rows)}]
        packet=wrap("W2_impulse_aware_sensor_packets_not_native_admission",ps);exposure=wrap("W2_sensor_exposures_diagnostic_only",es);reference=wrap("W2_discrete_reference_never_observer_input",rs)
        summary=audit(window,packet,exposure,reference,contract)
        for mutation in range(12):
            badp=copy.deepcopy(packet);bade=copy.deepcopy(exposure)
            if mutation==0:badp.pop()
            elif mutation==1:badp[0]["native_profile_admitted"]=True
            elif mutation==2:badp[2]["values"][0]+=.1
            elif mutation==3:badp[2]["arrival_us"]+=1
            elif mutation==4:badp[2]["q"]=window[1]["q"]
            elif mutation==5:bade[1]["net_velocity_jump_times_us"].pop()
            elif mutation==6:bade[1]["mean_specific_force_sensor_mps2"][2]+=.1
            elif mutation==7:badp[0]["kind"]="E1_synthetic_native_packets_not_qualification"
            elif mutation==8:bade[0]["source_window_sha256"]="other"
            elif mutation==9:badp[2]["sequence"]+=1
            elif mutation==10:bade[1]["mean_specific_force_sensor_mps2"][0]=float("nan")
            else:bade[1]["world_specific_force_integral_mps"][0]+=.1
            try:audit(window,badp,bade,reference,contract)
            except (ValueError,KeyError):rejections+=1
            else:raise ValueError("corrupt or mislabelled paired source accepted")
    admission_rejected=False
    if native_replay:
        with tempfile.TemporaryDirectory(prefix="native-discrete-admission-") as directory:
            path=Path(directory)/"source-packets.jsonl";truth=Path(directory)/"source-truth.jsonl"
            path.write_text(json.dumps({"schema_version":1,"kind":"W2_impulse_aware_sensor_packets_not_native_admission"})+"\n")
            truth.write_text(json.dumps({"schema_version":1,"kind":"W2_discrete_reference_never_observer_input"})+"\n")
            result=subprocess.run([str(native_replay.resolve()),"--single",str(path),"--development-only","--imu-rate","200"],capture_output=True,text=True)
            w.need(result.returncode==2 and "unsupported packet schema/rate mismatch" in result.stderr,
                   "discrete source was admitted or failed for an unrelated reason")
            admission_rejected=True
    return {"kind":"W2_paired_source_checker_self_test_not_qualification","corrupt_or_mislabelled_rejections":rejections,
            "existing_native_replay_rejects_new_source":admission_rejected,
            "integration":summary,"control_admission":False,"physical_operations":False}


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument("--self-test",action="store_true");parser.add_argument("--capture",type=Path)
    parser.add_argument("--native-replay",type=Path,help="self-test only: prove existing replay rejects this new source")
    names=("window","packets","exposures","reference","contract")
    for name in names:parser.add_argument("--"+name,type=Path)
    parser.add_argument("--manifest",type=Path,help="explicit path-to-SHA256 mapping for every input")
    args=parser.parse_args()
    if args.self_test:return self_test(args.capture,args.native_replay)
    paths=[getattr(args,k) for k in names]
    w.need(all(p is not None for p in paths) and args.manifest is not None,"all explicit paths and checksum manifest required")
    manifest_raw=args.manifest.read_bytes();manifest=json.loads(manifest_raw,object_pairs_hook=w.unique)
    data=[p.read_bytes() for p in paths]
    for p,raw in zip(paths,data):w.need(manifest[str(p.resolve())]==hashlib.sha256(raw).hexdigest(),"input checksum mismatch")
    own=Path(__file__).read_bytes()
    window,packets,exposures,reference=[w.load(raw) for raw in data[:4]]
    contract=json.loads(data[4],object_pairs_hook=w.unique)
    w.need(packets[0]["source_window_sha256"]==hashlib.sha256(data[0]).hexdigest()
           and packets[0]["contract_sha256"]==hashlib.sha256(data[4]).hexdigest(),"crossed source/contract checksum")
    result=audit(window,packets,exposures,reference,contract)
    w.need(data==[p.read_bytes() for p in paths] and manifest_raw==args.manifest.read_bytes()
           and own==Path(__file__).read_bytes(),"inputs/checker changed during audit")
    result.update(source_and_input_sha256={str(p.resolve()):hashlib.sha256(raw).hexdigest() for p,raw in zip(paths,data)},
                  checker_sha256=hashlib.sha256(own).hexdigest(),window_auditor_sha256=hashlib.sha256(Path(w.__file__).read_bytes()).hexdigest())
    return result


if __name__=="__main__":print(json.dumps(main(),allow_nan=False))
