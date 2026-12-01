#!/usr/bin/env python3
"""Pair discrete mechanical windows with explicitly unadmitted sensor streams.

Pose follows each accepted semi-implicit SE(3) step. Net velocity changes are
boundary impulses, NOT a continuous-force or physical IMU bandwidth model.
Point samples and boxcar exposures stay separate. No observer is imported.
"""
import argparse
import bisect
import hashlib
import json
import math
from pathlib import Path

import audit_native_dynamics_window as w


def c(v):
    """Established reflected POLAR basis; determinant is -1, not +1."""
    return [-v[2],v[0],v[1]]


def angular(v):
    return scale(c(v),-1)  # Axial: det(C) C omega, as production imu_physics.


def plus(a,b):
    return [x+y for x,y in zip(a,b)]


def minus(a,b):
    return [x-y for x,y in zip(a,b)]


def scale(v,s):
    return [s*x for x in v]


def inv(q):
    return [-q[0],-q[1],-q[2],q[3]]


def xyzw(q):
    return [q[1],q[2],q[3],q[0]]


def native_pose(q):
    return c(q[:3]),[q[5],-q[3],-q[4],q[6]]  # C R C^T, not C quaternion.xyz.


def digest(data):
    return hashlib.sha256(data).hexdigest()


class Source:
    def __init__(self,records,geometry):
        self.header,self.rows=records[0],records[1:-1]
        self.dt_us=self.header["dt_us"]
        self.end_us=self.dt_us*len(self.rows)
        self.ends=[(i+1)*self.dt_us for i in range(len(self.rows))]
        self.g=geometry
        for key in ("imu_origin_body_m","sonar_origin_body_m","camera_origin_body_m"):
            w.vector(geometry[key],3)
        for key in ("body_from_imu_wxyz","body_from_sonar_wxyz","body_from_camera_wxyz"):
            q=w.vector(geometry[key],4)
            w.need(abs(sum(x*x for x in q)-1)<1e-12,"bad sensor mount quaternion")
        w.need(w.finite(geometry["gravity_mps2"])>0,"bad gravity")
        w.finite(geometry["range_bias_m"])
        a=w.matrix(geometry["raw_to_angular_integral"],2,2)
        self.det=a[0][0]*a[1][1]-a[0][1]*a[1][0]
        w.need(abs(self.det)>1e-20,"singular optical calibration")

    def point(self,time_us,left=True):
        w.need(type(time_us) in (int,float) and 0<=time_us<=self.end_us,"source extrapolation")
        j=(bisect.bisect_left(self.ends,time_us) if left else bisect.bisect_right(self.ends,time_us))
        j=min(j,len(self.rows)-1);row=self.rows[j]
        pose=w.integrate(row["q"],row["v_next"],(time_us-j*self.dt_us)*1e-6)
        if time_us==0 and left:
            velocity=self.header["initial_v"]
        else:
            velocity=row["v_next"]
        position,q=native_pose(pose)
        vb,omega=c(velocity[:3]),angular(velocity[3:6])
        return {"position":position,"q_xyzw":q,"body_velocity":vb,"omega":omega,
                "velocity_world":w.rotate(q,vb)}

    def force(self,state):
        # Inside a constant-body-twist segment; no smoothed acceleration.
        omega=state["omega"];r=self.g["imu_origin_body_m"]
        centrifugal=plus(w.cross(omega,state["body_velocity"]),w.cross(omega,w.cross(omega,r)))
        gravity=w.rotate(inv(state["q_xyzw"]),[0,0,-self.g["gravity_mps2"]])
        return w.rotate(inv(xyzw(self.g["body_from_imu_wxyz"])),minus(centrifugal,gravity))

    def gyro(self,state):
        return w.rotate(inv(xyzw(self.g["body_from_imu_wxyz"])),state["omega"])

    def ray_depth(self,state,origin,mount):
        position=plus(state["position"],w.rotate(state["q_xyzw"],origin))
        direction=w.rotate(state["q_xyzw"],w.rotate(xyzw(mount),[0,0,1]))
        w.need(direction[2]<-.1,"ray not safely directed at the declared plane")
        depth=-position[2]/direction[2]
        w.need(depth>0,"sensor ray behind plane")
        return depth

    def sonar(self,state):
        # Sonar's declared principal ray is body -Z; camera's is camera +Z.
        sonar=xyzw(self.g["body_from_sonar_wxyz"])
        down=w.rotate(sonar,[0,0,-1])
        position=plus(state["position"],w.rotate(state["q_xyzw"],self.g["sonar_origin_body_m"]))
        direction=w.rotate(state["q_xyzw"],down)
        w.need(direction[2]<-.1 and position[2]>0,"sonar plane/ray invalid")
        return -position[2]/direction[2]+self.g["range_bias_m"]

    def image_rate(self,state):
        mount=self.g["body_from_camera_wxyz"];q=inv(xyzw(mount))
        velocity=w.rotate(q,plus(state["body_velocity"],w.cross(state["omega"],self.g["camera_origin_body_m"])))
        omega=w.rotate(q,state["omega"])
        depth=self.ray_depth(state,self.g["camera_origin_body_m"],mount)
        return [velocity[0]/depth+omega[1],velocity[1]/depth-omega[0]]

    def spans(self,start,end):
        w.need(type(start) is int and type(end) is int and 0<=start<end<=self.end_us,"invalid exposure")
        result=[];left=start
        while left<end:
            right=min(end,(left//self.dt_us+1)*self.dt_us)
            result.append((left,right));left=right
        return result

    def exposure(self,start,end):
        regular=[0.]*3;impulse=[0.]*3;gyro=[0.]*3
        world_regular=[0.]*3;world_impulse=[0.]*3;jumps=[]
        mount_inv=inv(xyzw(self.g["body_from_imu_wxyz"]))
        gravity=[0,0,-self.g["gravity_mps2"]];r=self.g["imu_origin_body_m"]
        for left,right in self.spans(start,end):
            s=self.point(left,left=False);t=(right-left)*1e-6;omega=s["omega"]
            theta=math.sqrt(sum(x*x for x in omega))*t
            a=t*t*(.5-theta*theta/24+theta**4/720) if theta<1e-4 else (1-math.cos(theta))/sum(x*x for x in omega)
            b=t**3*(1/6-theta*theta/120+theta**4/5040) if theta<1e-4 else (theta-math.sin(theta))/(math.sqrt(sum(x*x for x in omega))**3)
            g0=w.rotate(inv(s["q_xyzw"]),gravity)
            integrated_gravity=plus(minus(scale(g0,t),scale(w.cross(omega,g0),a)),scale(w.cross(omega,w.cross(omega,g0)),b))
            centrifugal=plus(w.cross(omega,s["body_velocity"]),w.cross(omega,w.cross(omega,r)))
            regular=plus(regular,w.rotate(mount_inv,minus(scale(centrifugal,t),integrated_gravity)))
            gyro=plus(gyro,scale(self.gyro(s),t))
            before=plus(s["body_velocity"],w.cross(omega,r))
            after_state=self.point(right,left=True)
            after=plus(after_state["body_velocity"],w.cross(after_state["omega"],r))
            world_regular=plus(world_regular,minus(minus(w.rotate(after_state["q_xyzw"],after),w.rotate(s["q_xyzw"],before)),scale(gravity,t)))
        for j,row in enumerate(self.rows):
            at=j*self.dt_us
            if not start<=at<end:continue
            delta=plus(c(minus(row["v_next"][:3],row["v"][:3])),w.cross(angular(minus(row["v_next"][3:6],row["v"][3:6])),r))
            impulse=plus(impulse,w.rotate(mount_inv,delta))
            _,q=native_pose(row["q"]);world_impulse=plus(world_impulse,w.rotate(q,delta))
            jumps.append(at)
        # Identity uses left limits: impulses at start included, end excluded.
        first,last=self.point(start),self.point(end)
        sensor_velocity=lambda s:w.rotate(s["q_xyzw"],plus(s["body_velocity"],w.cross(s["omega"],r)))
        expected=minus(minus(sensor_velocity(last),sensor_velocity(first)),scale(gravity,(end-start)*1e-6))
        world=plus(world_regular,world_impulse)
        w.need(w.distance(world,expected)<1e-10,"world delta-velocity/force identity mismatch")
        return {"start_us":start,"end_us":end,"regular_specific_force_integral_sensor_mps":regular,
                "boundary_specific_force_integral_sensor_mps":impulse,
                "mean_specific_force_sensor_mps2":scale(plus(regular,impulse),1e6/(end-start)),
                "mean_gyro_sensor_radps":scale(gyro,1e6/(end-start)),
                "world_specific_force_integral_mps":world,"world_delta_velocity_identity_residual_mps":w.distance(world,expected),
                "net_velocity_jump_times_us":jumps,"boundary_law":"all discrete net dynamics, not contact impulses alone"}

    def flow(self,start,end,panels=8):
        result=[0.,0.];node=1/math.sqrt(3)
        for left,right in self.spans(start,end):
            for panel in range(panels):
                middle=left+(panel+.5)*(right-left)/panels
                radius=(right-left)/(2*panels)
                for sign in (-1,1):
                    rate=self.image_rate(self.point(middle+sign*radius*node))
                    result=plus(result,scale(rate,radius*1e-6))
        return result


def contract_geometry(contract):
    w.need(contract["kind"]=="C1_compiled_synthetic_candidate_inventory_not_qualification","wrong compiled geometry contract")
    for key in ("control_admission","physical_operations","physical_calibration","observer_invoked"):
        w.need(contract[key] is False,"contract authority changed")
    source=contract["geometry"]
    g=dict(source)
    gravity=source["gravity_magnitude_mps2"]
    w.need(gravity[0]<=9.80665<=gravity[1],"nominal gravity outside contract")
    g["gravity_mps2"]=9.80665
    return g


def generate(records,g):
    audit=w.audit(records)
    w.need(audit["unresolved_transitions"]==0,"cannot pair incomplete/retried/unmapped dynamics; no sample discarded")
    s=Source(records,g);packets=[];exposures=[];references=[];count={k:0 for k in ("sonar","imu_raw","imu_quaternion","flow")}
    def emit(role,t,values,exposure=0):
        count[role]+=1
        packets.append({"type":"packet","role":role,"sequence":count[role],"acquired_us":1000000+t,
                        "earliest_end_us":1000000+t,"latest_end_us":1000000+t,"arrival_us":1002000+t,
                        "integration_us":exposure,"values":values+[0.]*(6-len(values)),"quality":100 if role=="flow" else 0})
    for t in range(0,s.end_us+1,5000):
        state=s.point(t)
        if t%100000==0:emit("sonar",t,[s.sonar(state)])
        if t:
            point_force=s.force(state);emit("imu_raw",t,point_force+s.gyro(state))
            imu_q=w.quaternion_product(state["q_xyzw"],xyzw(g["body_from_imu_wxyz"]))
            emit("imu_quaternion",t,[imu_q[3]]+imu_q[:3])
            exposure=s.exposure(t-5000,t)
            exposure["point_vs_boxcar_force_gap_mps2"]=math.sqrt(sum(x*x for x in minus(point_force,exposure["mean_specific_force_sensor_mps2"])))
            exposures.append(exposure)
        references.append({"time_us":1000000+t,"position_world_m":state["position"],"velocity_world_mps":state["velocity_world"],
                           "quaternion_world_from_body_wxyz":[state["q_xyzw"][3]]+state["q_xyzw"][:3],
                           "gyro_body_radps_left_limit":state["omega"],"not_an_observer_input":True})
        if t>=20000 and t%20000==0:
            low,high=s.flow(t-20000,t,4),s.flow(t-20000,t,8)
            a=g["raw_to_angular_integral"];raw=[(a[1][1]*high[0]-a[0][1]*high[1])/s.det,(-a[1][0]*high[0]+a[0][0]*high[1])/s.det]
            emit("flow",t,raw,20000)
            references[-1]["flow_integral_rad"]=high
            references[-1]["flow_quadrature_4_vs_8_difference_rad"]=w.distance(low,high)
    summary={"steps":len(s.rows),"counts":count,"initial_point_imu_unavailable":True,
             "initial_point_imu_reason":"no prehistory; not silently supplied as a zero reading",
             "max_point_vs_boxcar_force_gap_mps2":max([0.]+[x["point_vs_boxcar_force_gap_mps2"] for x in exposures]),
             "max_world_delta_velocity_identity_residual_mps":max([0.]+[x["world_delta_velocity_identity_residual_mps"] for x in exposures]),
             "quadrature_error_certified":False,"smooth_original_sensor_motion_contract_satisfied":False,
             "native_qualification":False,"control_admission":False,"physical_operations":False}
    return packets,exposures,references,summary


def fixture(freefall=False,spin=False):
    q=[0,.2,0,0,0,0,1]+[0.]*18;v=[0.]*24;rows=[]
    if spin:v[:6]=[0,0,-.1,0,.5,0]
    initial_q,initial_v=q[:],v[:]
    for i in range(40):
        next_v=v[:]
        if freefall:next_v[1]-=9.80665*.001
        next_q=w.integrate(q,next_v,.001)
        rows.append({"q":q,"v":v,"q_next":next_q,"v_next":next_v});q,v=next_q,next_v
    g={"imu_origin_body_m":[.04,-.025,.04],"sonar_origin_body_m":[.02,-.01,.015],"camera_origin_body_m":[.035,.01,.04],
       "body_from_imu_wxyz":[1,0,0,0],"body_from_sonar_wxyz":[1,0,0,0],"body_from_camera_wxyz":[0,1,0,0],
       "gravity_mps2":9.80665,"range_bias_m":.005,"raw_to_angular_integral":[[.001,0],[0,.001]]}
    return [{"dt_us":1000,"initial_q":initial_q,"initial_v":initial_v}]+rows+[{}],g


def self_test():
    records,g=fixture();s=Source(records,g)
    w.need(w.distance(c([1,2,3]),[-3,1,2])==0,"frame conversion")
    w.need(w.distance(s.force(s.point(10000)),[0,0,9.80665])<1e-12,"stationary force sign")
    w.need(abs(s.sonar(s.point(10000))-.22)<1e-12,"range origin/bias")
    records,g=fixture(True);s=Source(records,g);exposure=s.exposure(0,20000)
    w.need(w.distance(exposure["mean_specific_force_sensor_mps2"],[0,0,0])<1e-12,"freefall boxcar not zero")
    w.need(abs(s.force(s.point(20000))[2]-9.80665)<1e-12,"point-vs-boxcar distinction lost")
    records,g=fixture(spin=True);s=Source(records,g)
    state=s.point(20000);w.need(w.distance(state["omega"],[0,0,-.5])<1e-14,"axial vector convention")
    w.need(w.distance(c(w.cross([1,2,3],[3,2,1])),w.cross(angular([1,2,3]),c([3,2,1])))<1e-14,"reflected cross-product covariance")
    flow=s.flow(0,20000)
    w.need(w.distance(flow,scale(s.image_rate(state),.02))<1e-12,"constant body-twist optical integral")
    s.exposure(0,20000)
    for start,end in ((-1,1000),(0,50000),(2000,1000)):
        try:s.exposure(start,end)
        except ValueError:pass
        else:raise ValueError("unsupported/extrapolated exposure accepted")
    return {"kind":"W2_impulse_aware_pairing_self_test_not_qualification","stationary_freefall_spin_controls":True,
            "point_boxcar_distinction_preserved":True,"control_admission":False,"physical_operations":False}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test",action="store_true")
    for name in ("window","contract","packets","exposures","reference"):parser.add_argument("--"+name,type=Path)
    parser.add_argument("--window-sha256");parser.add_argument("--contract-sha256")
    args=parser.parse_args()
    if args.self_test:return self_test()
    w.need(all(getattr(args,k) is not None for k in ("window","contract","packets","exposures","reference")),"all explicit paths required")
    paths=[args.window,args.contract];raw=[p.read_bytes() for p in paths]
    w.need(digest(raw[0])==args.window_sha256 and digest(raw[1])==args.contract_sha256,"source/contract checksum mismatch")
    outputs=[args.packets,args.exposures,args.reference]
    w.need(len({p.resolve() for p in outputs+paths})==5 and all(not p.exists() for p in outputs),"outputs must be distinct NEW paths")
    own=Path(__file__).read_bytes();helper=Path(w.__file__).read_bytes()
    records=w.load(raw[0]);contract=json.loads(raw[1],object_pairs_hook=w.unique)
    g=contract_geometry(contract);packets,exposures,reference,summary=generate(records,g)
    common={"schema_version":1,"source_window_sha256":digest(raw[0]),"contract_sha256":digest(raw[1]),
            "source_generator_sha256":digest(own),"window_auditor_sha256":digest(helper),"geometry":g,
            "source_model":"piecewise_SE3_constant_body_twist_with_net_velocity_jumps_at_step_start",
            "polar_native_from_sim":[[0,0,-1],[1,0,0],[0,1,0]],"basis_determinant":-1,
            "angular_native_from_sim":"det(C) C omega; rotation C R C^T",
            "discrete_impulses_are_continuous_physical_robot_truth":False,
            "point_sample_semantics":"left limit at boundaries; regular force excludes boundary impulses",
            "boxcar_semantics":"uniform sensor-axis integration [start,end), includes all net velocity jumps; not device-qualified",
            "dt_us":records[0]["dt_us"],"steps":records[0]["steps"],"duration_us":records[0]["dt_us"]*records[0]["steps"],
            "raw_and_attitude_period_us":5000,"delivery_delay_us":2000,"initial_point_imu_available":False,
            "smooth_original_sensor_motion_contract_satisfied":False,
            "native_profile_admitted":False,"control_admission":False,"physical_operations":False}
    for out,kind,rows in zip(outputs,("W2_impulse_aware_sensor_packets_not_native_admission","W2_sensor_exposures_diagnostic_only","W2_discrete_reference_never_observer_input"),(packets,exposures,reference)):
        with out.open("x") as stream:
            stream.write(json.dumps(dict(common,kind=kind),allow_nan=False)+"\n")
            for row in rows:stream.write(json.dumps(row,allow_nan=False)+"\n")
            stream.write(json.dumps({"kind":"complete","rows":len(rows),"control_admission":False,"physical_operations":False})+"\n")
    w.need(raw==[p.read_bytes() for p in paths] and own==Path(__file__).read_bytes() and helper==Path(w.__file__).read_bytes(),"inputs/source changed while pairing")
    summary.update(kind="W2_paired_sensor_source_diagnostic_not_native_qualification",source_window_sha256=digest(raw[0]),
                   contract_sha256=digest(raw[1]),source_generator_sha256=digest(own),window_auditor_sha256=digest(helper))
    return summary


if __name__=="__main__":print(json.dumps(main(),allow_nan=False))
