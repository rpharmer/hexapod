#!/usr/bin/env python3
"""Pair an explicitly validated committed substep journal, offline only.

Only PROVEN uniform actual chains are supported in this first version.
Variable-duration chains are refused, never resampled or filled with guesses.
Original point/boxcar/impulse semantics and native-replay rejection stay intact.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import audit_native_dynamics_window as w
import audit_native_accepted_substeps as committed
import pair_native_dynamics_packets as base

xyzw=base.xyzw
minus=base.minus
digest=base.digest

def generate(records,g):
    view,audit=committed.uniform_source_view(records)
    s=base.Source(view,g);packets=[];exposures=[];references=[];count={k:0 for k in ("sonar","imu_raw","imu_quaternion","flow")}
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
    summary={"steps":len(s.rows),"committed_journal":audit,"counts":count,"initial_point_imu_unavailable":True,
             "initial_point_imu_reason":"no prehistory; not silently supplied as a zero reading",
             "max_point_vs_boxcar_force_gap_mps2":max([0.]+[x["point_vs_boxcar_force_gap_mps2"] for x in exposures]),
             "max_world_delta_velocity_identity_residual_mps":max([0.]+[x["world_delta_velocity_identity_residual_mps"] for x in exposures]),
             "quadrature_error_certified":False,"smooth_original_sensor_motion_contract_satisfied":False,
             "native_qualification":False,"control_admission":False,"physical_operations":False}
    return packets,exposures,references,summary



def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("window","contract","packets","exposures","reference"):parser.add_argument("--"+name,type=Path)
    parser.add_argument("--window-sha256");parser.add_argument("--contract-sha256")
    args=parser.parse_args()
    w.need(all(getattr(args,k) is not None for k in ("window","contract","packets","exposures","reference")),"all explicit paths required")
    paths=[args.window,args.contract];raw=[p.read_bytes() for p in paths]
    w.need(digest(raw[0])==args.window_sha256 and digest(raw[1])==args.contract_sha256,"source/contract checksum mismatch")
    outputs=[args.packets,args.exposures,args.reference]
    w.need(len({p.resolve() for p in outputs+paths})==5 and all(not p.exists() for p in outputs),"outputs must be distinct NEW paths")
    own=Path(__file__).read_bytes();helper=Path(committed.__file__).read_bytes()
    sources=[Path(__file__),Path(base.__file__),Path(committed.__file__),Path(w.__file__)]
    guards={str(path.resolve()):digest(path.read_bytes()) for path in sources+paths}
    records=w.load(raw[0]);contract=json.loads(raw[1],object_pairs_hook=w.unique)
    g=base.contract_geometry(contract);packets,exposures,reference,summary=generate(records,g)
    common={"schema_version":1,"source_window_sha256":digest(raw[0]),"contract_sha256":digest(raw[1]),
            "committed_journal_schema_version":3,"accepted_substep_source_required":True,
            "source_and_input_sha256":guards,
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
    for out,kind,rows in zip(outputs,("W2_committed_substep_sensor_packets_not_native_admission","W2_committed_substep_exposures_diagnostic_only","W2_committed_substep_reference_never_observer_input"),(packets,exposures,reference)):
        with out.open("x") as stream:
            stream.write(json.dumps(dict(common,kind=kind),allow_nan=False)+"\n")
            for row in rows:stream.write(json.dumps(row,allow_nan=False)+"\n")
            stream.write(json.dumps({"kind":"complete","rows":len(rows),"control_admission":False,"physical_operations":False})+"\n")
    w.need(raw==[p.read_bytes() for p in paths] and own==Path(__file__).read_bytes() and helper==Path(committed.__file__).read_bytes(),"inputs/source changed while pairing")
    w.need(all(digest(Path(path).read_bytes())==checksum for path,checksum in guards.items()),"source chain changed while pairing")
    summary.update(kind="W2_committed_substep_pairing_diagnostic_not_native_qualification",source_window_sha256=digest(raw[0]),
                   contract_sha256=digest(raw[1]),source_generator_sha256=digest(own),window_auditor_sha256=digest(helper),
                   source_and_input_sha256=guards)
    return summary


if __name__=="__main__":print(json.dumps(main(),allow_nan=False))
