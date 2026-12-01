#!/usr/bin/env python3
"""W2 articulated-window integrity/equation checks, not physical admission.

Simulation truth is a positive control, never a substitute for physical joint
measurements. Missing data, retries and unsupported contacts remain unresolved.
Optional impulse reconstruction searches a numerical witness, not an exclusion.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import subprocess

from audit_native_robot_feasibility import finite, matrix, need, unique, vector

ROOT = Path(__file__).resolve().parents[2]


def maximum(values):
    return max([0.0]+list(values))


def distance(a, b):
    return maximum(abs(x-y) for x, y in zip(a, b))


def matvec(a, x):
    return [sum(c*v for c, v in zip(row, x)) for row in a]


def positive_definite(a):
    # Numeric schema check, not a certified coefficient-error enclosure.
    lower=[[0.0]*len(a) for _ in a]
    for i in range(len(a)):
        for j in range(i+1):
            value=a[i][j]-sum(lower[i][k]*lower[j][k] for k in range(j))
            if i==j:
                need(value>0 and math.isfinite(value),"inverse mass not positive definite")
                lower[i][j]=math.sqrt(value)
            else: lower[i][j]=value/lower[j][j]


def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def quaternion_product(a, b):  # xyzw, unlike native sensor wxyz.
    c = cross(a[:3], b[:3])
    return [a[3]*b[i]+b[3]*a[i]+c[i] for i in range(3)]+[
        a[3]*b[3]-sum(a[i]*b[i] for i in range(3))]


def rotate(q, v):
    first = cross(q[:3], v)
    second = cross(q[:3], first)
    return [v[i]+2*(q[3]*first[i]+second[i]) for i in range(3)]


def integrate(q, velocity, dt):
    """Independent SE(3) exponential, with LOCAL linear/angular tangent."""
    angle = [dt*x for x in velocity[3:6]]
    length = math.sqrt(sum(x*x for x in angle))
    if length < 1e-5:
        t2 = length*length
        a = .5-t2/24+t2*t2/720
        b = 1/6-t2/120+t2*t2/5040
        s = .5-t2/48+t2*t2/3840
    else:
        a = (1-math.cos(length))/(length*length)
        b = (length-math.sin(length))/(length**3)
        s = math.sin(length/2)/length
    shift = [dt*x for x in velocity[:3]]
    first = cross(angle, shift);second = cross(angle, first)
    translated = rotate(q[3:7], [shift[i]+a*first[i]+b*second[i] for i in range(3)])
    rotation = quaternion_product(q[3:7], [s*x for x in angle]+[math.cos(length/2)])
    return [q[i]+translated[i] for i in range(3)]+rotation+[
        q[7+i]+dt*velocity[6+i] for i in range(18)]


def pose_error(a, b):
    # Sign-equivalent quaternion and periodic revolute coordinates.
    return max(distance(a[:3], b[:3]),
               min(distance(a[3:7], b[3:7]), distance(a[3:7], [-x for x in b[3:7]])),
               maximum(abs(math.remainder(x-y, 2*math.pi)) for x, y in zip(a[7:], b[7:])))


def all_finite(value):
    if isinstance(value, dict):
        for item in value.values(): all_finite(item)
    elif isinstance(value, list):
        for item in value: all_finite(item)
    elif isinstance(value, (float, int)) and not isinstance(value, bool):
        finite(value)


def integer(value, low, high):
    need(type(value) is int and low <= value <= high, "invalid integer/identity")


def state(q, v):
    vector(q, 25);vector(v, 24)
    need(abs(sum(x*x for x in q[3:7])-1) < 1e-10, "invalid floating quaternion")


def validate(records):
    need(len(records) >= 3, "missing complete articulated window")
    for record in records:
        all_finite(record)
        need(record["control_admission"] is False and record["physical_operations"] is False, "scope/authority mismatch")
    header, done = records[0], records[-1]
    need(header["kind"] == "W2_simulated_articulated_window_header" and header["schema_version"] in (1,2), "wrong history schema")
    need(header["frame"] == "sim_world_Y_up" and header["tangent"] == "Pinocchio_LOCAL_linear_then_angular_then_wire_joints", "wrong history frame/tangent")
    need(header["solver_mode"] == 1 and header["solver_iterations"] == 24, "production mode/cap changed")
    need(header["max_linear_speed_mps"] == 2 and header["max_angular_speed_radps"] == 10, "speed guards changed")
    contract = header["initial_state_contract"]
    need(contract == {"simulation_truth": True, "physical_encoder_measurement": False,
                      "physical_joint_bounds_known": False, "physical_model_discrepancy_bounded": False},
         "unjustified physical initial-state claim")
    need(header["sensor_equations_joined"] is False and header["rail_observed"] is False
         and header["nominal_actuator_voltage_v"] == 6, "unsupported sensor/voltage evidence")
    need(header["scenario"] in ("freefall", "stand", "joint-motion", "tripod-stroke"), "unsupported window scenario")
    need(header["schema_version"]>=2 or header["scenario"]!="tripod-stroke","missing moving-support schema")
    need(len(header["model_source_sha256"]) == 64 and all(c in "0123456789abcdef" for c in header["model_source_sha256"]), "missing model identity")
    integer(header["steps"], 1, 1000);integer(header["dt_us"], 1000, 10000)
    state(header["initial_q"], header["initial_v"]);vector(header["wire_zero_angles_rad"], 18)
    for key in ("stall_torque_nm", "no_load_speed_radps"):
        need(all(x>0 for x in vector(header[key],18)), "invalid nominal actuator envelope")
    need(len(records) == header["steps"]+2 and done["kind"] == "complete" and done["steps"] == header["steps"], "truncated window")
    previous_q, previous_v = header["initial_q"], header["initial_v"]
    counts = [0, 0, 0];previous_retries=0
    for index, row in enumerate(records[1:-1]):
        need(row["kind"] == "transition" and type(row["index"]) is int and row["index"] == index
             and type(row["time_us"]) is int and row["time_us"] == index*header["dt_us"], "nonchronological history")
        state(row["q"], row["v"]);state(row["q_next"], row["v_next"])
        need(pose_error(previous_q, row["q"]) < 1e-12 and distance(previous_v, row["v"]) < 1e-12, "state discontinuity/missing transition")
        vector(row["targets_rad"], 18);vector(row["torques_nm"], 24)
        vector(row["free_acceleration"], 24);vector(row["applied_acceleration"], 24)
        inverse = matrix(row["inverse_mass"], 24, 24)
        need(all(inverse[i][i] > 0 for i in range(24)), "nonpositive inverse mass")
        need(maximum(abs(inverse[i][j]-inverse[j][i])/max(1,abs(inverse[i][j]),abs(inverse[j][i]))
                     for i in range(24) for j in range(24)) < 1e-9, "asymmetric inverse mass")
        positive_definite(inverse)
        need(type(row["accepted"]) is bool and type(row["last_balance_present"]) is bool, "invalid acceptance flags")
        integer(row["status"], 0, 3);integer(row["retries"], 0, 10000);integer(row["failure_reason"], 0, 100)
        need(row["retries"]>=previous_retries,"cumulative retry counter decreased")
        previous_retries=row["retries"]
        integer(row["reported_contact_constraints"], 0, 1000)
        integer(row["unrepresented_nonadjacent_manifolds"],0,1000)
        need(row["accepted"] == (row["status"] in (0,1)), "invalid held/accepted status")
        if row["accepted"]: need(row["last_balance_present"], "missing actual applied servo balance")
        finite(row["last_balance_dt_s"]);finite(row["dense_ABA_relative_error"])
        for key in ("reported_energy_delta_j", "reported_actuator_work_j",
                    "preintegration_linear_speed_mps", "preintegration_angular_speed_radps",
                    "energy_before_j","energy_after_j","kinetic_oracle_residual_j","uninstrumented_twin_state_error"):
            finite(row[key])
        need(0<=row["uninstrumented_twin_state_error"]<1e-12,"instrumentation changed trajectory")
        vector(row["post_link_linear_speed_mps"],19);vector(row["post_link_angular_speed_radps"],19)
        if header["schema_version"]>=2:
            vector(row["leg_contact_count"],6);vector(row["leg_normal_impulse_ns"],6)
            for count in row["leg_contact_count"]: integer(count,0,255)
        need(maximum(abs(x) for x in row["torques_nm"][:6]) == 0, "invented base actuator")
        contact_ids=set()
        for contact in row["detected_contacts"]:
            integer(contact["body_id"], 0, 10000);integer(contact["leg_index"], -1, 5)
            vector(contact["point_sim_m"], 3);normal = vector(contact["normal_sim"], 3)
            need(abs(sum(x*x for x in normal)-1) < 1e-10, "invalid contact normal")
            finite(contact["penetration_m"]);need(finite(contact["friction"]) >= 0, "negative friction")
            matrix(contact["jacobian_sim_world"], 3, 24)
            for key in ("manifold_pair_key","contact_key","feature_key"):
                integer(contact[key],0,2**64-1)
            integer(contact["manifold_type"],0,255);integer(contact["persistence_age"],0,65535)
            identity=(contact["manifold_pair_key"],contact["manifold_type"],contact["contact_key"])
            need(identity not in contact_ids,"duplicate contact identity");contact_ids.add(identity)
        counts[0 if row["status"] == 0 else (1 if row["status"] == 1 else 2)] += 1
        previous_q, previous_v = row["q_next"], row["v_next"]
    for key in ("healthy","recovered","rejected"): integer(done[key],0,header["steps"])
    need([done[k] for k in ("healthy","recovered","rejected")] == counts, "inconsistent completion ledger")


def impulse_candidate(row, dt):
    import numpy as np
    inverse = np.asarray(row["inverse_mass"])
    contacts = row["detected_contacts"]
    required = np.asarray(row["v_next"])-np.asarray(row["v"])-dt*np.asarray(row["applied_acceleration"])
    if contacts:
        jac = np.vstack([c["jacobian_sim_world"] for c in contacts])
        response = inverse@jac.T
        impulses = np.linalg.lstsq(response, required, rcond=1e-12)[0].reshape((-1,3))
        residual = float(np.max(np.abs(response@impulses.flatten()-required)))
        cone = max([0.]+[float(np.linalg.norm(p-np.dot(p,c["normal_sim"])*np.asarray(c["normal_sim"]))
                              -c["friction"]*np.dot(p,c["normal_sim"])) for p,c in zip(impulses,contacts)])
        negative = max([0.]+[-float(np.dot(p,c["normal_sim"])) for p,c in zip(impulses,contacts)])
        work = float(np.dot(impulses.flatten(), jac@((np.asarray(row["v"])+np.asarray(row["v_next"]))/2)))
    else:
        residual = float(np.max(np.abs(required)));cone=negative=work=0.;impulses=np.empty((0,3))
    ok = residual <= 1e-8 and cone <= 1e-8 and negative <= 1e-8
    return {"status": "numerical_impulse_witness" if ok else "unresolved_no_least_squares_cone_witness",
            "momentum_residual_mps": residual, "cone_residual_ns": cone, "negative_normal_ns": negative,
            "impulses_sim_ns": impulses.tolist(), "midpoint_contact_work_j": work,
            "energy_delta_minus_actuator_and_contact_work_j":row["energy_after_j"]-row["energy_before_j"]-row["reported_actuator_work_j"]-work,
            "energy_defect_scope":"discrete step/integrator residual, not a physical power measurement",
            "nonlinear_complementarity_proved": False, "physical_exclusion_proved": False}


def audit(records, solve_impulses=False):
    validate(records);header = records[0];dt = header["dt_us"]*1e-6
    rows=[];worst_pose=worst_affine=worst_oracle=0.;previous_retries=0
    for row in records[1:-1]:
        retry_delta=row["retries"]-previous_retries;previous_retries=row["retries"]
        simple = (row["accepted"] and row["status"] == 0 and retry_delta == 0
                  and abs(row["last_balance_dt_s"]-dt) < 1e-14
                  and row["unrepresented_nonadjacent_manifolds"]==0
                  and row["reported_contact_constraints"]==len(row["detected_contacts"]))
        result={"index":row["index"],"retry_counter_delta":retry_delta,
                "status":"unresolved_substeps_or_contact_mapping_not_complete"}
        if simple:
            pose = pose_error(integrate(row["q"], row["v_next"], dt), row["q_next"])
            response = matvec(row["inverse_mass"],row["torques_nm"])
            affine = distance([x+y for x,y in zip(row["free_acceleration"],response)],row["applied_acceleration"])
            need(pose < 1e-9 and affine < 1e-8 and row["dense_ABA_relative_error"] < 1e-9, "known trajectory equation/mapping mismatch")
            need(row["preintegration_linear_speed_mps"] <= header["max_linear_speed_mps"]
                 and row["preintegration_angular_speed_radps"] <= header["max_angular_speed_radps"], "accepted speed violation")
            need(max(row["post_link_linear_speed_mps"])<=header["max_linear_speed_mps"]
                 and max(row["post_link_angular_speed_radps"])<=header["max_angular_speed_radps"],"published link speed violation")
            for torque,rate,stall,speed in zip(row["torques_nm"][6:],row["v"][6:],header["stall_torque_nm"],header["no_load_speed_radps"]):
                cap=stall*(max(0,1-abs(rate)/speed) if torque*rate>0 else 1)
                need(abs(torque)<=cap+1e-10,"applied torque outside nominal vin envelope")
            work=dt*sum(t*r for t,r in zip(row["torques_nm"],row["v"]))
            need(abs(work-row["reported_actuator_work_j"])<1e-10,"actuator work convention mismatch")
            need(abs(row["energy_after_j"]-row["energy_before_j"]-row["reported_energy_delta_j"])<1e-9,"energy ledger mismatch")
            need(row["kinetic_oracle_residual_j"]<1e-9,"generalized/body kinetic energy mismatch")
            worst_pose=max(worst_pose,pose);worst_affine=max(worst_affine,affine);worst_oracle=max(worst_oracle,row["dense_ABA_relative_error"])
            result.update(status="numerical_single_transition_consistent",pose_residual=pose,affine_acceleration_residual=affine)
            if solve_impulses: result["impulse_reconstruction"]=impulse_candidate(row,dt)
        rows.append(result)
    return {"schema_version":1,"kind":"W2_simulated_window_checks_not_physical_qualification",
            "scenario":header["scenario"],"steps":header["steps"],"transitions":rows,
            "worst_pose_residual":worst_pose,"worst_affine_acceleration_residual":worst_affine,
            "worst_dense_ABA_relative_error":worst_oracle,
            "unresolved_transitions":sum(x["status"].startswith("unresolved") for x in rows),
            "sensor_equations_joined":False,"initial_joint_state_is_simulated_truth_not_measured":True,
            "physical_joint_state_bounds_available":False,"physical_model_discrepancy_bounded":False,
            "E36_full_body_classification":"unresolved_no_E36_joint_contact_actuator_history",
            "physical_exclusion_proved":False,"full_nonlinear_trajectory_feasibility_proved":False,
            "control_admission":False,"physical_operations":False}


def load(raw):
    return [json.loads(line,object_pairs_hook=unique) for line in raw.decode().splitlines()]


def self_test(capture=None):
    # Nonzero screw motion catches LOCAL/world and SE(3) translation mistakes.
    q=[.2,.4,-.1,0,0,math.sin(.3),math.cos(.3)]+[.1]*18
    v=[.2,-.1,.3,.4,.2,-.3]+[.15]*18
    need(pose_error(integrate(integrate(q,v,.002),v,.003),integrate(q,v,.005))<1e-14,"SE3 exponential composition")
    # Quaternion sign is a representation, not a different physical pose.
    sign=q[:];sign[3:7]=[-x for x in q[3:7]]
    need(pose_error(q,sign)==0,"quaternion sign invariance")
    tests=[];rejections=0
    if capture:
        for scenario,steps in (("freefall",20),("stand",40),("joint-motion",40)):
            raw=subprocess.check_output([str(capture.resolve()),"--development-only","--scenario",scenario,"--steps",str(steps),"--dt-us","2000"])
            records=load(raw);result=audit(records)
            need(result["unresolved_transitions"]==0,"positive control has unrecorded substeps")
            if scenario=="freefall":
                for row in records[1:-1]:
                    need(not row["detected_contacts"] and row["reported_contact_constraints"]==0,"airborne control contacted ground")
                    need(distance(row["v_next"],[v+.002*a for v,a in zip(row["v"],row["applied_acceleration"])])<1e-10,"freefall momentum mismatch")
            tests.append({k:result[k] for k in ("scenario","steps","worst_pose_residual","worst_affine_acceleration_residual","unresolved_transitions")})
        for mutation in range(21):
            bad=copy.deepcopy(records)
            if mutation==0: bad.pop()
            elif mutation==1: bad[1]["index"]=1
            elif mutation==2: bad[2]["v"][6]+=.1
            elif mutation==3: bad[1]["q"][6]=float("nan")
            elif mutation==4: bad[0]["initial_state_contract"]["physical_encoder_measurement"]=True
            elif mutation==5: bad[0]["frame"]="native_Z_up"
            elif mutation==6: bad[1]["inverse_mass"][0].pop()
            elif mutation==7: bad[1]["torques_nm"][0]=.1
            elif mutation==8: bad[-1]["rejected"]+=1
            elif mutation==9: bad[1]["accepted"]=False
            elif mutation==10: bad[0]["control_admission"]=True
            elif mutation==11: bad[1]["q_next"][0]+=.001;bad[2]["q"][0]+=.001
            elif mutation==12: bad[1]["torques_nm"][6]=10
            elif mutation==13: bad[1]["reported_actuator_work_j"]+=.01
            elif mutation==14: bad[1]["reported_energy_delta_j"]+=.01
            elif mutation==15: bad[1]["post_link_angular_speed_radps"][5]=10.1
            elif mutation==16:
                row=next(r for r in bad[1:-1] if r["detected_contacts"])
                row["detected_contacts"].append(copy.deepcopy(row["detected_contacts"][0]))
            elif mutation==17: bad[1]["kinetic_oracle_residual_j"]=.01
            elif mutation==18: bad[1]["last_balance_present"]=False
            elif mutation==19:
                bad[1]["inverse_mass"][0][1]=bad[1]["inverse_mass"][1][0]=1e9
            else: bad[-1]["rejected"]=False
            try: audit(bad)
            except (KeyError,ValueError): rejections+=1
            else: raise ValueError("invalid articulated window accepted")
        retry=copy.deepcopy(records);retry[1]["status"]=1;retry[1]["retries"]=1
        for row in retry[2:-1]:row["retries"]=1
        retry[-1]["healthy"]-=1;retry[-1]["recovered"]+=1
        need(audit(retry)["unresolved_transitions"]==1,"cumulative retry history poisoned later healthy steps, or retry was lost")
        unsupported=copy.deepcopy(records);unsupported[1]["unrepresented_nonadjacent_manifolds"]=1
        need(audit(unsupported)["unresolved_transitions"]==1,"unsupported contact silently omitted")
    return {"kind":"W2_window_self_test_not_qualification","positive_controls":tests,"malformed_window_rejections":rejections,
            "retry_preserved_as_unresolved":bool(capture),"SE3_nonzero_screw_test_passed":True,"control_admission":False,"physical_operations":False}


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--window",type=Path);parser.add_argument("--window-sha256")
    parser.add_argument("--model-source-sha256");parser.add_argument("--solve-impulses",action="store_true")
    parser.add_argument("--self-test",action="store_true");parser.add_argument("--capture",type=Path)
    args=parser.parse_args()
    if args.self_test: result=self_test(args.capture)
    else:
        need(args.window is not None,"explicit window required")
        data=args.window.read_bytes();digest=hashlib.sha256(data).hexdigest()
        need(digest==args.window_sha256,"window checksum mismatch")
        records=load(data);need(records[0]["model_source_sha256"]==args.model_source_sha256,"model source identity mismatch")
        own=Path(__file__).read_bytes();helper=Path(__file__).with_name("audit_native_robot_feasibility.py");helper_data=helper.read_bytes()
        result=audit(records,args.solve_impulses)
        need(data==args.window.read_bytes() and own==Path(__file__).read_bytes() and helper_data==helper.read_bytes(),"input/source changed during audit")
        result.update(window_sha256=digest,model_source_sha256=args.model_source_sha256,
                      auditor_sha256=hashlib.sha256(own).hexdigest(),schema_helper_sha256=hashlib.sha256(helper_data).hexdigest())
    print(json.dumps(result,allow_nan=False))
