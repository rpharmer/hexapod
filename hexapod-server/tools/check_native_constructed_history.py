#!/usr/bin/env python3
"""Independent interval/analytic audit of a constructed retained history.

Does not import the numerical constructor or read reference trajectory data.
Exact Hermite coefficients, Bernstein all-time ranges and interval Gauss
remainders validate the defined curve, not a finite sampled approximation.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
import time

import audit_native_source_closure as curve
from support import native_source_quadrature as quad

m,p = curve.m,curve.p


def powers(knots):
    result = []
    for a,b in zip(knots,knots[1:]):
        dt = F(b["time_us"]-a["time_us"],1000000)
        pos = [a[k] for k in ("position","velocity","acceleration")]+[b[k] for k in ("position","velocity","acceleration")]
        ori = [a[k] for k in ("raw_quaternion","raw_quaternion_dot","raw_quaternion_ddot")]+[b[k] for k in ("raw_quaternion","raw_quaternion_dot","raw_quaternion_ddot")]
        pc,qc = curve.exact_power(pos,dt),curve.exact_power(ori,dt)
        for poly,ends in ((pc,pos),(qc,ori)):
            for side in (0,1):
                for order in range(3):
                    p.require(curve.endpoint_value(poly,dt,order,side) == list(map(F,ends[3*side+order])),"C2 endpoint identity")
        result.append((a["time_us"],b["time_us"],pc,qc,dt))
    return result


def at(power,u,dt):
    out = []
    for order in range(6):
        row = []
        for axis in range(len(power[0])):
            value = m.I()
            for k in range(5,order-1,-1):value = value*u+power[k][axis]*F(math.factorial(k),math.factorial(k-order))/dt**order
            row.append(value)
        out.append(row)
    return out


def jets(position,orientation,geometry):
    """Independent interval AD: keep derivatives of BOTH rotations/products."""
    J = quad.J
    raw = [J([orientation[k][a]/math.factorial(k) for k in range(6)]+[0]) for a in range(4)]
    norm = sum((x.square() for x in raw),J([0]*7)).sqrt()
    p.require(norm.c[0].lo > F(1,2),"normalization not proved")
    full = [v/norm for v in raw]
    q = [x.truncate(5) for x in full];q1 = [x.derivative() for x in full]
    w5 = [2*x for x in m.product(m.conjugate(q),q1)[1:]]
    w = [x.truncate(4) for x in w5];alpha = [x.derivative() for x in w5]
    rotation = m.matrix([x.truncate(4) for x in full])
    accel = [J([position[k+2][a]/math.factorial(k) if k+2 < 6 else 0 for k in range(5)]) for a in range(3)]
    accel[2] = accel[2]+geometry["gravity_mps2"]
    ri = [J([v,0,0,0,0]) for v in geometry["imu_origin_body_m"]]
    force = [x+y+z for x,y,z in zip(quad.rotate(rotation,accel,True),m.cross(alpha,ri),m.cross(w,m.cross(w,ri)))]
    pos = [J([position[k][a]/math.factorial(k) for k in range(5)]) for a in range(3)]
    rs = [J([v,0,0,0,0]) for v in geometry["sonar_origin_body_m"]]
    down = rotation[2][2];sonar = (pos[2]+quad.rotate(rotation,rs)[2])/down+geometry["range_bias_m"]
    image = quad.image_jets(position,orientation,geometry)
    return {"force":force,"omega":w,"alpha":alpha,"quaternion":[x.c[0] for x in full],
            "range":sonar,"image":image,"norm_lower":norm.c[0].lo,"down":down.c[0]}


def integrals(pc,qc,dt,geometry,depth):
    flow,force = [m.I(),m.I()],[m.I(),m.I(),m.I()]
    peaks = {k:F(0) for k in ("angular_speed","angular_acceleration","force_norm","force_rate","range_rate","body_acceleration")}
    node = m.I(1)/m.root(m.I(12));width = dt/(2**depth)
    for k,(pos,ori) in enumerate(zip(m.panel_ranges(pc,dt,depth,5),m.panel_ranges(qc,dt,depth,5))):
        state = jets(pos,ori,geometry)
        p.require(state["down"].lo > F(1,10),"downward ray not proved")
        peaks["angular_speed"] = max(peaks["angular_speed"],m.norm_bound([v.c[0] for v in state["omega"]]))
        peaks["angular_acceleration"] = max(peaks["angular_acceleration"],m.norm_bound([v.c[0] for v in state["alpha"]]))
        peaks["force_norm"] = max(peaks["force_norm"],m.norm_bound([v.c[0] for v in state["force"]]))
        peaks["force_rate"] = max(peaks["force_rate"],m.norm_bound([v.c[1] for v in state["force"]]))
        peaks["range_rate"] = max(peaks["range_rate"],state["range"].c[1].abs_max())
        peaks["body_acceleration"] = max(peaks["body_acceleration"],*(v.abs_max() for v in pos[2][:2]))
        mid = F(2*k+1,2**(depth+1));delta = node/(2**depth)
        values = [jets(at(pc,m.I(mid)+sign*delta,dt),at(qc,m.I(mid)+sign*delta,dt),geometry) for sign in (-1,1)]
        for key,out in (("image",flow),("force",force)):
            for axis in range(len(out)):
                estimate = (values[0][key][axis].c[0]+values[1][key][axis].c[0])*width/2
                remainder = state[key][axis].c[4].abs_max()*24*width**5/4320
                out[axis] = out[axis]+estimate+m.I(-remainder,remainder)
    return flow,force,peaks


def interval_list(values):return [[float(v.lo),float(v.hi)] for v in values]


def check(candidate,depth):
    paths = {k:Path(v) for k,v in candidate["input_paths"].items()}
    packets = [json.loads(row) for row in paths["packets"].read_text().splitlines()]
    graph = [json.loads(row) for row in paths["graph"].read_text().splitlines()]
    frames = [r for r in graph[1:-1] if r["sequence"] in candidate["selected_flow_sequences"]]
    p.require(len(frames) == 8 and candidate["selected_flow_sequences"] == [r["sequence"] for r in frames],"eight original factors missing/reordered")
    p.require(candidate["query_us"] == frames[-1]["evaluated_us"] and candidate["end_us"] == frames[-1]["latest_end_us"],"query shifted")
    policy_data = paths["policy"].read_bytes()
    p.require(hashlib.sha256(policy_data).hexdigest() == "1e26b81fff9e589b6dc8823717db226e133eb80b5296992e321cb81a1bfe13bb","error policy changed")
    policy = json.loads(policy_data);geometry = packets[0]["geometry"]
    p.require(candidate["geometry"] == geometry,"construction changed nominal geometry")
    indexed = {(r["role"],r["sequence"]):r for r in packets[1:]}
    p.require(len(indexed) == len(packets)-1,"duplicate packet ID")
    supports = {};roles = {1:"flow",2:"sonar",3:"imu_raw",4:"imu_quaternion"}
    for frame in frames:
        for support in frame["support"]:
            row = indexed[roles[support["role"]],support["sequence"]]
            p.require(row["earliest_end_us"] == row["latest_end_us"] == support["earliest_end_us"] == support["latest_end_us"] and
                      row["arrival_us"] <= frame["evaluated_us"],"late/retimed support")
            supports[row["role"],row["sequence"]] = row
    knots = candidate["knots"]
    p.require(knots[0]["time_us"] == min(frames[0]["nodes"][0]["time_us"],min(r["acquired_us"] for r in supports.values())) and
              knots[-1]["time_us"] == candidate["query_us"] and all(a["time_us"] < b["time_us"] for a,b in zip(knots,knots[1:])),"incomplete continuous domain")
    segments = powers(knots);by_time = {k["time_us"]:i for i,k in enumerate(knots)}
    failures = [];point_results = []
    radius = F(policy["attitude_base_error_rad"])*F(candidate["attitude_error_factor"])
    p.require(F(candidate["attitude_error_factor"]) in (F(1),F(1,4)),"unsupported accuracy context")
    for (role,seq),row in supports.items():
        if role == "flow":continue
        t = row["acquired_us"];p.require(t in by_time,"original acquisition missing; no nearest-knot replacement")
        k = min(by_time[t],len(segments)-1);a,b,pc,qc,dt = segments[k];u = F(t-a,b-a)
        state = jets(at(pc,m.I(u),dt),at(qc,m.I(u),dt),geometry)
        if role == "imu_raw":
            for name,part,error in (("force",row["values"][:3],policy["force_base_error_mps2"]),("omega",row["values"][3:],policy["gyro_base_error_radps"])):
                bound = m.norm_bound([v.c[0]-measured for v,measured in zip(state[name],part)])
                if bound > F(error):failures.append({"kind":"point_"+name,"sequence":seq,"residual_upper":float(bound),"allowance":error})
        elif role == "imu_quaternion":
            obs = list(map(F,row["values"][:4]));norm = m.root(m.I(sum(v*v for v in obs)))
            obs = [m.I(v)/norm for v in obs]
            chord = min(m.norm_bound([q-sign*r for q,r in zip(state["quaternion"],obs)]) for sign in (-1,1))
            if chord > radius/2-radius**3/192:failures.append({"kind":"point_attitude","sequence":seq,"quaternion_chord_upper":float(chord)})
        elif role == "sonar":
            error = (state["range"].c[0]-row["values"][0]).abs_max()
            if error > F(policy["range_base_error_m"]):failures.append({"kind":"point_range","sequence":seq,"residual_upper":float(error),"allowance":policy["range_base_error_m"]})
        point_results.append({"role":role,"sequence":seq,"acquired_us":t})
    parent = json.loads(paths["parent"].read_text());model = parent["projection"]["lift_model"]
    # Contract cap scalars only; no reference knots, poses or velocities.
    frozen = json.loads(paths["bundle"].read_text())
    proof_path = next(Path(name) for name,digest in frozen["source_and_input_sha256"].items() if digest == graph[0]["motion_proof_sha256"])
    proof = json.loads(proof_path.read_text())["continuous_reference_bounds"]
    limits = {"angular_speed":model["attitude_rate_radps"],"angular_acceleration":max(f["angular_acceleration_bound_radps2"] for f in frames),
              "force_norm":parent["force_norm_bound_mps2"],"force_rate":proof["force_rate_mps3"],"range_rate":proof["range_rate_mps"],
              "body_acceleration":max(abs(v) for f in frames for e in f["edges"] for box in e["body_a"] for v in box)}
    sums = {f["sequence"]:[m.I(),m.I()] for f in frames};force_sums = {};peaks = {key:F(0) for key in limits}
    for a,b,pc,qc,dt in segments:
        flow,force,current = integrals(pc,qc,dt,geometry,depth)
        force_sums[a] = force
        for key,value in current.items():peaks[key] = max(peaks[key],value)
        for f in frames:
            if f["nodes"][0]["time_us"] <= a and b <= f["latest_end_us"]:sums[f["sequence"]] = [v+w for v,w in zip(sums[f["sequence"]],flow)]
    for key,bound in peaks.items():
        if bound > F(limits[key]):failures.append({"kind":"all_time_"+key,"upper":float(bound),"cap":limits[key]})
    for f in frames:
        observed = indexed["flow",f["sequence"]];expected = [F(v)*F(geometry["raw_to_angular_integral"]) for v in observed["values"][:2]]
        for axis,(value,measurement) in enumerate(zip(sums[f["sequence"]],expected)):
            if (value-measurement).abs_max() > F(policy["flow_integral_error_rad"][axis]):
                failures.append({"kind":"flow_integral","sequence":f["sequence"],"axis":axis,"residual_upper":float((value-measurement).abs_max()),"allowance":policy["flow_integral_error_rad"][axis]})
    force_report = json.loads(paths["force_report"].read_text());force_checks = 0;worst_force = F(0)
    for row in force_report["segments"]:
        if candidate["flow_start_us"] <= row["start_us"] < candidate["end_us"]:
            p.require(row["start_us"] in force_sums,"missing hypothetical force cell")
            bound = m.norm_bound([value-F(measured) for value,measured in zip(force_sums[row["start_us"]],row["sensor_axis_integral_mps"])])
            worst_force = max(worst_force,bound);force_checks += 1
            if bound > F(1,10000000):failures.append({"kind":"hypothetical_force_integral","start_us":row["start_us"],"residual_upper":float(bound),"allowance":1e-7})
    p.require(force_checks == 32,"missing retained force observations")
    a,b,pc,qc,dt = segments[-1];velocity = at(pc,m.I(1),dt)[1]
    return {"all_selected_constraints_validated":not failures,"failures":failures,
        "original_point_checks":point_results,"flow_exposures_checked":8,"hypothetical_force_cells_checked":force_checks,
        "maximum_force_integral_residual_upper_mps":float(worst_force),"all_time_peaks":{k:float(v) for k,v in peaks.items()},
        "all_time_limits":limits,"query_velocity_interval_mps":interval_list(velocity),"exact_C2_endpoint_identities_checked":True,
        "quadrature":"interval two-node Gauss with fourth-derivative remainder on every panel",
        "panels_per_segment":2**depth,"earlier_epoch_extension_proved":False,"physical_robot_feasibility":"unresolved"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate",required=True,type=Path);parser.add_argument("--candidate-sha256",required=True)
    parser.add_argument("--panel-depth",type=int,default=4)
    args = parser.parse_args();p.require(1 <= args.panel_depth <= 5,"bounded validation depth")
    data = args.candidate.read_bytes();p.require(hashlib.sha256(data).hexdigest() == args.candidate_sha256,"candidate checksum")
    candidate = json.loads(data)
    p.require(candidate["kind"] == "sensor_constructed_retained_history_not_validated_or_qualified" and
              candidate["truth_trajectory_read"] is False and candidate["control_admission"] is False and
              candidate["candidate_family_replaces_all_explanations"] is False,"wrong construction scope")
    guards = dict(candidate["source_and_input_sha256"])
    guards[str(args.candidate.resolve())] = args.candidate_sha256
    for module in (curve,quad,m,p):guards[str(Path(module.__file__).resolve())] = hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest()
    guards[str(Path(__file__).resolve())] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    def verify():
        for name,digest in guards.items():p.require(hashlib.sha256(Path(name).read_bytes()).hexdigest() == digest,"source/input changed")
    verify();start = time.perf_counter();result = check(candidate,args.panel_depth);verify()
    return {"schema_version":1,"kind":"independent_retained_history_interval_validation_not_qualification",
        "sequence":candidate["sequence"],"attitude_error_factor":candidate["attitude_error_factor"],**result,
        "source_and_input_sha256":guards,"elapsed_s":time.perf_counter()-start,"sampled_peaks_used_as_proof":False,
        "truth_trajectory_read":False,"whole_model_uniqueness_proved":False,"control_admission":False,"physical_operations":False}


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))
