#!/usr/bin/env python3
"""Export a frozen relaxation's numerical proposal; NEVER a trajectory proof.

Uses the checksum-bound stored numeric model (whose exact row digest must
match). It does not rebuild the sensor model or promote a new bound. Physical
norm and point-product checks diagnose a proposal, not all feasible optima.
"""
import argparse
from fractions import Fraction as F
import json
import math
from pathlib import Path
from types import SimpleNamespace

from support import native_shared_moment_conic as conic

l = conic.l


def norm_check(values,radius):
    values,radius = list(map(F,values)),F(radius)
    l.require(len(values) == 3 and radius > 0,"calibration norm domain")
    squared = sum((v*v for v in values),F(0));limit = radius*radius
    return {"values":list(map(float,values)),"necessary_radius":float(radius),
        "squared_norm_exact":[str(squared.numerator),str(squared.denominator)],
        "radius_squared_exact":[str(limit.numerator),str(limit.denominator)],
        "outside_necessary_ball_at_this_numeric_point":squared > limit,
        "norm_to_radius_ratio_diagnostic":math.sqrt(float(squared/limit))}


def expression_value(expression,point):
    return sum((F(coefficient)*F(point[index]) for index,coefficient in expression),F(0))


def stored_program(artifact):
    rows = []
    for row in artifact["rows"]:
        l.require(row[-1][0] == "box","missing stored row bound")
        entries = {int(k):F(v) for k,v in row[:-1]}
        l.require(len(entries) == len(row)-1,"duplicate stored row variable")
        rows.append((entries,tuple(row[-1][1])))
    l.require(conic.base.row_digest(rows) == artifact["rows_sha256"],"stored numeric model differs from frozen exact row digest")
    blocks = [{"variables":b["variables"],"products":{(i,j):k for i,j,k in b["products"]}} for b in artifact["blocks"]]
    return SimpleNamespace(bounds=[tuple(x) for x in artifact["bounds"]],rows=rows),blocks


def main():
    import hashlib
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report",required=True,type=Path);parser.add_argument("--report-sha256",required=True)
    parser.add_argument("--output",required=True,type=Path);parser.add_argument("--axis",choices=("x","y"),default="y")
    parser.add_argument("--sense",choices=("min","max"),default="max")
    args = parser.parse_args();sha = lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
    l.require(not args.output.exists(),"refuse to overwrite proposal evidence")
    l.require(sha(args.report) == args.report_sha256,"proposal source report checksum")
    report = json.loads(args.report.read_text());path = Path(report["artifact"]["path"])
    l.require(report["status"] == "certified_shared_closure_outer_bound" and
              report["new_constraints"].get("signed_gyro_rotation_transport") is True and
              report["control_admission"] is False,"expected frozen signed-rotation report")
    l.require(sha(path) == report["artifact"]["sha256"],"proposal source artifact checksum")
    artifact = json.loads(path.read_text())
    l.require(artifact["source_and_input_sha256"] == report["source_and_input_sha256"],"crossed proposal source context")
    guard = dict(report["source_and_input_sha256"])
    guard.update({str(args.report.resolve()):args.report_sha256,str(path.resolve()):sha(path),str(Path(__file__).resolve()):sha(__file__)})
    for name,digest in guard.items():l.require(sha(name) == digest,"proposal source/input changed")
    prior = Path(artifact["prior_report"])
    l.require(sha(prior) == artifact["prior_sha256"],"crossed whole-window source")
    policy_path = Path(json.loads(prior.read_text())["input_paths"]["policy"])
    l.require(str(policy_path.resolve()) in guard and sha(policy_path) == guard[str(policy_path.resolve())],"unbound proposal policy")
    policy = json.loads(policy_path.read_text());p,blocks = stored_program(artifact)
    variable = artifact["bindings"]["current_variables"][0 if args.axis == "x" else 1]
    _,info,point,_ = conic.Oracle(p,blocks).solve({variable:1},1 if args.sense == "min" else -1)
    calibration = []
    for key in ("imu_mount","camera_mount","sonar_mount","camera_origin","sonar_origin"):
        ids = report["new_constraints"]["shared_calibration_variables"][key]
        radius = l.radius(policy["mount_angle_error_rad"]) if key.endswith("mount") else F(policy["origin_error_m"])
        calibration.append(dict(norm_check([point[k] for k in ids],radius),name=key,variable_ids=ids,
                                parameterization="Cayley_rotation_error" if key.endswith("mount") else "body_origin_error_m"))
    maximum_product_error = F(0)
    for block in blocks:
        for (i,j),k in block["products"].items():
            error = abs(F(point[k])-F(point[block["variables"][i]])*F(point[block["variables"][j]]))
            maximum_product_error = max(maximum_product_error,error)
    worst_row = max((max(lo-math.fsum(float(v)*point[k] for k,v in entries.items()),
                         math.fsum(float(v)*point[k] for k,v in entries.items())-hi,0.) for entries,(lo,hi) in p.rows),default=0.)
    nodes = [{"time_us":n["time_us"],**{name:[float(expression_value(e,point)) for e in n[name]]
                    for name in ("body","IMU","gyro")}} for n in artifact["bindings"]["nodes"]]
    for name,digest in guard.items():l.require(sha(name) == digest,"proposal source/input changed during solve")
    result = {"schema_version":1,"kind":"frozen_relaxation_numerical_assignment_not_physical_witness",
        "report":str(args.report.resolve()),"report_sha256":args.report_sha256,"artifact_sha256":sha(path),
        "source_trace_sha256":report["source_trace_sha256"],"query_us_unchanged":report["query_us_unchanged"],
        "attitude_error_factor":report["attitude_error_factor"],"axis":args.axis,"sense":args.sense,
        "objective_variable":variable,"current_velocity_mps":[point[k] for k in artifact["bindings"]["current_variables"]],
        "numeric_solver":info,"maximum_numeric_linear_row_violation":worst_row,
        "shared_calibration_norm_audit":calibration,"maximum_finite_point_product_mismatch_diagnostic":float(maximum_product_error),
        "values":point,"named_state_nodes":nodes,"original_bindings":artifact["bindings"],
        "source_and_input_sha256":guard,"numeric_model_row_digest_matches_frozen_artifact":True,
        "full_sensor_graph_rebuilt":False,"new_bound_promoted":False,"truth_motion_read":False,
        "norm_violation_is_about_this_point_not_every_optimum":True,
        "nonlinear_or_continuous_feasibility_proved":False,"control_admission":False,"physical_operations":False}
    data = json.dumps(result,allow_nan=False,separators=(",",":")).encode()
    with args.output.open("xb") as stream:stream.write(data)
    print(json.dumps({"output":str(args.output.resolve()),"sha256":sha(args.output),
        "calibration_balls_violated":[c["name"] for c in calibration if c["outside_necessary_ball_at_this_numeric_point"]],
        "current_velocity_mps":result["current_velocity_mps"],"new_bound_promoted":False,"control_admission":False}))


if __name__ == "__main__":main()
