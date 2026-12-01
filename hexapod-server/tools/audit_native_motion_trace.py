#!/usr/bin/env python3
"""Scorer-only diagnosis of native feedback motion; no estimator input or admission."""
import argparse
import json
import math
import statistics


def world_foot(row, leg):
    """Scorer FK point, not a manifold contact or a ground-truth force."""
    x, y, z = row["feet"][leg]["measured"]
    roll, pitch, yaw = row["rpy"]
    y, z = math.cos(roll)*y-math.sin(roll)*z, math.sin(roll)*y+math.cos(roll)*z
    x, z = math.cos(pitch)*x+math.sin(pitch)*z, -math.sin(pitch)*x+math.cos(pitch)*z
    x, y = math.cos(yaw)*x-math.sin(yaw)*y, math.sin(yaw)*x+math.cos(yaw)*y
    return [p+d for p, d in zip(row["position"], (x, y, z))]


def body_velocity(row):
    roll,pitch,yaw=row["rpy"]
    x,y,z=row["world_velocity"]
    x,y=math.cos(yaw)*x+math.sin(yaw)*y,-math.sin(yaw)*x+math.cos(yaw)*y
    x,z=math.cos(pitch)*x-math.sin(pitch)*z,math.sin(pitch)*x+math.cos(pitch)*z
    y,z=math.cos(roll)*y+math.sin(roll)*z,-math.sin(roll)*y+math.cos(roll)*z
    return x,y,z


def audit(path):
    with open(path, encoding="utf-8") as source:
        rows = [json.loads(line) for line in source]
    if not rows or any(b["time_us"] <= a["time_us"] for a, b in zip(rows, rows[1:])):
        raise ValueError("empty or nonchronological motion trace")
    if any(row.get("applied_command_index") is not None and row["applied_command_index"]+2!=row["index"] for row in rows):
        raise ValueError("applied command does not match read-before-write two-frame pipeline")
    windows = []
    for start in range(400, 2401, 400):
        window = [row for row in rows if start <= row["index"] < start + 400]
        if not window:
            continue
        mean = lambda f: statistics.mean(f(row) for row in window)
        feet = [foot for row in window for foot in row["feet"]]
        windows.append({
            "first_index": start, "frames": len(window),
            "peak_planar_speed_mps": max(math.hypot(*r["world_velocity"][:2]) for r in window),
            "mean_roll_rad": mean(lambda r: r["rpy"][0]),
            "mean_governed_yaw_radps": mean(lambda r: r["governed_yaw"]),
            "mean_governed_speed_mps": mean(lambda r: r["governed_speed"]),
            "mean_contacts": mean(lambda r: sum(f["contact"] for f in r["feet"])),
            "peak_tracking_m": max(f["tracking"] for f in feet),
            "peak_projection_m": max(f["distortion"] for f in feet),
            "mean_height_feedback_error_m": mean(lambda r: r["estimate_height"] - r["position"][2]),
            "swing_contact_fraction": sum(f["contact"] and not f["planned_stance"] for f in feet)
                / max(1, sum(not f["planned_stance"] for f in feet)),
        })
    moving = [row for row in rows if row["index"] >= 400]
    segments=[]
    for row in moving:
        request=row["request"]
        if not segments or segments[-1]["request"]!=request:
            segments.append({"request":request,"first_index":row["index"],"frames":0,
                             "commanded_m":0.0,"collected_m":0.0})
        segment=segments[-1];segment["frames"]+=1
        speed=math.hypot(*request[:2])
        if speed:
            velocity=body_velocity(row)
            segment["commanded_m"]+=.005*speed
            segment["collected_m"]+=.005*sum(v*c for v,c in zip(velocity,request[:2]))/speed
    for segment in segments:
        segment["collection_ratio"]=segment["collected_m"]/segment["commanded_m"] if segment["commanded_m"] else None
        group=[r for r in moving if segment["first_index"]<=r["index"]<segment["first_index"]+segment["frames"]]
        # Diagnostic only: a budget hit is not itself a contact-slip claim.
        # Keep each complete requested segment visible instead of pooling a
        # clipped tripod with the other three freely moving legs.
        segment["stance_near_budget_fraction_by_leg"]=[]
        for leg in range(6):
            planted=[r["feet"][leg] for r in group if r["feet"][leg]["planned_stance"]]
            segment["stance_near_budget_fraction_by_leg"].append(
                sum(f["stroke"]>0 and f["used"]>=.99*f["stroke"] for f in planted)/len(planted) if planted else None)
        yaw=sum(math.remainder(b["rpy"][2]-a["rpy"][2],2*math.pi) for a,b in zip(group,group[1:]))
        requested_yaw=segment["request"][2]*.005*segment["frames"]
        segment["yaw_progress_rad"]=yaw
        segment["yaw_collection_ratio"]=yaw/requested_yaw if requested_yaw else None
        if all("reasons" in r for r in group):
            names=("low_speed_regime","low_support_margin","high_tilt","high_body_rate",
                   "low_fusion_trust","high_contact_mismatch","high_command_accel","recovery_hold")
            segment["governor_reason_fractions"]={name:statistics.mean(bool(r["reasons"]&(1<<bit)) for r in group)
                                                  for bit,name in enumerate(names)}
            segment["governor_unknown_reason_bits"]=sorted({r["reasons"]&~255 for r in group if r["reasons"]&~255})
            segment["mean_governed_yaw_radps"]=statistics.mean(r["governed_yaw"] for r in group)
            segment["mean_governed_speed_mps"]=statistics.mean(r["governed_speed"] for r in group)
        if all("native_pi_integral" in r for r in group):
            segment["native_pi_integral_mean"]=[statistics.mean(r["native_pi_integral"][a] for r in group) for a in range(3)]
            segment["native_pi_integral_last"]=group[-1]["native_pi_integral"]
            segment["native_pi_saturation_fraction"]=statistics.mean(r["native_pi_saturated"] for r in group)
        if all("native_slow_timing_active" in r for r in group):
            segment["native_slow_timing_active_fraction"]=statistics.mean(r["native_slow_timing_active"] for r in group)
            segment["native_slow_timing_yaw_mean_radps"]=statistics.mean(r["native_slow_timing_yaw_radps"] for r in group)
        if all("estimated_angular_rate_radps" in r for r in group):
            segment["mean_raw_body_yaw_radps"]=statistics.mean(r["raw_angular_rate_radps"][2] for r in group)
            segment["mean_estimated_body_yaw_radps"]=statistics.mean(r["estimated_angular_rate_radps"][2] for r in group)
            segment["mean_shaped_yaw_radps"]=statistics.mean(r["shaped_angular_radps"][2] for r in group)
            segment["mean_stance_duration_s"]=statistics.mean(r["stance_duration_s"] for r in group)
            segment["unconstrained_yaw_integral_delta"]=sum(.005*(r["shaped_angular_radps"][2]-r["estimated_angular_rate_radps"][2])/r["stance_duration_s"] for r in group)
        # Body-axis z rate is not Euler heading rate under tilt. Account for
        # this input/output channel explicitly; do not relabel it as the yaw
        # displacement gate above or score a favourable tail window instead.
        if segment["request"][2]:
            matched=[r for r in group if r.get("shaped_command_available") and
                     r.get("applied_shaped_angular_radps") is not None and
                     r.get("raw_angular_rate_radps") is not None]
            if matched:
                sign=math.copysign(1,segment["request"][2])
                requested=.005*len(matched)*abs(segment["request"][2])
                shaped=sum(.005*sign*r["shaped_angular_radps"][2] for r in matched)
                applied=sum(.005*sign*r["applied_shaped_angular_radps"][2] for r in matched)
                measured=sum(.005*sign*r["raw_angular_rate_radps"][2] for r in matched)
                segment["body_rate_loss_budget_rad"]={"frames":len(matched),"requested":requested,"shaped":shaped,
                    "applied_shaped":applied,"measured":measured,"command_shaping":requested-shaped,
                    "two_frame_pipeline":shaped-applied,"plant_tracking":applied-measured,
                    "plant_tracking_is_isolated":False,
                    "total":requested-measured}
        speed=math.hypot(*segment["request"][:2])
        if speed:
            first=segment["first_index"];end=first+segment["frames"]
            for label,lo,hi in (("first_120ms",first,first+24),("after_500ms",first+100,end),("last_1s",max(first,end-200),end)):
                subset=[r for r in moving if lo<=r["index"]<hi and r["request"]==segment["request"]]
                segment[label+"_collection_ratio"]=(statistics.mean(sum(v*c for v,c in zip(body_velocity(r),segment["request"][:2]))/speed for r in subset)/speed) if subset else None
            matched=[r for r in moving if first<=r["index"]<end and r["request"]==segment["request"]
                     and r.get("shaped_command_available") and r.get("applied_shaped_linear_mps") is not None]
            if matched:
                projection=lambda vector:sum(v*c for v,c in zip(vector,segment["request"][:2]))/speed
                requested=.005*len(matched)*speed
                shaped=sum(.005*projection(r["shaped_linear_mps"]) for r in matched)
                applied=sum(.005*projection(r["applied_shaped_linear_mps"]) for r in matched)
                measured=sum(.005*projection(body_velocity(r)) for r in matched)
                segment["aligned_loss_budget_m"]={"frames":len(matched),"requested":requested,"shaped":shaped,
                    "applied_shaped":applied,"measured":measured,"command_shaping":requested-shaped,
                    "two_frame_pipeline":shaped-applied,"plant_tracking":applied-measured,
                    "plant_tracking_is_isolated":False,
                    "total":requested-measured}
        # All signed channels use one request projection and one matched sample
        # set. These are planner inputs, not physical applied body velocities.
        # Keep negative feedback terms: dropping them breaks loss conservation.
        channel="angular_radps" if segment["request"][2] else "linear_mps"
        matched=[r for r in group if r.get("native_pi_active") and
                 r.get("applied_native_pi_output_"+channel) is not None and
                 r.get("native_pi_desired_"+channel) is not None]
        if matched and (speed or segment["request"][2]):
            project=(lambda v:math.copysign(1,segment["request"][2])*v[2]) if channel=="angular_radps" else (
                lambda v:sum(x*y for x,y in zip(v,segment["request"][:2]))/speed)
            total=lambda key:sum(.005*project(r[key]) for r in matched)
            requested=.005*len(matched)*(abs(segment["request"][2]) if channel=="angular_radps" else speed)
            shaped=total("shaped_"+channel)
            desired=total("native_pi_desired_"+channel)
            output=total("native_pi_output_"+channel)
            applied=total("applied_native_pi_output_"+channel)
            measured=sum(.005*project(r["raw_angular_rate_radps"] if channel=="angular_radps" else body_velocity(r)) for r in matched)
            budget=dict(frames=len(matched),requested=requested,shaped=shaped,pi_desired=desired,pi_output=output,
                        applied_pi_output=applied,measured=measured,command_shaping=requested-shaped,
                        pi_correction=shaped-desired,pi_limiting=desired-output,
                        two_frame_pipeline=output-applied,planner_and_plant_response=applied-measured,total=requested-measured,
                        response_scope="foot planning, IK, emitted servo limits and plant; not isolated contact dynamics")
            segment["native_pi_loss_budget_"+("rad" if channel=="angular_radps" else "m")]=budget
            segment["mean_native_pi_output_linear_mps"]=[statistics.mean(r["native_pi_output_linear_mps"][i] for r in matched) for i in range(3)]
    legs = []
    for leg in range(6):
        stance = [r["feet"][leg] for r in moving if r["feet"][leg]["planned_stance"]]
        if not stance:
            continue
        spells, spell = [], []
        for row in moving:
            if row["feet"][leg]["planned_stance"]:
                spell.append(row)
            elif spell:
                if len(spell) > 2:
                    a, b = spell[0], spell[-1]
                    dt = (b["time_us"]-a["time_us"])*1e-6
                    spells.append({"duration_s": dt,
                        "commanded_dx_m": b["feet"][leg]["commanded"][0]-a["feet"][leg]["commanded"][0],
                        "planned_dx_m": b["feet"][leg]["planned"][0]-a["feet"][leg]["planned"][0],
                        "measured_dx_m": b["feet"][leg]["measured"][0]-a["feet"][leg]["measured"][0],
                        "body_world_dx_m": b["position"][0]-a["position"][0]})
                spell = []
        contact_speeds = []
        for a, b in zip(moving, moving[1:]):
            if all(r["feet"][leg]["planned_stance"] and r["feet"][leg]["contact"] for r in (a,b)):
                dt = (b["time_us"]-a["time_us"])*1e-6
                contact_speeds.append(math.dist(world_foot(a, leg)[:2], world_foot(b, leg)[:2])/dt)
        used = [f["used"]/f["stroke"] for f in stance if f["stroke"] > 1e-6]
        aligned = [r["feet"][leg] for r in moving if r["feet"][leg].get("applied_commanded") is not None]
        physical = [f for f in aligned if f["contact"] and f.get("solver_contact_count",0)
                    and f.get("sphere_world_xy_m") != [0,0]]
        physical_ids = {id(f) for f in physical}
        actual_spells, actual = [], []
        def finish_actual():
            if len(actual) < 3:
                return
            a,b=actual[0],actual[-1]
            fa,fb=a["feet"][leg],b["feet"][leg]
            actual_spells.append({"first_index":a["index"],"last_index":b["index"],
                "duration_s":(b["time_us"]-a["time_us"])*1e-6,
                "applied_command_dx_m":fb["applied_commanded"][0]-fa["applied_commanded"][0],
                "measured_body_dx_m":fb["measured"][0]-fa["measured"][0],
                "body_world_dx_m":b["position"][0]-a["position"][0],
                "sphere_world_xy_displacement_m":math.dist(fa["sphere_world_xy_m"],fb["sphere_world_xy_m"]),
                "mean_incoming_contact_tangent_speed_mps":statistics.mean(r["feet"][leg]["incoming_contact_tangent_speed_mps"] for r in actual),
                "loaded_swing_fraction":statistics.mean(not r["feet"][leg]["planned_stance"] for r in actual)})
        for row in moving:
            foot=row["feet"][leg]
            if id(foot) in physical_ids:
                actual.append(row)
            elif actual:
                finish_actual();actual=[]
        finish_actual()
        legs.append({"leg": leg, "stance_frames": len(stance), "completed_stance_spells": spells,
            "contact_continuous_spells":actual_spells,
            "aligned_tracking_mean_m":statistics.mean(math.dist(f["applied_commanded"],f["measured"]) for f in aligned) if aligned else None,
            "incoming_contact_tangent_speed_mean_mps":statistics.mean(f["incoming_contact_tangent_speed_mps"] for f in physical) if physical else None,
            "contact_continuous_fk_point_planar_speed_mean_mps": statistics.mean(contact_speeds) if contact_speeds else None,
            "stance_slew_displacement_mean_m": statistics.mean(math.dist(f["pre_slew"],f["commanded"]) for f in stance)
                if all("pre_slew" in f for f in stance) else None,
            "contact_fraction": statistics.mean(f["contact"] for f in stance),
            "mean_projection_xyz_m": [statistics.mean(f["commanded"][a]-f["planned"][a] for f in stance) for a in range(3)],
            "mean_tracking_xyz_m": [statistics.mean(f["measured"][a]-f["commanded"][a] for f in stance) for a in range(3)],
            "mean_used_stroke_fraction": statistics.mean(used) if used else None,
        })
    return {"kind": "native_motion_diagnostic_not_admission", "path": str(path),
            "frames": len(rows), "windows": windows, "legs": legs,
            "command_segments":segments,
            "peak_reported_servo_torque_utilization": max((r["peak_servo_torque_utilization"] for r in moving
                if r.get("peak_servo_torque_utilization") is not None), default=None),
            "yaw_progress_rad": sum(math.remainder(b["rpy"][2]-a["rpy"][2], 2*math.pi) for a,b in zip(moving,moving[1:])),
            "net_translation_m": math.dist(moving[0]["position"][:2], moving[-1]["position"][:2]) if moving else 0}


def audit_reach(path):
    rows = []
    with open(path, encoding="utf-8") as source:
        for line in source:
            if not line.startswith('{"kind":"foothold_reach_trace"'):
                continue
            row = json.loads(line)
            if row["time_us"] >= 2005000 and row["stance_kinematics"]:
                rows.append(row)
    legs = []
    for leg in range(6):
        stance = [r for r in rows if r["leg"] == leg]
        if stance:
            legs.append({"leg": leg, "stance_frames": len(stance),
                "workspace_xy_hit_fraction": statistics.mean(r["workspace_xy_hit"] for r in stance),
                "reach_xy_displacement_mean_m": statistics.mean(math.dist(r["pre_reach_body_m"][:2],r["emitted_body_m"][:2]) for r in stance),
                "reach_xy_displacement_peak_m": max(math.dist(r["pre_reach_body_m"][:2],r["emitted_body_m"][:2]) for r in stance)})
    return {"kind": "native_reach_diagnostic_not_admission", "path": path, "legs": legs}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reach-log", action="store_true", help="Read existing BodyController reach JSON from a mixed log")
    parser.add_argument("--summary", action="store_true", help="Omit per-window and per-spell detail")
    parser.add_argument("traces", nargs="+")
    args = parser.parse_args()
    for trace in args.traces:
        result=(audit_reach if args.reach_log else audit)(trace)
        if args.summary:
            result.pop("windows",None)
            for leg in result["legs"]:
                leg.pop("completed_stance_spells",None)
                leg.pop("contact_continuous_spells",None)
        print(json.dumps(result, sort_keys=True))
