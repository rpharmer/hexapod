#!/usr/bin/env python3
"""Conditional whole-body impulse audit; never a physical-history exclusion.

Uses actual committed impulses, not a fitted least-squares force allocation.
Uniform full-step journals only: outer matrices cannot describe hidden halves.
An optional synthetic uncertainty contract shares two scale nuisances over the
ENTIRE history. Unknown physical bounds remain unknown, not zero or fitted.
"""
import argparse
from collections import Counter
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
import time

import audit_native_accepted_substeps as journal
import audit_native_robot_feasibility as model_schema

a = journal.original


def dot(x, y):
    return sum(c*v for c, v in zip(x, y))


def contact_id(contact, count):
    value = contact["manifold_pair_key"]
    if count == 1:
        return value
    return (value ^ (contact["contact_key"] + 0x9e3779b97f4a7c15
                     + (value << 6) + (value >> 2))) & (2**64-1)


def contact_terms(outer, sample, model):
    """ID and geometry joins; ordering, nearest-point guesses and signs forbidden."""
    a.need(outer["unrepresented_nonadjacent_manifolds"] == 0,
           "unrepresented nonadjacent contact; no partial mechanics audit")
    counts = Counter(c["manifold_pair_key"] for c in outer["detected_contacts"])
    lookup = {}
    for c in outer["detected_contacts"]:
        key = contact_id(c, counts[c["manifold_pair_key"]])
        a.need(key not in lookup, "ambiguous persistent contact identity")
        lookup[key] = c
    a.need(len(lookup) == len(sample["contacts"]) == outer["reported_contact_constraints"],
           "detected/committed contact set differs; no silent pruning")
    terms = []
    for c in sample["contacts"]:
        a.need(c["id"] in lookup, "stale/unmapped committed contact ID")
        detected = lookup.pop(c["id"])
        leg = detected["leg_index"]
        a.need(0 <= leg < 6, "only explicitly mapped tibia/static-plane contacts supported")
        body = model["joints"][3*leg+2]["child_body"]
        a.need(detected["body_id"] == body and c["joint1"] == 0 and c["joint2"] == 4+3*leg,
               "wire/body/Pinocchio contact binding mismatch")
        for left, right in ((c["point_world"], detected["point_sim_m"]),
                            (c["normal_world"], detected["normal_sim"])):
            a.need(a.distance(left, right) < 1e-12, "contact geometry/frame join mismatch")
        a.need(abs(c["friction"]-detected["friction"]) < 1e-12 and
               abs(c["penetration_m"]-detected["penetration_m"]) < 1e-12,
               "contact material/penetration join mismatch")
        rotation = [c["contact_frame_row_major"][3*k:3*k+3] for k in range(3)]
        impulse = a.matvec(rotation, c["impulse_contact"])
        terms.append({"id":c["id"], "leg":leg, "joint":c["joint2"],
                      "jacobian":detected["jacobian_sim_world"], "rotation":rotation,
                      "lambda":c["impulse_contact"], "impulse_world":impulse})
    return terms


def solve_spd(matrix, rhs):
    """Independent Cholesky inverse solve; stdlib, no fitted contact solve."""
    size = len(rhs)
    lower = [[0.]*size for _ in rhs]
    for i in range(size):
        for j in range(i+1):
            x = matrix[i][j]-dot(lower[i][:j], lower[j][:j])
            if i == j:
                a.need(x > 0 and math.isfinite(x), "inverse mass not SPD")
                lower[i][j] = math.sqrt(x)
            else:
                lower[i][j] = x/lower[j][j]
    forward = []
    for i in range(size):
        forward.append((rhs[i]-dot(lower[i][:i], forward))/lower[i][i])
    result = [0.]*size
    for i in reversed(range(size)):
        result[i] = (forward[i]-sum(lower[j][i]*result[j] for j in range(i+1,size)))/lower[i][i]
    return result


def transition(outer, sample, model, header):
    h = sample["dt_s"]
    a.need(not sample["compliant_contact"], "rigid-only conditional mechanics contract")
    terms = contact_terms(outer, sample, model)
    generalized = [sum(t["jacobian"][axis][k]*t["impulse_world"][axis]
                       for t in terms for axis in range(3)) for k in range(24)]
    force = [sum(t["impulse_world"][k] for t in terms) for k in range(3)]
    moments = [a.cross([c["point_world"][k]-sample["q_before"][k] for k in range(3)],t["impulse_world"])
               for c,t in zip(sample["contacts"],terms)]
    moment = [sum(x[k] for x in moments) for k in range(3)]
    base_force = a.rotate(sample["q_before"][3:7],generalized[:3])
    base_moment = a.rotate(sample["q_before"][3:7],generalized[3:6])
    wrench_residual = max(a.distance(force,base_force),a.distance(moment,base_moment))
    contact_velocity = a.matvec(outer["inverse_mass"], generalized)
    torque_velocity = [h*x for x in a.matvec(outer["inverse_mass"], sample["torques_nm"])]
    observed = [w-v-h*f for w,v,f in zip(sample["v_after"],sample["v_before"],outer["free_acceleration"])]
    contact_residual = a.distance([w-v for w,v in zip(sample["v_after"],sample["free_velocity"])],contact_velocity)
    affine_residual = a.distance(observed,[x+y for x,y in zip(torque_velocity,contact_velocity)])
    momentum = solve_spd(outer["inverse_mass"],
                         [w-v for w,v in zip(sample["v_after"],sample["free_velocity"])])
    momentum_residual = a.distance(momentum,generalized)
    cap_violation = utilisation = 0.
    for t,v,stall,speed in zip(sample["torques_nm"][6:],sample["v_before"][6:],
                              header["stall_torque_nm"],header["no_load_speed_radps"]):
        cap = stall*(max(0,1-abs(v)/speed) if t*v > 0 else 1)
        cap_violation = max(cap_violation,abs(t)-cap)
        utilisation = max(utilisation,abs(t)/stall)
    contact_work = dot(generalized,[(v+w)/2 for v,w in zip(sample["v_before"],sample["v_after"])])
    actuator_work = h*dot(sample["torques_nm"],sample["v_before"])
    energy_defect = sample["energy_after_j"]-sample["energy_before_j"]-actuator_work-contact_work
    a.need(abs(sample["energy_before_j"]-outer["energy_before_j"]) < 1e-9 and
           abs(sample["energy_after_j"]-outer["energy_after_j"]) < 1e-9 and
           abs(sample["energy_after_j"]-sample["energy_before_j"]-outer["reported_energy_delta_j"]) < 1e-9,
           "committed/outer energy ledger mismatch")
    a.need(contact_residual < 1e-9 and affine_residual < 1e-9 and momentum_residual < 1e-9,
           "committed generalized impulse equation mismatch")
    a.need(wrench_residual < 1e-10, "floating-base/contact world wrench mapping mismatch")
    a.need(cap_violation < 1e-10, "actual torque outside nominal incoming-speed envelope")
    a.need(abs(actuator_work-outer["reported_actuator_work_j"]) < 1e-10,
           "actuator work convention mismatch")
    a.need(outer["kinetic_oracle_residual_j"] < 1e-9 and outer["dense_ABA_relative_error"] < 1e-9,
           "captured model/energy oracle mismatch")
    a.need(max(outer["post_link_linear_speed_mps"]) <= header["max_linear_speed_mps"] and
           max(outer["post_link_angular_speed_radps"]) <= header["max_angular_speed_radps"],
           "published speed-limit violation")
    return {"index":outer["index"],"dt_s":h,"observed":observed,
            "torque_velocity":torque_velocity,"contact_velocity":contact_velocity,
            "generalized_contact_impulse":generalized,"contact_terms":terms,
            "contact_velocity_residual":contact_residual,"affine_velocity_residual":affine_residual,
            "generalized_impulse_residual":momentum_residual,"world_wrench_residual":wrench_residual,
            "torque_cap_violation_nm":cap_violation,
            "peak_stall_utilisation":utilisation,"actuator_work_j":actuator_work,
            "midpoint_contact_work_j":contact_work,"discrete_energy_defect_j":energy_defect}


FIELDS = {"velocity_component_error", "free_acceleration_component_error",
          "inverse_mass_entry_error", "jacobian_entry_error", "contact_frame_entry_error",
          "torque_component_error_nm", "contact_impulse_component_error_ns",
          "unmodelled_acceleration_component_bound", "numerical_velocity_residual"}


def validate_contract(contract):
    a.need(set(contract) == {"schema_version","kind","physical_bounds_available",
                            "torque_scale","impulse_scale","bounds"}, "unknown/missing uncertainty field")
    a.need(contract["schema_version"] == 1 and
           contract["kind"] == "synthetic_conditional_dynamics_uncertainty_not_physical_bounds" and
           contract["physical_bounds_available"] is False, "unqualified physical uncertainty declaration")
    for name in ("torque_scale","impulse_scale"):
        lo,hi = a.vector(contract[name],2)
        a.need(0 <= lo <= hi, "invalid shared calibration range")
    a.need(set(contract["bounds"]) == FIELDS, "missing/unknown uncertainty budget")
    for value in contract["bounds"].values():
        a.need(a.finite(value) >= 0, "negative uncertainty bound")


def initial_polygon(contract):
    validate_contract(contract)
    left,right = map(F,contract["torque_scale"])
    bottom,top = map(F,contract["impulse_scale"])
    return list(dict.fromkeys(((left,bottom),(right,bottom),(right,top),(left,top))))


def clip(polygon, x, y, limit):
    """Exact binary-rational half-plane; no LP tolerance can erase a path."""
    if not polygon:
        return []
    x,y,limit = F(x),F(y),F(limit)
    out = []
    for start,end in zip(polygon,polygon[1:]+polygon[:1]):
        a0,b0 = x*start[0]+y*start[1]-limit,x*end[0]+y*end[1]-limit
        if a0 <= 0:
            out.append(start)
        if (a0 < 0 < b0) or (b0 < 0 < a0):
            t = a0/(a0-b0)
            out.append(tuple(start[k]+t*(end[k]-start[k]) for k in range(2)))
    return list(dict.fromkeys(out))


def error_context(mechanics, contract):
    b = {k:F(v) for k,v in contract["bounds"].items()}
    ej,er = b["jacobian_entry_error"],b["contact_frame_entry_error"]
    impulse_error = [F(0)]*24
    if ej or er or b["contact_impulse_component_error_ns"]:
        for term in mechanics["contact_terms"]:
            lam = list(map(F,term["lambda"]))
            rot = [[F(x) for x in row] for row in term["rotation"]]
            ef = [sum(abs(x)*b["contact_impulse_component_error_ns"] for x in row)
                  + er*sum(abs(x)+b["contact_impulse_component_error_ns"] for x in lam) for row in rot]
            for k in range(24):
                impulse_error[k] += sum(abs(F(term["jacobian"][axis][k]))*ef[axis]
                    + ej*(abs(F(term["impulse_world"][axis]))+ef[axis]) for axis in range(3))
    return b,impulse_error


def radius(outer, mechanics, contract, component, context=None):
    """Conservative product-error bound, in the captured LOCAL tangent.

    Bounds are explicit synthetic inputs, not inferred from this trajectory.
    Correlated errors may vary inside their boxes: this is an OUTER relaxation,
    not proof of a common nonlinear uncertain robot realising every row.
    """
    b,impulse_error = context if context is not None else error_context(mechanics,contract)
    h = F(mechanics["dt_s"])
    tau_scale = F(contract["torque_scale"][1]); impulse_scale = F(contract["impulse_scale"][1])
    inv = list(map(F,outer["inverse_mass"][component]))
    ei = b["inverse_mass_entry_error"]
    value = 2*b["velocity_component_error"] + h*(b["free_acceleration_component_error"]
             + b["unmodelled_acceleration_component_bound"]) + b["numerical_velocity_residual"]
    if not ei and not b["torque_component_error_nm"] and not any(impulse_error):
        return value
    for k in range(24):
        et = b["torque_component_error_nm"] if k >= 6 else F(0)
        value += h*tau_scale*(abs(inv[k])*et+ei*(abs(F(outer["torques_nm"][k]))+et))
        value += impulse_scale*(abs(inv[k])*impulse_error[k]
            + ei*(abs(F(mechanics["generalized_contact_impulse"][k]))+impulse_error[k]))
    return value


def intersect_transition(polygon, mechanics, radii):
    for i in range(len(mechanics["observed"])):
        target = F(mechanics["observed"][i]); r = F(radii[i])
        x,y = mechanics["torque_velocity"][i],mechanics["contact_velocity"][i]
        polygon = clip(polygon,x,y,target+r)
        polygon = clip(polygon,-F(x),-F(y),-target+r)
        if not polygon:
            return [],i
    return polygon,None


def audit(records, model, contract=None):
    started = time.perf_counter()
    _,journal_report = journal.uniform_source_view(records)
    _,ledger = journal.validate(records)
    a.need(journal_report["worst_contact_cone_residual"] < 1e-8, "committed impulse outside Coulomb cone")
    model_schema.validate(model)
    a.need(records[0]["stall_torque_nm"] == [j["stall_torque_nm"] for j in model["joints"]] and
           records[0]["no_load_speed_radps"] == [j["no_load_speed_radps"] for j in model["joints"]],
           "model/capture actuator binding mismatch")
    if contract is not None:
        polygon = initial_polygon(contract)
    worst = {k:0. for k in ("contact_velocity_residual","affine_velocity_residual","world_wrench_residual",
                            "generalized_impulse_residual","torque_cap_violation_nm","peak_stall_utilisation")}
    total_actuator = total_contact = total_defect = max_defect = 0.
    first_empty = None; contact_ids = set(); contact_rows = 0
    row_reports = []
    for outer,row in zip(records[1:-1],ledger):
        result = transition(outer,row["sample"],model,records[0])
        for key in worst: worst[key] = max(worst[key],result[key])
        total_actuator += result["actuator_work_j"];total_contact += result["midpoint_contact_work_j"]
        total_defect += result["discrete_energy_defect_j"]
        max_defect = max(max_defect,abs(result["discrete_energy_defect_j"]))
        contact_ids.update(t["id"] for t in result["contact_terms"])
        contact_rows += bool(result["contact_terms"])
        if contract is not None and polygon:
            context = error_context(result,contract)
            radii = [radius(outer,result,contract,k,context) for k in range(24)]
            polygon,failed = intersect_transition(polygon,result,radii)
            if failed is not None: first_empty = {"index":outer["index"],"component":failed}
        row_reports.append({k:result[k] for k in ("index","contact_velocity_residual",
            "generalized_impulse_residual","actuator_work_j","midpoint_contact_work_j","discrete_energy_defect_j")})
    uncertainty = {"status":"unavailable_no_declared_uncertainty_contract"}
    if contract is not None:
        uncertainty = {"status":"conditional_outer_relaxation_nonempty" if polygon else "conditional_outer_relaxation_empty",
            "scales_shared_across_entire_history":True,"first_empty_constraint":first_empty,
            "polygon_exact_binary_rational":[[[str(x.numerator),str(x.denominator)] for x in p] for p in polygon],
            "polygon_display":[[float(x) for x in p] for p in polygon],"contract":contract,
            "nonempty_does_not_prove_nonlinear_history_feasibility":True}
    return {"schema_version":1,"kind":"conditional_committed_whole_body_mechanics_not_admission",
        "steps":len(ledger),"recovered_steps":sum(r["status"] == 1 for r in records[1:-1]),
        "contact_steps":contact_rows,"distinct_contact_ids":sorted(contact_ids),"worst":worst,
        "work_ledger":{"actuator_left_endpoint_j":total_actuator,"contact_frozen_J_midpoint_j":total_contact,
            "summed_discrete_energy_defect_j":total_defect,"max_absolute_step_defect_j":max_defect,
            "physical_energy_creation_bound_available":False},"conditional_uncertainty":uncertainty,
        "elapsed_s":time.perf_counter()-started,"transitions":row_reports,
        "physical_bounds_available":False,"physical_encoder_measurements_available":False,
        "contact_impulses_are_simulated_latents_not_switch_measurements":True,
        "E36_articulated_history_feasibility":"unresolved_no_E36_joint_actuator_contact_history",
        "physical_exclusion_proved":False,"control_admission":False,"physical_operations":False}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("window","model"):
        p.add_argument("--"+name,required=True,type=Path)
        p.add_argument("--"+name+"-sha256",required=True)
    p.add_argument("--contract",type=Path);p.add_argument("--contract-sha256")
    args = p.parse_args()
    a.need((args.contract is None) == (args.contract_sha256 is None), "contract requires checksum")
    inputs = {}
    for name in ("window","model","contract"):
        path = getattr(args,name)
        if path is None: continue
        data = path.read_bytes()
        a.need(hashlib.sha256(data).hexdigest() == getattr(args,name+"_sha256"),name+" checksum mismatch")
        inputs[path.resolve()] = data
    sources = {Path(x.__file__).resolve() for x in (journal,a,model_schema)} | {Path(__file__).resolve()}
    guarded = {**inputs,**{path:path.read_bytes() for path in sources}}
    decode = lambda path:json.loads(inputs[path.resolve()],object_pairs_hook=a.unique)
    result = audit(a.load(inputs[args.window.resolve()]),decode(args.model),
                   decode(args.contract) if args.contract is not None else None)
    a.need(all(path.read_bytes() == data for path,data in guarded.items()),"source/input changed during audit")
    result["source_and_input_sha256"] = {str(path):hashlib.sha256(data).hexdigest() for path,data in guarded.items()}
    return result


if __name__ == "__main__":
    print(json.dumps(main(),allow_nan=False))
