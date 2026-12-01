#!/usr/bin/env python3
"""W1 numerical instantaneous candidate checks, not whole-history feasibility.

The exported rest candidate is NOT a measured joint state or the E36 pose.
A feasible sticking-contact/torque allocation is checked independently. A
negative numerical result never excludes a physical explanation. No observer.
"""
import argparse
import copy
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
import time
import subprocess

ROOT = Path(__file__).resolve().parents[2]


def need(value, why):
    if not value:
        raise ValueError(why)


def unique(pairs):
    out = {}
    for key, value in pairs:
        need(key not in out, "duplicate JSON field")
        out[key] = value
    return out


def finite(value):
    need(type(value) in (int, float) and math.isfinite(value), "nonfinite/non-numeric model value")
    return value


def vector(value, n):
    need(type(value) is list and len(value) == n, "model vector dimension")
    return [finite(x) for x in value]


def matrix(value, rows, columns):
    need(type(value) is list and len(value) == rows, "model matrix dimension")
    return [vector(row, columns) for row in value]


def validate(model):
    need(model["schema_version"] == 1 and model["kind"] == "W0_nominal_rest_dynamics_not_physical_evidence", "wrong export schema")
    need(model["frame"] == "sim_world_Y_up" and model["tangent"] == "Pinocchio_LOCAL_linear_then_angular_then_wire_joints", "unsupported frame/tangent")
    need(model["nq"] == 25 and model["nv"] == 24, "wrong floating tree dimensions")
    for key in ("physical_calibration", "observer_invoked", "control_admission", "physical_operations"):
        need(model[key] is False, "model scope/authority changed")
    q = vector(model["q"], 25);vector(model["v"], 24);vector(model["free_acceleration"], 24)
    need(abs(sum(x*x for x in q[3:7])-1) < 1e-12, "invalid free-flyer quaternion")
    need(all(x == 0 for x in model["v"]), "only stationary instantaneous candidates supported")
    inverse = matrix(model["inverse_mass"], 24, 24);matrix(model["chassis_world_jacobian"], 6, 24)
    need(all(inverse[k][k] > 0 for k in range(24)), "nonpositive inverse-mass diagonal")
    need(all(abs(inverse[i][j]-inverse[j][i]) <= 1e-9*max(1,abs(inverse[i][j]),abs(inverse[j][i]))
             for i in range(24) for j in range(24)), "asymmetric inverse mass")
    need(model["native_vector_from_sim"] == [[0, 0, -1], [1, 0, 0], [0, 1, 0]], "native/sim convention changed")
    need(len(model["joints"]) == 18 and len(model["foot_candidates"]) == 6, "missing articulated bindings")
    need(finite(model["plane_static_friction"]) >= 0, "invalid plane material")
    ids = set()
    body_ids = {body["id"] for body in model["bodies"]}
    for wire, joint in enumerate(model["joints"]):
        need(joint["wire"] == wire and joint["q_index"] == wire+7 and joint["v_index"] == wire+6, "wire/tangent index mismatch")
        need(finite(joint["stall_torque_nm"]) > 0 and finite(joint["no_load_speed_radps"]) > 0, "invalid motor limits")
        need(joint["parent_body"] in body_ids and joint["child_body"] in body_ids, "missing joint/body binding")
    for leg, foot in enumerate(model["foot_candidates"]):
        need(foot["leg_index"] == leg and leg not in ids, "foot identity/order conflict");ids.add(leg)
        need(foot["body_id"] == model["joints"][3*leg+2]["child_body"], "foot/joint binding mismatch")
        need(finite(foot["static_friction"]) >= 0, "invalid foot material")
        vector(foot["point_sim_m"], 3);finite(foot["ground_gap_m"])
        matrix(foot["jacobian_sim_world"], 3, 24)
    need(len(model["bodies"]) == 19 and finite(model["total_mass_kg"]) > 0, "wrong body/mass topology")
    need(len({b["id"] for b in model["bodies"]}) == 19, "duplicate body identity")
    for body in model["bodies"]:
        need(finite(body["mass_kg"]) > 0, "nonpositive dynamic mass")
        matrix(body["inverse_inertia_local"], 3, 3)


def solve(model, target, legs, locked=False, torque_scale=1.0):
    import highspy as hs
    import numpy as np
    validate(model)
    need(len(set(legs)) == len(legs) and all(type(k) is int and 0 <= k < 6 for k in legs), "invalid contact set")
    need(all(abs(model["foot_candidates"][k]["ground_gap_m"]) < 1e-10 for k in legs), "requested sticking candidate is not on its plane")
    vector(target, 6)
    need(torque_scale in (0, 1), "only nominal or disabled-motor diagnostics supported")
    n = 19+3*len(legs)  # Last variable minimises peak nominal torque utilisation.
    inv = np.asarray(model["inverse_mass"])
    need(np.linalg.eigvalsh((inv+inv.T)/2)[0] > 0, "inverse mass not positive definite")
    B = np.zeros((24, n));B[6:, :18] = np.eye(18)
    for i, leg in enumerate(legs):
        B[:, 18+3*i:21+3*i] = np.asarray(model["foot_candidates"][leg]["jacobian_sim_world"]).T
    response = inv@B
    free = np.asarray(model["free_acceleration"])
    h = hs.Highs()
    for key, value in (("output_flag", False), ("threads", 1), ("solver", "simplex"),
                       ("primal_feasibility_tolerance", 1e-9), ("dual_feasibility_tolerance", 1e-9)):
        need(h.setOptionValue(key, value) == hs.HighsStatus.kOk, "LP option rejected")
    bounds, rows, row_warnings = [], [], []
    def var(lo, hi):
        need(h.addVar(lo, hi) == hs.HighsStatus.kOk, "LP variable rejected");bounds.append((lo, hi))
    for joint in model["joints"]:
        cap = joint["stall_torque_nm"]*torque_scale
        var(-cap, cap)
    for _ in legs:
        var(-hs.kHighsInf, hs.kHighsInf);var(0, hs.kHighsInf);var(-hs.kHighsInf, hs.kHighsInf)
    var(0, 1)
    need(h.changeColCost(n-1, 1) == hs.HighsStatus.kOk, "LP objective rejected")
    def row(coeff, lo, hi):
        coeff = np.asarray(coeff)
        status = h.addRow(lo, hi, n, np.arange(n, dtype=np.int32), coeff)
        need(status in (hs.HighsStatus.kOk, hs.HighsStatus.kWarning), "LP row rejected")
        if status == hs.HighsStatus.kWarning:
            row_warnings.append(len(rows))
        rows.append((coeff, lo, hi))
    def acceleration(jac, desired):
        k, offset = jac@response, jac@free
        for coefficients, wanted, bias in zip(k, desired, offset):
            value = float(wanted-bias);row(coefficients, value, value)
    for i, joint in enumerate(model["joints"]):
        for sign in (-1, 1):
            values = np.zeros(n);values[i] = sign;values[-1] = -joint["stall_torque_nm"]*torque_scale
            row(values, -hs.kHighsInf, 0)
    acceleration(np.asarray(model["chassis_world_jacobian"]), target)
    for leg in legs:
        acceleration(np.asarray(model["foot_candidates"][leg]["jacobian_sim_world"]), [0, 0, 0])
    if locked:
        acceleration(np.eye(24)[6:], np.zeros(18))
    # Sufficient inner friction diamond |Fx|+|Fz| <= mu*Fy for witness search.
    # Its failure does not exclude a feasible circular-cone allocation.
    mu = [min(model["plane_static_friction"],model["foot_candidates"][leg]["static_friction"]) for leg in legs]
    for i in range(len(legs)):
        for sx in (-1, 1):
            for sz in (-1, 1):
                values = np.zeros(n);values[18+3*i:21+3*i] = [sx, -mu[i], sz]
                row(values, -hs.kHighsInf, 0)
    h.run();status = h.getModelStatus()
    result = {"target_chassis_acceleration_sim": target, "sticking_legs": legs,
              "joint_accelerations_locked": locked, "nominal_torque_scale": torque_scale,
              "status": h.modelStatusToString(status), "numerical_witness": False,
              "solver_row_warning_indices": row_warnings,
              "original_undropped_coefficients_used_for_witness_validation": True,
              "physical_infeasibility_proved": False, "full_history_feasibility_proved": False}
    if status != hs.HighsModelStatus.kOptimal:
        result["decision"] = "unresolved_no_numerical_candidate_not_an_exclusion_certificate"
        return result
    u = h.getSolution().col_value
    need(len(u) == n and all(math.isfinite(x) for x in u), "invalid LP solution")
    # Independent exact-rational evaluation of the stored binary64 LP.
    violation = F(0)
    for coefficients, lo, hi in rows:
        value = sum((F(float(c))*F(x) for c, x in zip(coefficients, u)), F(0))
        violation = max(violation, F(lo)-value if math.isfinite(lo) and abs(lo) < hs.kHighsInf else F(0),
                        value-F(hi) if math.isfinite(hi) and abs(hi) < hs.kHighsInf else F(0))
    for x, (lo, hi) in zip(u, bounds):
        violation = max(violation, F(lo)-F(x) if abs(lo) < hs.kHighsInf else F(0), F(x)-F(hi) if abs(hi) < hs.kHighsInf else F(0))
    forces = [u[18+3*i:21+3*i] for i in range(len(legs))]
    cone = max([0.]+[math.hypot(f[0], f[2])-coefficient*f[1] for f,coefficient in zip(forces,mu)])
    # Numerical residual thresholds are NOT added physical uncertainty budgets.
    need(violation <= F(1, 100000000) and cone <= 1e-8, "independent candidate residual check failed")
    acceleration_value = free+response@np.asarray(u)
    result.update(numerical_witness=True, exact_stored_LP_violation=float(violation), coulomb_cone_violation=cone,
                  torques_nm=u[:18], forces_sim_n=forces, generalized_acceleration=acceleration_value.tolist(),
                  peak_nominal_torque_utilization=max(abs(u[i])/j["stall_torque_nm"] for i, j in enumerate(model["joints"])),
                  objective_scope="minimum_peak_nominal_utilisation_in_this_instantaneous_candidate_not_real_servo_headroom",
                  decision="instantaneous_nominal_candidate_only_no_trajectory_or_physical_admission")
    return result


def run(model):
    validate(model)
    cases = []
    for name, target, legs, locked, scale in (
        ("six_foot_stand", [0]*6, list(range(6)), False, 1),
        ("tripod_stand", [0]*6, [1, 2, 5], False, 1),
        ("freefall_positive", [0, -9.80665, 0, 0, 0, 0], [], True, 0),
        ("locked_airborne_hover_negative", [0]*6, [], True, 1),
        ("alias_sized_request_not_E36_pose_or_history", [0, 9.56, 9.6, 239, 0, 0], list(range(6)), False, 1)):
        value = solve(model, target, legs, locked, scale);value["case"] = name;cases.append(value)
    need(cases[0]["numerical_witness"] and cases[2]["numerical_witness"] and not cases[3]["numerical_witness"],
         "positive/negative mechanical controls failed")
    return {"schema_version": 1, "kind": "W1_nominal_instantaneous_candidate_screen_not_qualification",
            "cases": cases, "friction_model": "explicit min(nominal plane,foot static material) inner diamond; sticking candidate only",
            "inverse_mass_coefficient_error_certified": False,
            "motor_scope": "nominal 6V at zero speed; no measured positions, voltage or current used",
            "E36_full_body_classification": "unresolved_missing_joint_history_and_pose_alignment",
            "physical_infeasibility_proved": False, "full_history_feasibility_proved": False,
            "observer_invoked": False, "control_admission": False, "physical_operations": False}


def schema_test(model=None):
    # Rejection tests use a deliberately malformed skeleton, never real data.
    for value in (float("nan"), float("inf"), True, "1"):
        try:
            finite(value)
        except ValueError:
            pass
        else:
            raise ValueError("invalid physical number accepted")
    try:
        json.loads("{\"x\":1,\"x\":2}", object_pairs_hook=unique)
    except ValueError:
        pass
    else:
        raise ValueError("duplicate identity accepted")
    rejected = 0
    if model is not None:
        validate(model)
        for mutation in range(10):
            bad = copy.deepcopy(model)
            if mutation == 0: bad["inverse_mass"][0].pop()
            elif mutation == 1: bad["joints"][0]["v_index"] += 1
            elif mutation == 2: bad["v"][0] = .1
            elif mutation == 3: bad["frame"] = "native_Z_up"
            elif mutation == 4: bad["bodies"][1]["id"] = bad["bodies"][0]["id"]
            elif mutation == 5: bad["inverse_mass"][0][0] = -1
            elif mutation == 6: bad["foot_candidates"][0]["body_id"] = 9999
            elif mutation == 7: bad["control_admission"] = True
            elif mutation == 8: bad["q"][6] = 0
            else: bad["inverse_mass"][0][1] += 1
            try:
                validate(bad)
            except (ValueError, KeyError):
                rejected += 1
            else:
                raise ValueError("malformed robot model accepted")
    print(json.dumps({"kind":"W1_schema_challenge_not_qualification", "invalid_model_rejections": rejected,
                      "scalar_and_duplicate_checks_passed":True,"control_admission":False,"physical_operations":False}))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--model-sha256")
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--exporter", type=Path, help="self-test only: read-only compiled model exporter")
    args = parser.parse_args()
    if args.self_test:
        model = None
        if args.exporter:
            raw = subprocess.check_output([str(args.exporter.resolve()), "--development-only"])
            model = json.loads(raw, object_pairs_hook=unique)
        schema_test(model)
    else:
        need(args.model is not None, "explicit grounded candidate export required")
        data = args.model.read_bytes();digest = hashlib.sha256(data).hexdigest()
        need(digest == args.model_sha256, "candidate checksum mismatch")
        source = Path(__file__).read_bytes();started = time.perf_counter()
        result = run(json.loads(data, object_pairs_hook=unique))
        need(data == args.model.read_bytes() and source == Path(__file__).read_bytes(), "input/source changed during audit")
        result.update(model_sha256=digest, auditor_sha256=hashlib.sha256(source).hexdigest(), elapsed_s=time.perf_counter()-started)
        print(json.dumps(result, allow_nan=False))
