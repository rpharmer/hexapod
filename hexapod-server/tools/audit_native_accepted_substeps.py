#!/usr/bin/env python3
"""Validate committed retry histories; numerical discrete-source consistency only.

Version 3 is explicitly different from the frozen W2 uniform-step artifacts.
No rejected attempt is filled in, no accepted sample is dropped, and an outer
step with missing journal data cannot become a paired sensor source.
"""
import argparse
import hashlib
import json
from pathlib import Path

import audit_native_dynamics_window as original


def validate(records):
    original.need(records and records[0]["kind"] == "W2_simulated_articulated_substep_window_header"
                  and records[0]["schema_version"] == 3, "wrong committed-journal source schema")
    # Reuse ONLY the common outer-window integrity checks. Do not invoke the
    # old mechanical audit or pretend recovered outer steps are one Euler step.
    common = [dict(records[0], kind="W2_simulated_articulated_window_header", schema_version=2), *records[1:]]
    original.validate(common)
    header = records[0]
    flattened = []
    worst_pose = worst_state = worst_frame = worst_cone = worst_energy = 0.
    recovered = split = held = 0
    for outer in records[1:-1]:
        samples = outer["accepted_substeps"]
        original.need(type(outer["accepted_substeps_complete"]) is bool and
                      outer["accepted_substeps_complete"] == outer["accepted"], "journal acceptance mismatch")
        if not outer["accepted"]:
            original.need(samples == [], "held step exposes rolled-back journal")
            held += 1
            continue
        original.need(type(samples) is list and 1 <= len(samples) <= 16, "missing/over-capacity accepted chain")
        if outer["status"] == 0: original.need(len(samples) == 1, "healthy step has invented substeps")
        else: recovered += 1; split += int(len(samples) > 1)
        previous_q, previous_v = outer["q"], outer["v"]
        start = outer["time_us"]
        for index, sample in enumerate(samples):
            original.all_finite(sample)
            dt = original.finite(sample["dt_s"])
            original.need(dt > 0, "nonpositive accepted substep")
            duration = round(dt*1e6)
            original.need(duration > 0 and duration*1e-6 == dt,
                          "non-integer-microsecond substep unsupported; never round its acquisition time")
            original.state(sample["q_before"], sample["v_before"])
            original.state(sample["q_after"], sample["v_after"])
            original.vector(sample["torques_nm"],24); original.vector(sample["free_velocity"],24)
            original.vector(sample["targets_rad"],18); original.vector(sample["effective_inertias"],18)
            original.need(all(v > 0 for v in sample["effective_inertias"]), "invalid actual servo inertias")
            original.need(all(v == 0 for v in sample["torques_nm"][:6]), "invented floating-base actuator")
            original.need(original.vector(sample["gravity_world"],3) == [0,-9.80665,0], "changed captured gravity")
            original.need(type(sample["compliant_contact"]) is bool, "unknown contact-equation mode")
            for key in ("position_gain_scale","damping_gain_scale"):
                original.need(original.finite(sample[key]) > 0, "missing actual gain scale")
            pose = original.pose_error(previous_q,sample["q_before"])
            state = original.distance(previous_v,sample["v_before"])
            expected = original.integrate(sample["q_before"],sample["v_after"],dt)
            pose = max(pose,original.pose_error(expected,sample["q_after"]))
            original.need(pose < 1e-12 and state < 1e-12, "broken/rolled-back substep chain")
            worst_pose = max(worst_pose,pose); worst_state = max(worst_state,state)
            ids = set()
            for contact in sample["contacts"]:
                original.integer(contact["id"],1,2**64-1)
                original.need(contact["id"] not in ids, "duplicate committed contact identity")
                ids.add(contact["id"])
                original.integer(contact["joint1"],0,19);original.integer(contact["joint2"],0,19)
                original.need(contact["joint1"] != contact["joint2"], "contact joins a joint to itself")
                original.vector(contact["point_world"],3)
                normal = original.vector(contact["normal_world"],3)
                impulse = original.vector(contact["impulse_contact"],3)
                frame = original.vector(contact["contact_frame_row_major"],9)
                orthogonal = max(abs(sum(frame[3*k+i]*frame[3*k+j] for k in range(3))-(i==j))
                                 for i in range(3) for j in range(3))
                determinant = (frame[0]*(frame[4]*frame[8]-frame[5]*frame[7])
                    -frame[1]*(frame[3]*frame[8]-frame[5]*frame[6])
                    +frame[2]*(frame[3]*frame[7]-frame[4]*frame[6]))
                error = max(orthogonal,abs(sum(v*v for v in normal)-1),
                            abs(determinant-1),
                            max(abs(frame[3*k+2]-normal[k]) for k in range(3)))
                original.need(error < 1e-10, "contact frame/normal mismatch")
                friction = original.finite(contact["friction"])
                original.need(friction >= 0 and 0 <= original.finite(contact["restitution"]) <= 1,
                              "invalid contact material")
                original.finite(contact["penetration_m"])
                cone = max(0.,-impulse[2],(impulse[0]**2+impulse[1]**2)**.5-friction*impulse[2])
                worst_cone = max(worst_cone,cone);worst_frame = max(worst_frame,error)
            for key in ("energy_before_j","energy_after_j"): original.finite(sample[key])
            if index:
                worst_energy = max(worst_energy,abs(samples[index-1]["energy_after_j"]-sample["energy_before_j"]))
            flattened.append({"parent_index":outer["index"],"substep_index":index,
                "start_us":start,"end_us":start+duration,"dt_s":dt,
                "q":sample["q_before"],"v":sample["v_before"],
                "q_next":sample["q_after"],"v_next":sample["v_after"],"sample":sample})
            start += duration
            previous_q, previous_v = sample["q_after"],sample["v_after"]
        original.need(start == outer["time_us"]+header["dt_us"], "accepted chain does not cover requested duration")
        original.need(original.pose_error(previous_q,outer["q_next"]) < 1e-12 and
                      original.distance(previous_v,outer["v_next"]) < 1e-12, "journal final state differs from published state")
    return {"schema_version":1,"kind":"committed_substep_numerical_consistency_not_qualification",
            "outer_steps":header["steps"],"actual_substeps":len(flattened),
            "recovered_outer_steps":recovered,"split_recovered_chains":split,"held_outer_steps":held,
            "worst_pose_residual":worst_pose,"worst_tangent_chain_residual":worst_state,
            "worst_contact_frame_residual":worst_frame,"worst_contact_cone_residual":worst_cone,
            "worst_substep_energy_join_residual_j":worst_energy,
            "actual_chain_reconstructed_without_guessing":held == 0,
            "continuous_physical_feasibility_proved":False,"control_admission":False,"physical_operations":False}, flattened


def uniform_source_view(records):
    """Proven uniform actual chains only; NOT fabricated Euler substeps.

    Variable-duration journals remain inspectable but sensor pairing refuses
    them until its separate variable-cadence implementation is reviewed.
    """
    report, rows = validate(records)
    header = records[0]
    original.need(report["held_outer_steps"] == 0 and len(rows) == header["steps"] and
                  all(row["start_us"] == k*header["dt_us"] and
                      row["end_us"] == (k+1)*header["dt_us"] for k,row in enumerate(rows)),
                  "uniform committed-source pairing unavailable; no retry substep may be dropped or invented")
    oracle = 0.
    for outer, row in zip(records[1:-1],rows):
        original.need(row["sample"]["torques_nm"] == outer["torques_nm"], "uniform actual torque/ABA context mismatch")
        expected = [v+row["dt_s"]*a for v,a in zip(row["v"],outer["applied_acceleration"])]
        error = original.distance(expected,row["sample"]["free_velocity"])
        original.need(error < 1e-9, "uniform actual free-motion/ABA oracle mismatch")
        oracle = max(oracle,error)
    report["worst_actual_free_motion_oracle_residual"] = oracle
    # Header retains its NEW identity; the old native replay cannot admit it.
    view = [dict(header), *[{"q":row["q"],"v":row["v"],"q_next":row["q_next"],"v_next":row["v_next"]}
                             for row in rows], records[-1]]
    return view, report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--window",required=True,type=Path);parser.add_argument("--window-sha256",required=True)
    args=parser.parse_args();data=args.window.read_bytes()
    original.need(hashlib.sha256(data).hexdigest() == args.window_sha256, "journal checksum mismatch")
    records=original.load(data);report,_=validate(records)
    report.update(source_window_sha256=args.window_sha256,
                  source_sha256={str(Path(path).resolve()):hashlib.sha256(Path(path).read_bytes()).hexdigest()
                                 for path in (__file__,original.__file__)})
    return report


if __name__=="__main__":print(json.dumps(main(),allow_nan=False))
