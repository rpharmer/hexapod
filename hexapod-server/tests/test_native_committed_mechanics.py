#!/usr/bin/env python3
"""Algebra, uncertainty and adversarial controls; no physical admission."""
import copy
from fractions import Fraction as F
import json
from pathlib import Path
import subprocess
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import audit_native_committed_mechanics as m


def contract():
    return {"schema_version":1,"kind":"synthetic_conditional_dynamics_uncertainty_not_physical_bounds",
            "physical_bounds_available":False,"torque_scale":[.9,1.1],"impulse_scale":[.9,1.1],
            "bounds":{key:0. for key in m.FIELDS}}


def transition_fixture():
    # Pure algebra unit fixture, deliberately not a captured dynamics journal.
    inv = [[float(i == j) for j in range(24)] for i in range(24)]
    jac = [[0.]*24 for _ in range(3)]
    for i in range(3): jac[i][i] = 1.
    contact = {"id":7,"joint1":0,"joint2":4,"point_world":[0.,0.,0.],"normal_world":[0.,1.,0.],
        "contact_frame_row_major":[1.,0.,0.,0.,0.,1.,0.,-1.,0.],"impulse_contact":[.001,.002,.01],
        "friction":.8,"restitution":0.,"penetration_m":.0001}
    detected = {"body_id":4,"leg_index":0,"manifold_pair_key":7,"contact_key":2,
        "point_sim_m":contact["point_world"][:],"normal_sim":contact["normal_world"][:],
        "penetration_m":.0001,"friction":.8,"jacobian_sim_world":jac}
    tau = [0.]*24;tau[6] = .5
    free = [0.]*24;free[6] = .0005
    post = [.001,.01,-.002]+free[3:]
    sample = {"dt_s":.001,"v_before":[0.]*24,"v_after":post,"free_velocity":free,
        "q_before":[0.,0.,0.,0.,0.,0.,1.]+[0.]*18,
        "torques_nm":tau,"contacts":[contact],"compliant_contact":False,
        "energy_before_j":0.,"energy_after_j":0.}
    outer = {"index":0,"inverse_mass":inv,"detected_contacts":[detected],
        "unrepresented_nonadjacent_manifolds":0,"reported_contact_constraints":1,
        "free_acceleration":[0.]*24,"reported_actuator_work_j":0.,
        "kinetic_oracle_residual_j":0.,"dense_ABA_relative_error":0.,
        "post_link_linear_speed_mps":[0.]*19,"post_link_angular_speed_radps":[0.]*19,
        "torques_nm":tau,"energy_before_j":0.,"energy_after_j":0.,"reported_energy_delta_j":0.}
    model = {"joints":[{"child_body":2+k} for k in range(18)]}
    header = {"stall_torque_nm":[1.471]*18,"no_load_speed_radps":[7.48]*18,
              "max_linear_speed_mps":2.,"max_angular_speed_radps":10.}
    return outer,sample,model,header


class MechanicsTests(unittest.TestCase):
    def test_actual_impulse_positive(self):
        row,sample,model,header = transition_fixture()
        result = m.transition(row,sample,model,header)
        self.assertLess(result["generalized_impulse_residual"],1e-15)
        self.assertEqual(result["contact_velocity_residual"],0.)

    def test_inverse_mass_solve_is_independent(self):
        x = m.solve_spd([[2.,1.],[1.,3.]],[1.,4.])
        self.assertAlmostEqual(x[0],-.2);self.assertAlmostEqual(x[1],1.4)
        with self.assertRaises(ValueError):m.solve_spd([[1.,2.],[2.,1.]],[1.,1.])

    def test_wrong_impulse_units_sign_frame_and_jacobian_fail(self):
        for mode in range(4):
            row,sample,model,header = transition_fixture()
            c = sample["contacts"][0]
            if mode == 0:c["impulse_contact"] = [x/ sample["dt_s"] for x in c["impulse_contact"]]
            elif mode == 1:c["impulse_contact"] = [-x for x in c["impulse_contact"]]
            elif mode == 2:c["contact_frame_row_major"] = [1.,0.,0.,0.,0.,-1.,0.,1.,0.]
            else:row["detected_contacts"][0]["jacobian_sim_world"][1][1] *= -1
            with self.assertRaisesRegex(ValueError,"impulse equation"):m.transition(row,sample,model,header)

    def test_identity_geometry_and_binding_not_nearest_contact(self):
        for mode in range(5):
            row,sample,model,header = transition_fixture()
            if mode == 0:sample["contacts"][0]["id"] += 1
            elif mode == 1:sample["contacts"][0]["joint2"] += 1
            elif mode == 2:row["detected_contacts"][0]["body_id"] += 1
            elif mode == 3:sample["contacts"][0]["point_world"][0] += .0001
            else:row["unrepresented_nonadjacent_manifolds"] = 1
            with self.assertRaises(ValueError):m.transition(row,sample,model,header)

    def test_torque_speed_work_and_energy_checks(self):
        for mode in range(4):
            row,sample,model,header = transition_fixture()
            if mode == 0:header["stall_torque_nm"][0] = .1
            elif mode == 1:sample["v_before"][6] = 7.48
            elif mode == 2:row["reported_actuator_work_j"] = .01
            else:row["reported_energy_delta_j"] = .01
            with self.assertRaises(ValueError):m.transition(row,sample,model,header)

    def test_shared_nuisance_cannot_reseed_every_step(self):
        c = contract();p = m.initial_polygon(c)
        first = {"observed":[1.05],"torque_velocity":[1.],"contact_velocity":[0.]}
        second = {"observed":[.95],"torque_velocity":[1.],"contact_velocity":[0.]}
        p,_ = m.intersect_transition(p,first,[1e-8])
        self.assertTrue(p)
        p,failed = m.intersect_transition(p,second,[1e-8])
        self.assertEqual(p,[]);self.assertEqual(failed,0)
        independent,_ = m.intersect_transition(m.initial_polygon(c),second,[1e-8])
        self.assertTrue(independent)  # Forbidden per-row refit would hide conflict.

    def test_exact_boundary_and_sub_tolerance_conflict(self):
        c = contract();c["torque_scale"] = [1.,1.];c["impulse_scale"] = [1.,1.]
        p = m.initial_polygon(c)
        self.assertEqual(len(p),1)
        self.assertTrue(m.clip(p,1,0,1))
        self.assertEqual(m.clip(p,1,0,F(1)-F(1,10**30)),[])

    def test_uncertainty_can_retain_a_nominal_mismatch(self):
        c = contract();c["torque_scale"] = [1.,1.];c["impulse_scale"] = [1.,1.]
        row = {"observed":[1.01],"torque_velocity":[1.],"contact_velocity":[0.]}
        self.assertFalse(m.intersect_transition(m.initial_polygon(c),row,[0.])[0])
        self.assertTrue(m.intersect_transition(m.initial_polygon(c),row,[.02])[0])

    def test_invalid_contract_never_defaults_to_zero(self):
        for mode in range(6):
            c = contract()
            if mode == 0:del c["bounds"]["velocity_component_error"]
            elif mode == 1:c["physical_bounds_available"] = True
            elif mode == 2:c["bounds"]["jacobian_entry_error"] = float("nan")
            elif mode == 3:c["torque_scale"] = [1.1,.9]
            elif mode == 4:c["bounds"]["contact_frame_entry_error"] = -.1
            else:c["per_step_refit"] = True
            with self.assertRaises(ValueError):m.validate_contract(c)

    def test_product_error_radius_encloses_corner_controls(self):
        row,sample,model,header = transition_fixture()
        result = m.transition(row,sample,model,header);c = contract()
        for key in c["bounds"]:c["bounds"][key] = .0001
        radius = float(m.radius(row,result,c,0))
        nominal = result["contact_velocity"][0]+result["torque_velocity"][0]
        for sign in (-1,1):
            shifted = copy.deepcopy(row)
            shifted["inverse_mass"] = [[x+sign*.0001 for x in r] for r in row["inverse_mass"]]
            t = result["contact_terms"][0]
            lam = [x+sign*.0001 for x in t["lambda"]]
            rot = [[x+sign*.0001 for x in r] for r in t["rotation"]]
            jac = [[x+sign*.0001 for x in r] for r in t["jacobian"]]
            f = m.a.matvec(rot,lam)
            impulse = [sum(jac[z][i]*f[z] for z in range(3)) for i in range(24)]
            tau = [x+(sign*.0001 if i >= 6 else 0) for i,x in enumerate(sample["torques_nm"])]
            actual = m.dot(shifted["inverse_mass"][0],impulse)+.001*m.dot(shifted["inverse_mass"][0],tau)
            self.assertLessEqual(abs(actual-nominal),radius)

    def test_multi_point_id_matches_uint64_and_order(self):
        c = {"manifold_pair_key":2**64-5,"contact_key":2**64-3}
        expected = (c["manifold_pair_key"] ^ ((c["contact_key"]+0x9e3779b97f4a7c15+
            (c["manifold_pair_key"]<<6)+(c["manifold_pair_key"]>>2)) & (2**64-1)))
        self.assertEqual(m.contact_id(c,2),expected)
        self.assertEqual(m.contact_id(c,1),c["manifold_pair_key"])

    def test_base_angular_jacobian_is_not_a_polar_frame_swap(self):
        row,sample,model,header = transition_fixture()
        row["detected_contacts"][0]["jacobian_sim_world"][0][3] = .01
        # Keep the equation consistent with the incorrect Jacobian: the
        # independent net-wrench identity must still reject this mapping.
        sample["v_after"][3] += .01*sample["contacts"][0]["impulse_contact"][0]
        with self.assertRaisesRegex(ValueError,"world wrench mapping"):
            m.transition(row,sample,model,header)


def integration(capture,exporter):
    model = json.loads(subprocess.check_output([str(exporter),"--development-only"]))
    reports = []
    for scenario,steps in (("freefall",20),("stand",100),("joint-motion",100),("tripod-stroke",1000)):
        records = m.a.load(subprocess.check_output([str(capture),"--development-only","--scenario",scenario,
            "--steps",str(steps),"--dt-us","1000","--accepted-substeps"]))
        result = m.audit(records,model)
        if scenario == "tripod-stroke":
            m.a.need(result["recovered_steps"] > 0,"no recovered-step positive control")
        m.a.need(result["conditional_uncertainty"]["status"].startswith("unavailable"),"unknown bounds silently filled")
        reports.append({k:v for k,v in result.items() if k != "transitions"})
        # Real-source ID/units failures, without corrupting the frozen artifact.
        row = next((r for r in records[1:-1] if r["accepted_substeps"][0]["contacts"]),None)
        if row:
            before = m.transition(row,row["accepted_substeps"][0],model,records[0])
            reordered = copy.deepcopy(row)
            reordered["detected_contacts"].reverse();reordered["accepted_substeps"][0]["contacts"].reverse()
            after = m.transition(reordered,reordered["accepted_substeps"][0],model,records[0])
            m.a.need(m.a.distance(before["generalized_contact_impulse"],after["generalized_contact_impulse"]) < 1e-15,
                     "contact-order dependence")
            for field in ("id","impulse_contact"):
                bad = copy.deepcopy(row["accepted_substeps"][0]);c = bad["contacts"][0]
                if field == "id":c[field] = 2**64-1
                else:c[field] = [x/.001 for x in c[field]]
                try:m.transition(row,bad,model,records[0])
                except ValueError:pass
                else:raise ValueError("real-source negative control accepted")
    return {"kind":"committed_mechanics_positive_and_negative_controls_not_qualification",
            "scenarios":reports,"control_admission":False,"physical_operations":False}


if __name__ == "__main__":
    if len(sys.argv) == 5 and sys.argv[1] == "--capture" and sys.argv[3] == "--model-exporter":
        print(json.dumps(integration(Path(sys.argv[2]).resolve(),Path(sys.argv[4]).resolve()),allow_nan=False))
    else:unittest.main()
