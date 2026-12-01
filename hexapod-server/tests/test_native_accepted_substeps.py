#!/usr/bin/env python3
"""Ledger integrity tests; synthetic unit rows are NOT dynamics witnesses.

The common outer validator has its own integration tests. Mocking it here
isolates transaction checks without manufacturing dense-matrix fixtures.
Real captures never use this mock.
"""
import copy
from pathlib import Path
import sys
import json
import subprocess
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import audit_native_accepted_substeps as journal
import pair_native_committed_substeps as pairing
import pair_native_dynamics_packets as old_pairing


def fixture(split=False):
    q=[0.,.2,0.,0.,0.,0.,1.]+[0.]*18;v=[0.]*24
    def sample(dt):
        return {"dt_s":dt,"q_before":q[:],"v_before":v[:],"q_after":q[:],"v_after":v[:],
                "torques_nm":v[:],"free_velocity":v[:],"targets_rad":[0.]*18,"effective_inertias":[.01]*18,
                "gravity_world":[0,-9.80665,0],"position_gain_scale":1.,"damping_gain_scale":1.,
                "energy_before_j":0.,"energy_after_j":0.,"compliant_contact":False,"contacts":[]}
    header={"kind":"W2_simulated_articulated_substep_window_header","schema_version":3,
            "steps":2,"dt_us":1000,"initial_q":q[:],"initial_v":v[:]}
    rows=[]
    for k in range(2):
        samples=[sample(.0005),sample(.0005)] if split and k==1 else [sample(.001)]
        rows.append({"index":k,"time_us":1000*k,"q":q[:],"v":v[:],"q_next":q[:],"v_next":v[:],
                     "status":k,"accepted":True,"accepted_substeps_complete":True,"accepted_substeps":samples,
                     "torques_nm":v[:],"applied_acceleration":v[:]})
    return [header,*rows,{"kind":"complete"}]


class JournalTests(unittest.TestCase):
    def setUp(self):
        self.mock=patch.object(journal.original,"validate",lambda rows: None)
        self.mock.start();self.addCleanup(self.mock.stop)

    def test_uniform_recovery_is_proven_not_inferred(self):
        records=fixture();before=copy.deepcopy(records)
        view,report=journal.uniform_source_view(records)
        self.assertEqual(report["actual_substeps"],2)
        self.assertEqual(report["recovered_outer_steps"],1)
        self.assertEqual(report["split_recovered_chains"],0)
        self.assertEqual(view[0]["schema_version"],3)
        self.assertEqual(records,before)

    def test_real_split_chain_valid_but_uniform_pairing_refused(self):
        records=fixture(True);report,rows=journal.validate(records)
        self.assertEqual(report["actual_substeps"],3)
        self.assertEqual(report["split_recovered_chains"],1)
        self.assertEqual([r["start_us"] for r in rows],[0,1000,1500])
        with self.assertRaisesRegex(ValueError,"no retry substep"):
            journal.uniform_source_view(records)

    def test_missing_or_rolled_back_prefix_cannot_publish(self):
        for mode in range(3):
            records=fixture(True)
            if mode==0:records[2]["accepted_substeps"].pop()
            elif mode==1:records[2]["accepted_substeps"].append(copy.deepcopy(records[2]["accepted_substeps"][0]))
            else:records[2]["accepted_substeps"][1]["v_before"][0]=.1
            with self.assertRaises(ValueError):journal.validate(records)

    def test_held_chain_must_be_empty(self):
        records=fixture();records[2].update(accepted=False,status=2,accepted_substeps_complete=False)
        with self.assertRaisesRegex(ValueError,"rolled-back"):journal.validate(records)
        records[2]["accepted_substeps"]=[]
        report,_=journal.validate(records)
        self.assertEqual(report["held_outer_steps"],1)
        with self.assertRaises(ValueError):journal.uniform_source_view(records)

    def test_no_fractional_time_rounding_or_false_final_state(self):
        for mode in range(3):
            records=fixture()
            if mode==0:records[2]["accepted_substeps"][0]["dt_s"] = .0005005
            elif mode==1:records[2]["v_next"][0]=.01
            else:records[2]["accepted_substeps_complete"]=False
            with self.assertRaises(ValueError):journal.validate(records)

    def test_contact_reflection_duplicate_and_changed_normal_refused(self):
        contact={"id":1,"joint1":0,"joint2":2,"point_world":[0,0,0],"normal_world":[0,0,1],
                 "contact_frame_row_major":[1,0,0,0,1,0,0,0,1],"impulse_contact":[0,0,.01],
                 "friction":.8,"restitution":0.,"penetration_m":0.}
        records=fixture();records[1]["accepted_substeps"][0]["contacts"]=[contact]
        journal.validate(records)
        for mode in range(3):
            bad=copy.deepcopy(records);c=bad[1]["accepted_substeps"][0]["contacts"][0]
            if mode==0:c["contact_frame_row_major"][0]=-1
            elif mode==1:bad[1]["accepted_substeps"][0]["contacts"].append(copy.deepcopy(c))
            else:c["normal_world"]=[0,1,0]
            with self.assertRaises(ValueError):journal.validate(bad)

    def test_actual_torque_and_free_motion_oracle_bound(self):
        for mode in range(2):
            records=fixture()
            if mode==0:records[1]["torques_nm"][6]=.01
            else:records[1]["applied_acceleration"][0]=1.
            with self.assertRaises(ValueError):journal.uniform_source_view(records)

    def test_generator_requires_journal_not_the_old_schema(self):
        records=fixture();records[0]["schema_version"]=2
        _,geometry=old_pairing.fixture()
        with self.assertRaises(ValueError):pairing.generate(records,geometry)


def integration(capture):
    import check_native_committed_pairing as checker
    raw=subprocess.check_output([str(capture),"--development-only","--scenario","tripod-stroke",
                                 "--steps","1000","--dt-us","1000","--accepted-substeps"])
    records=journal.original.load(raw)
    _,geometry=old_pairing.fixture()
    packets,exposures,reference,summary=pairing.generate(records,geometry)
    common={"schema_version":1,"geometry":geometry,"source_window_sha256":"test","contract_sha256":"test",
            "dt_us":1000,"steps":1000,"duration_us":1000000,"delivery_delay_us":2000,
            "raw_and_attitude_period_us":5000,"initial_point_imu_available":False,
            "polar_native_from_sim":[[0,0,-1],[1,0,0],[0,1,0]],"basis_determinant":-1,
            "angular_native_from_sim":"det(C) C omega; rotation C R C^T",
            "smooth_original_sensor_motion_contract_satisfied":False,"native_profile_admitted":False,
            "committed_journal_schema_version":3,"accepted_substep_source_required":True,
            "control_admission":False,"physical_operations":False}
    wrap=lambda kind,rows:[dict(common,kind=kind),*rows,{"kind":"complete","rows":len(rows)}]
    artifacts=[wrap(kind,rows) for kind,rows in zip(("W2_committed_substep_sensor_packets_not_native_admission",
        "W2_committed_substep_exposures_diagnostic_only","W2_committed_substep_reference_never_observer_input"),
        (packets,exposures,reference))]
    contract={"geometry":{k:v for k,v in geometry.items() if k!="gravity_mps2"},
              "errors":{"force_base_error_mps2":.01,"bias_norm_error_mps2":.002}}
    checked=checker.audit(records,*artifacts,contract)
    journal.original.need(checked["committed_journal"]["recovered_outer_steps"]>0,
                          "integration source did not exercise recovery")
    return {"kind":"committed_substep_pairing_integration_not_qualification","pairing":summary,
            "independent":checked,"control_admission":False,"physical_operations":False}


if __name__=="__main__":
    if len(sys.argv)==3 and sys.argv[1]=="--capture":
        print(json.dumps(integration(Path(sys.argv[2]).resolve()),allow_nan=False))
    else:unittest.main()
