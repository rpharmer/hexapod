import copy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"hexapod-server/tools"))
import study_practical_interval_imu as study

CANDIDATE=Path(sys.argv.pop(1)).resolve() if len(sys.argv)>1 else ROOT/"hexapod-server/build-tests/replay_practical_interval_imu"


def trace(path):
    rows=[{"kind":"C5_plant_truth_not_native_packets","dt_us":5000,"schema_version":1,"imu_sampling_revision":1,"point_velocity_frame":"body"}]
    old=None
    for k in range(101):
        t=.005*k;r=.02*math.sin(t);p=.01*math.cos(t);y=.1*math.sin(.5*t)
        rd=.02*math.cos(t);pd=-.01*math.sin(t);yd=.05*math.cos(.5*t)
        velocity=[.04*math.sin(3*t),.02*math.cos(2*t),.004*math.cos(2*t)]
        acceleration=[(a-b)/.005 for a,b in zip(velocity,old)] if old else [0.,0.,0.]
        acceleration[2]+=9.81;R=study.rotation([r,p,y])
        force=[sum(R[j][i]*acceleration[j] for j in range(3)) for i in range(3)]
        gyro=[rd-yd*math.sin(p),pd*math.cos(r)+yd*math.sin(r)*math.cos(p),-pd*math.sin(r)+yd*math.cos(r)*math.cos(p)]
        rows.append({"time_us":1000000+k*5000,"sequence":k+20,"imu_valid":True,
                     "imu_acceleration_operator":"physics_world_mean_endpoint_body_at_com","imu_integration_interval_s":.005,
                     "position_world_m":[.04*(1-math.cos(3*t))/3,.01*math.sin(2*t),.14+.002*math.sin(2*t)],
                     "velocity_world_mps":velocity,"rpy_rad":[r,p,y],"gyro_body_radps":gyro,"specific_force_body_mps2":force,
                     "measurement_window":k>=60,"fault":0,"mode":3})
        old=velocity
    path.write_text("\n".join(json.dumps(row,allow_nan=False) for row in rows)+"\n")


class IntervalStudyTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup);self.root=Path(self.temp.name)
        self.trace=self.root/"trace.jsonl";trace(self.trace);self.bundle=self.root/"bundle"
        self.manifest=study.generate(self.trace,self.bundle,9.81)

    def run_candidate(self,inputs=None,extra=()):
        result=subprocess.run([str(CANDIDATE),str(inputs or self.bundle/"inputs.json")]+list(extra),text=True,capture_output=True,timeout=10)
        return result,[json.loads(s) for s in result.stdout.splitlines()]

    def test_real_replay_model_profile_and_conservation_are_explicit(self):
        self.assertTrue(self.manifest["imu_interval_conservation_pass"])
        self.assertLess(self.manifest["max_bridge_dv_conservation_error_mps"],1e-12)
        self.assertLess(self.manifest["max_source_quadrature_difference_rad"],1e-8)
        self.assertFalse(self.manifest["unresolved_native_trajectory_qualified"])
        self.assertFalse(self.manifest["position_moment_discrepancy_is_a_measurement"])
        self.assertLess(self.manifest["max_unmeasured_position_moment_discrepancy_m"],1e-8)
        inputs=study.read_json(self.bundle/"inputs.json")
        self.assertEqual(inputs["events"][0]["acquired_start_us"],inputs["events"][0]["acquired_end_us"])
        packet=next(e for e in inputs["events"] if e["kind"]=="imu" and e["sequence"]==2)
        self.assertEqual(packet["acquired_end_us"]-packet["acquired_start_us"],5000)
        completed,rows=self.run_candidate();self.assertEqual(completed.returncode,0,completed.stderr)
        refs=study.read_json(self.bundle/"references.json");report=study.score(rows,refs)
        self.assertTrue(report["development_pass"],report)
        self.assertTrue(all(row["estimate_us"]==row["query_us"] for row in rows if "estimate_us" in row))
        self.assertFalse(report["statistical_coverage_scored"])

    def test_refs_are_not_candidate_inputs_and_cannot_change_its_mean(self):
        first,a=self.run_candidate();self.assertEqual(first.returncode,0,first.stderr)
        refs=study.read_json(self.bundle/"references.json")
        for r in refs:r["height_m"]+=1
        (self.bundle/"references.json").write_text(json.dumps(refs))
        second,b=self.run_candidate();self.assertEqual(second.returncode,0,second.stderr)
        self.assertEqual([r.get("mean_h_vx_vy") for r in a],[r.get("mean_h_vx_vy") for r in b])
        self.assertFalse(study.score(b,refs)["development_gates"]["height_rmse_10mm"])
        with self.assertRaisesRegex(ValueError,"checksum"):study.compare(self.bundle,CANDIDATE,self.root/"comparison")

    def test_same_time_delivery_order_does_not_change_results(self):
        inputs=study.read_json(self.bundle/"inputs.json");groups={}
        for event in inputs["events"]:groups.setdefault(event["delivered_us"],[]).append(event)
        inputs["events"]=[e for group in groups.values() for e in reversed(group)]
        changed=self.root/"reordered.json";study.write(changed,inputs)
        a,original=self.run_candidate();b,reordered=self.run_candidate(changed)
        self.assertEqual(a.returncode,0,a.stderr);self.assertEqual(b.returncode,0,b.stderr)
        self.assertEqual([r.get("mean_h_vx_vy") for r in original],[r.get("mean_h_vx_vy") for r in reordered])
        self.assertEqual([r.get("covariance_h_vx_vy") for r in original],[r.get("covariance_h_vx_vy") for r in reordered])

    def test_point_profile_or_false_point_intervals_are_rejected(self):
        source=study.read_json(self.bundle/"inputs.json")
        for variant in range(4):
            data=copy.deepcopy(source)
            if variant==0:data["profile_id"]="declared_point_imu_integrated_flow_range_v1"
            elif variant==1:
                for e in data["events"]:
                    if e["kind"]=="imu":e["acquired_start_us"]=e["acquired_end_us"]
            elif variant==2:data["references"]=[{"height_m":.14}]
            else:data["model"]["white"][0][0]=-1
            path=self.root/f"bad-{variant}.json";study.write(path,data)
            result,_=self.run_candidate(path);self.assertEqual(result.returncode,2,result.stdout)

    def test_unknown_impulse_or_bad_identity_cannot_be_a_new_measurement(self):
        source=study.read_json(self.bundle/"inputs.json")
        for variant in range(3):
            data=copy.deepcopy(source)
            if variant==0:data["events"][3]["sequence"]+=1
            elif variant==1:data["events"][3]["delivered_us"]-=1
            else:
                duplicate=copy.deepcopy(data["events"][3]);duplicate["values"][0]+=.1
                data["events"].insert(4,duplicate)
            path=self.root/f"identity-{variant}.json";study.write(path,data)
            result,_=self.run_candidate(path);self.assertEqual(result.returncode,2,result.stdout)

    def test_capture_inconsistency_and_overwrite_fail_closed(self):
        with self.assertRaises(ValueError):study.generate(self.trace,self.bundle,9.81)
        rows=[json.loads(s) for s in self.trace.read_text().splitlines()]
        rows[20]["velocity_world_mps"][0]+=.1
        altered=self.root/"inconsistent.jsonl";altered.write_text("\n".join(json.dumps(r) for r in rows))
        other=self.root/"other";manifest=study.generate(altered,other,9.81)
        self.assertFalse(manifest["imu_interval_conservation_pass"])
        with self.assertRaisesRegex(ValueError,"increment"):study.compare(other,CANDIDATE,self.root/"comparison")
        result=study.compare(self.bundle,CANDIDATE,self.root/"good-comparison")
        self.assertEqual(result["decision"],"development_only_not_admission")
        with self.assertRaises(ValueError):study.compare(self.bundle,CANDIDATE,self.root/"good-comparison")
        for report in result["reports"].values():
            for flag in study.FLAGS:self.assertIs(report[flag],False)

    def test_noise_draws_are_reproducible_and_never_modify_scoring_truth(self):
        for regime in ("nominal","twice_variance_range","persistent_shared_errors"):
            a=self.root/(regime+"-a");b=self.root/(regime+"-b")
            first=study.generate(self.trace,a,9.81,regime,29);second=study.generate(self.trace,b,9.81,regime,29)
            self.assertEqual(first["inputs_sha256"],second["inputs_sha256"])
            self.assertEqual(first["references_sha256"],self.manifest["references_sha256"])
            self.assertNotEqual(first["inputs_sha256"],self.manifest["inputs_sha256"])
            self.assertTrue(first["conservation_audit_before_added_noise"])
            completed,rows=self.run_candidate(a/"inputs.json");self.assertEqual(completed.returncode,0,completed.stderr)
            score=study.score(rows,study.read_json(a/"references.json"))
            self.assertFalse(score["tick_coverage_is_independent_trajectory_evidence"])
            self.assertTrue(all(0<=v<=1 for v in score["diagnostic_correlated_tick_coverage"].values()))
        with self.assertRaises(ValueError):study.generate(self.trace,self.root/"bad-seed",9.81,"nominal",None)

    def test_wrong_or_unknown_typed_operator_is_rejected_even_when_stationary(self):
        rows=[json.loads(s) for s in self.trace.read_text().splitlines()]
        for n in range(3):
            bad=copy.deepcopy(rows)
            if n==0:bad[1]["imu_acceleration_operator"]="gravity_only_proxy"
            elif n==1:bad[1]["imu_integration_interval_s"]*=2
            else:del bad[1]["imu_acceleration_operator"]
            path=self.root/f"operator-{n}.jsonl";path.write_text("\n".join(json.dumps(r) for r in bad))
            with self.assertRaisesRegex(ValueError,"operator"):study.generate(path,self.root/f"operator-bundle-{n}",9.81)

    def test_nonzero_initial_heading_rotates_inputs_and_truth_together(self):
        rows=[json.loads(s) for s in self.trace.read_text().splitlines()];yaw=.8;c,s=math.cos(yaw),math.sin(yaw)
        for state in rows[1:]:
            px,py,pz=state["position_world_m"];vx,vy,vz=state["velocity_world_mps"]
            state["position_world_m"]=[c*px-s*py+2,s*px+c*py-3,pz]
            state["velocity_world_mps"]=[c*vx-s*vy,s*vx+c*vy,vz];state["rpy_rad"][2]+=yaw
        other=self.root/"rotated-trace.jsonl";other.write_text("\n".join(json.dumps(r) for r in rows))
        bundle=self.root/"rotated-bundle";metadata=study.generate(other,bundle,9.81)
        self.assertAlmostEqual(metadata["world_from_local_yaw_rad"],yaw)
        a=study.read_json(self.bundle/"inputs.json");b=study.read_json(bundle/"inputs.json")
        for left,right in zip(a["events"],b["events"]):
            for x,y in zip(left["values"],right["values"]):self.assertAlmostEqual(x,y,places=12)
        refs=study.read_json(self.bundle/"references.json");rotated=study.read_json(bundle/"references.json")
        for left,right in zip(refs,rotated):
            for x,y in zip(left["velocity_xy_mps"],right["velocity_xy_mps"]):self.assertAlmostEqual(x,y,places=12)
        result,output=self.run_candidate(bundle/"inputs.json");self.assertEqual(result.returncode,0,result.stderr)
        self.assertTrue(study.score(output,rotated)["development_pass"])


if __name__=="__main__":unittest.main()
