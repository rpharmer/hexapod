import importlib.util
import json
import math
import pathlib
import tempfile
import unittest

spec=importlib.util.spec_from_file_location("motion_audit",pathlib.Path(__file__).parents[1]/"tools/audit_native_motion_trace.py")
audit=importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


class MotionAuditTest(unittest.TestCase):
    def test_frame_inverse(self):
        row={"rpy":[.2,-.15,.4],"position":[0,0,0],"feet":[{"measured":[.04,-.03,.02]}]}
        row["world_velocity"]=audit.world_foot(row,0)
        for got,want in zip(audit.body_velocity(row),row["feet"][0]["measured"]):
            self.assertAlmostEqual(got,want,places=14)

    def test_contact_spells_and_alignment(self):
        rows=[]
        for index in range(400,403):
            foot={"planned_stance":True,"contact":True,"commanded":[0,0,-.14],
                  "planned":[0,0,-.14],"measured":[0,0,-.14],"pre_slew":[0,0,-.14],
                  "applied_commanded":[0,0,-.14],"solver_contact_count":1,"sphere_world_xy_m":[.2,.2],
                  "incoming_contact_tangent_speed_mps":0,"stroke":.01,"used":.005,"tracking":0,"distortion":0}
            rows.append({"index":index,"time_us":index*5000,"applied_command_index":index-2,
                         "request":[.1,0,0],"position":[index*.0005,0,.14],"rpy":[0,0,0],
                         "world_velocity":[.1,0,0],"estimate_height":.14,
                         "governed_yaw":0,"governed_speed":.1,"feet":[dict(foot) for _ in range(6)]})
        with tempfile.TemporaryDirectory() as folder:
            path=pathlib.Path(folder)/"trace.jsonl"
            path.write_text("\n".join(json.dumps(r) for r in rows),encoding="utf-8")
            result=audit.audit(path)
            self.assertEqual(result["command_segments"][0]["stance_near_budget_fraction_by_leg"],[0]*6)
            self.assertAlmostEqual(result["command_segments"][0]["collection_ratio"],1)
            self.assertEqual(len(result["legs"][0]["contact_continuous_spells"]),1)
            self.assertAlmostEqual(result["legs"][0]["contact_continuous_spells"][0]["duration_s"],.01)
            for row in rows:
                row.update(shaped_command_available=True,shaped_linear_mps=[.08,0,0],
                           applied_shaped_linear_mps=[.07,0,0],world_velocity=[.06,0,0])
            path.write_text("\n".join(json.dumps(r) for r in rows),encoding="utf-8")
            budget=audit.audit(path)["command_segments"][0]["aligned_loss_budget_m"]
            self.assertAlmostEqual(budget["command_shaping"],.0003)
            self.assertAlmostEqual(budget["two_frame_pipeline"],.00015)
            self.assertAlmostEqual(budget["plant_tracking"],.00015)
            self.assertAlmostEqual(budget["total"],sum(budget[k] for k in ("command_shaping","two_frame_pipeline","plant_tracking")))
            self.assertFalse(budget["plant_tracking_is_isolated"])
            for row in rows:
                row.update(native_pi_active=True,native_pi_desired_linear_mps=[.12,0,0],
                           native_pi_output_linear_mps=[.10,0,0],applied_native_pi_output_linear_mps=[.09,0,0])
            path.write_text("\n".join(json.dumps(r) for r in rows),encoding="utf-8")
            budget=audit.audit(path)["command_segments"][0]["native_pi_loss_budget_m"]
            self.assertAlmostEqual(budget["pi_correction"],-.0006)
            self.assertAlmostEqual(budget["pi_limiting"],.0003)
            self.assertAlmostEqual(budget["planner_and_plant_response"],.00045)
            self.assertAlmostEqual(budget["total"],sum(budget[k] for k in ("command_shaping","pi_correction","pi_limiting","two_frame_pipeline","planner_and_plant_response")))
            for row in rows:
                row.update(request=[0,0,-.4],shaped_angular_radps=[0,0,-.3],
                           applied_shaped_angular_radps=[0,0,-.25],raw_angular_rate_radps=[0,0,-.2],
                           reasons=(1<<1)|(1<<4),native_slow_timing_active=True,native_slow_timing_yaw_radps=-.33)
                row["feet"][1]["used"]=row["feet"][1]["stroke"]
            path.write_text("\n".join(json.dumps(r) for r in rows),encoding="utf-8")
            budget=audit.audit(path)["command_segments"][0]["body_rate_loss_budget_rad"]
            self.assertAlmostEqual(budget["command_shaping"],.0015)
            self.assertAlmostEqual(budget["two_frame_pipeline"],.00075)
            self.assertAlmostEqual(budget["plant_tracking"],.00075)
            self.assertAlmostEqual(budget["total"],sum(budget[k] for k in ("command_shaping","two_frame_pipeline","plant_tracking")))
            reasons=audit.audit(path)["command_segments"][0]["governor_reason_fractions"]
            self.assertEqual(audit.audit(path)["command_segments"][0]["stance_near_budget_fraction_by_leg"],[0,1,0,0,0,0])
            self.assertEqual(reasons["low_support_margin"],1)
            self.assertEqual(reasons["low_fusion_trust"],1)
            self.assertEqual(reasons["high_tilt"],0)
            self.assertEqual(audit.audit(path)["command_segments"][0]["native_slow_timing_active_fraction"],1)
            self.assertAlmostEqual(audit.audit(path)["command_segments"][0]["native_slow_timing_yaw_mean_radps"],-.33)
            rows[1]["applied_command_index"]+=1
            path.write_text("\n".join(json.dumps(r) for r in rows),encoding="utf-8")
            with self.assertRaisesRegex(ValueError,"two-frame"):
                audit.audit(path)
            rows[1]["time_us"]=rows[0]["time_us"]
            path.write_text("\n".join(json.dumps(r) for r in rows),encoding="utf-8")
            with self.assertRaisesRegex(ValueError,"nonchronological"):
                audit.audit(path)


if __name__=="__main__":
    unittest.main()
