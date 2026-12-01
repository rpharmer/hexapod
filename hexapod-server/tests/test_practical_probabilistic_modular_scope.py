import copy
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"hexapod-server/tools"))
import practical_probabilistic_qualification as q
from check_practical_probabilistic_trial import canonical_hash


class ModularScopeTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.manifest=q.make_manifest("modular-unit-smoke-not-evaluation",Path(self.temp.name)/"new",q.TILT_ONLY_PROFILE)

    def results(self):
        return [{"manifest_sha256":self.manifest["manifest_sha256"],"specification":s,"status":"scored",
                 "metrics":{"checks_pass":True,"coverage":{"height":False,"velocity":False,"tilt":True}}} for s in self.manifest["trials"]]

    def test_output_specific_admission_is_explicit_and_never_claims_combined_pass(self):
        report=q.aggregate(self.manifest,self.results(),True)
        self.assertEqual(report["required_outputs"],["tilt"])
        self.assertTrue(report["tilt_component_pass"])
        self.assertFalse(report["height_velocity_component_pass"])
        self.assertEqual(report["reused_height_velocity_certificate"],q.EXPECTED_TILT_ONLY_SCOPE["reused_height_velocity_certificate"])
        for regime in report["regimes"]:
            self.assertEqual(regime["auxiliary_coverage"]["height"]["successes"],0)
            self.assertEqual(regime["auxiliary_coverage"]["velocity"]["successes"],0)
        for key in ("joint_package_admission","software_qualified","uncertainty_qualified","tilt_qualified","hardware_qualified","control_authority"):
            self.assertIs(report[key],False)

    def test_new_height_velocity_integrity_accuracy_or_availability_miss_still_blocks(self):
        results=self.results();results[0]["metrics"]["checks_pass"]=False
        self.assertFalse(q.aggregate(self.manifest,results,True)["tilt_component_pass"])
        results[0]["metrics"]["checks_pass"]=True
        regime=results[0]["specification"]["regime"]
        for result in [r for r in results if r["specification"]["regime"]==regime][:3]:result["metrics"]["coverage"]["tilt"]=False
        self.assertFalse(q.aggregate(self.manifest,results,True)["tilt_component_pass"])

    def test_reuse_is_rejected_after_model_binary_source_or_certificate_change(self):
        paths=[q.EXPECTED_TILT_ONLY_SCOPE["reused_height_velocity_certificate"],q.CANDIDATE,
               "hexapod-server/tools/support/practical_probabilistic_filter.hpp","hexapod-server/tools/replay_practical_probabilistic_filter.cpp"]
        original=q.sha
        for suffix in paths:
            def altered(path):return "0"*64 if str(path).endswith(suffix) else original(path)
            with self.subTest(path=suffix),patch.object(q,"sha",side_effect=altered),self.assertRaises(ValueError):
                q.validate_scope(q.read_json(ROOT/q.TILT_ONLY_CONTRACT),q.TILT_ONLY_PROFILE)

    def test_a_failed_combined_run_cannot_be_relabelled_as_fresh_modular_data(self):
        old=q.make_manifest("same-launch-name",Path(self.temp.name)/"old",q.TILT_PROFILE)
        old["schema"]=q.profile_info(q.TILT_ONLY_PROFILE)[0]
        old["scope"]=q.profile_info(q.TILT_ONLY_PROFILE)[1]
        old["scope_contract_sha256"]=q.sha(ROOT/q.TILT_ONLY_CONTRACT)
        old["manifest_sha256"]=canonical_hash({k:v for k,v in old.items() if k!="manifest_sha256"})
        with self.assertRaises(ValueError):q.validate_manifest(old,current=False)
        old_seeds={s["seed"] for s in q.specifications("same-launch-name",q.read_json(ROOT/q.CONTRACT),q.TILT_PROFILE)}
        new_seeds={s["seed"] for s in q.specifications("same-launch-name",q.read_json(ROOT/q.CONTRACT),q.TILT_ONLY_PROFILE)}
        self.assertEqual(len(new_seeds),200);self.assertFalse(old_seeds&new_seeds)

    def test_scope_or_reuse_policy_change_requires_another_prospective_contract(self):
        original=q.read_json(ROOT/q.TILT_ONLY_CONTRACT)
        for key,value in (("joint_package_admission",True),("new_data_required",False),("required_outputs",[]),
                          ("reused_height_velocity_certificate_sha256","0"*64),("tilt_region_probability",.999)):
            changed=copy.deepcopy(original);changed[key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):q.validate_scope(changed,q.TILT_ONLY_PROFILE)


if __name__=="__main__":unittest.main()
