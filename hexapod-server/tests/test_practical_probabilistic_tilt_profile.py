import copy
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"hexapod-server/tools"))
import practical_probabilistic_qualification as q
from check_practical_probabilistic_trial import load_bundle, canonical_hash
from run_practical_probabilistic_development import candidate_json, run


class TiltProfileTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.directory = Path(cls.temp.name)/"tilt-campaign"
        cls.manifest = q.make_manifest("tilt99-unit-smoke-not-evaluation", cls.directory, q.TILT_PROFILE)
        cls.spec = next(s for s in cls.manifest["trials"] if s["regime"]=="nominal" and s["motion_variant"]=="tilt_turn" and s["scenario"]=="changing_velocity")
        cls.trial = cls.directory/"trials"/cls.spec["trial_key"]
        cls.receipt = q.execute_trial(cls.manifest, cls.spec, cls.trial)
        if cls.receipt["status"] != "scored":raise AssertionError(cls.receipt)
        cls.bundle = load_bundle(cls.trial/"inputs", q.read_json(ROOT/q.CONTRACT))
        cls.rows = [candidate_json(line) for line in (cls.trial/"replay/candidate.jsonl").read_text().splitlines()]
        run(cls.trial/"inputs", ROOT/q.CANDIDATE, cls.directory/"legacy95")
        cls.old_rows = [candidate_json(line) for line in (cls.directory/"legacy95/candidate.jsonl").read_text().splitlines()]

    @classmethod
    def tearDownClass(cls):cls.temp.cleanup()

    def score(self, rows):return q.metrics(*self.bundle, rows, profile=q.TILT_PROFILE)

    def test_actual_candidate_raw_rescore_and_confidence_metadata(self):
        q.verify_receipt(self.manifest, self.spec, self.trial)
        self.assertEqual(self.manifest["candidate_arguments"], ["--tilt-region-99"])
        self.assertTrue(all(r["auxiliary"]["tilt_region_probability"]==.99 for r in self.rows))
        self.assertIn("tilt_accuracy_and_completeness", self.receipt["metrics"]["checks"])
        self.assertEqual(self.receipt["metrics"]["auxiliary_checks"], {})

    def test_no_state_or_height_velocity_change_between_explicit_profiles(self):
        for old, new in zip(self.old_rows, self.rows):
            for key in ("mean_h_vx_vy", "covariance_h_vx_vy", "estimate_us", "last_range_us"):
                self.assertEqual(old["estimate"][key], new["estimate"][key])
            if old["auxiliary"]["tilt_covariance_rp"] is not None and new["auxiliary"]["tilt_covariance_rp"] is not None:
                self.assertEqual(old["auxiliary"]["tilt_rp_rad"], new["auxiliary"]["tilt_rp_rad"])
                for a,b in zip(old["auxiliary"]["tilt_covariance_rp"], new["auxiliary"]["tilt_covariance_rp"]):
                    for x,y in zip(a,b):self.assertAlmostEqual(x,y,delta=1e-13)

    def test_profiles_cannot_be_mislabelled_or_scored_by_old_contract(self):
        with self.assertRaises(ValueError):q.metrics(*self.bundle, self.rows)
        with self.assertRaises(ValueError):self.score(self.old_rows)
        for variant in ("probability", "threshold", "claim", "missing", "authority"):
            rows=copy.deepcopy(self.rows);row=rows[1500];aux=row["auxiliary"]
            if variant=="probability":aux["tilt_region_probability"]=.95
            elif variant=="threshold":aux["tilt_region_chi2_limit"]=5.99146454710798
            elif variant=="claim":aux["tilt_region_profile"]="certified_99_coverage"
            elif variant=="missing":del aux["tilt_region_probability"]
            else:row["diagnostics"]["control_authority"]=True
            with self.subTest(variant=variant), self.assertRaises(ValueError):self.score(rows)

    def test_freshness_usefulness_and_availability_are_not_relaxed(self):
        for variant in ("late", "wide", "unavailable"):
            rows=copy.deepcopy(self.rows)
            for row in rows:
                if variant=="late":row["estimate"]["completed_us"]=row["estimate"]["query_us"]+50001
                elif variant=="wide" and row["auxiliary"]["tilt_covariance_rp"] is not None:
                    row["auxiliary"]["tilt_covariance_rp"]=[[1.,0.],[0.,1.]]
                    row["auxiliary"]["tilt_status"]="valid"
                else:row["auxiliary"]["tilt_status"]="unavailable"
            with self.subTest(variant=variant):
                result=self.score(rows)
                self.assertFalse(result["checks_pass"])
                self.assertFalse(result["coverage"]["tilt"])

    def test_prospective_scope_and_manifest_are_strict(self):
        scope=q.read_json(ROOT/q.TILT_CONTRACT)
        q.validate_scope(scope,q.TILT_PROFILE)
        for variant in ("probability", "outputs", "authority", "claim"):
            bad=copy.deepcopy(scope)
            if variant=="probability":bad["tilt_region_probability"]=.95
            elif variant=="outputs":bad["required_outputs"].remove("tilt")
            elif variant=="authority":bad["control_authority"]=0
            else:bad["certified_99_coverage_claim"]=True
            with self.subTest(variant=variant), self.assertRaises(ValueError):q.validate_scope(bad,q.TILT_PROFILE)
        for variant in ("arguments", "scope", "schema", "seed"):
            m=copy.deepcopy(self.manifest)
            if variant=="arguments":m["candidate_arguments"]=[]
            elif variant=="scope":m["scope"]=q.SCOPE
            elif variant=="schema":m["schema"]=q.SCHEMA
            else:m["trials"][0]["seed"]+=1
            m["manifest_sha256"]=canonical_hash({k:v for k,v in m.items() if k!="manifest_sha256"})
            with self.subTest(variant=variant), self.assertRaises(ValueError):q.validate_manifest(m,current=False)

    def test_every_regime_requires_tilt_coverage_and_no_authority_is_granted(self):
        results=[{"manifest_sha256":self.manifest["manifest_sha256"],"specification":s,"status":"scored",
                  "metrics":{"checks_pass":True,"coverage":{k:True for k in ("height","velocity","tilt")}}} for s in self.manifest["trials"]]
        report=q.aggregate(self.manifest,results,True)
        self.assertTrue(report["tilt_component_pass"])
        self.assertEqual(report["required_outputs"],["height","velocity","tilt"])
        for key in ("software_qualified","uncertainty_qualified","tilt_qualified","hardware_qualified","control_authority","certified_99_coverage_claim"):
            self.assertIs(report[key],False)
        regime=results[0]["specification"]["regime"]
        for r in [r for r in results if r["specification"]["regime"]==regime][:3]:r["metrics"]["coverage"]["tilt"]=False
        self.assertFalse(q.aggregate(self.manifest,results,True)["tilt_component_pass"])

    def test_unknown_candidate_argument_fails_before_input(self):
        for args in (("--tilt-region-95",),("--tilt-region-99","extra"),("--physical",)):
            child=subprocess.run([str(ROOT/q.CANDIDATE),*args],input="",capture_output=True,text=True,timeout=3)
            self.assertEqual(child.returncode,2)


if __name__=="__main__":unittest.main()
