import copy
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"hexapod-server/tools"))
from check_practical_probabilistic_trial import canonical_hash, load_bundle, causal_messages
from generate_practical_probabilistic_trial import make_trial
import audit_native_point_alias as alias
from audit_practical_probabilistic_contract import CONTRACT, read_json
from run_practical_probabilistic_development import candidate_json, write
import practical_probabilistic_qualification as q


def rehash(manifest):
    manifest["manifest_sha256"] = canonical_hash({k: v for k, v in manifest.items() if k != "manifest_sha256"})


class QualificationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.directory = Path(cls.temp.name)/"campaign"
        cls.manifest = q.make_manifest("harness-unit-smoke-not-evaluation", cls.directory)
        cls.spec = next(s for s in cls.manifest["trials"] if s["regime"] == "nominal" and s["scenario"] == "changing_velocity" and s["motion_variant"] == "tilt_turn")
        cls.trial = cls.directory/"trials"/cls.spec["trial_key"]
        cls.receipt = q.execute_trial(cls.manifest, cls.spec, cls.trial)
        if cls.receipt["status"] != "scored":
            raise AssertionError(cls.receipt)
        cls.bundle = load_bundle(cls.trial/"inputs", read_json(ROOT/CONTRACT))
        cls.rows = [candidate_json(line) for line in (cls.trial/"replay/candidate.jsonl").read_text().splitlines()]
        write(cls.directory/"run.json", {"manifest_sha256": cls.manifest["manifest_sha256"], "control_authority": False})

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_manifest_balances_noise_motion_and_time_before_execution(self):
        q.validate_manifest(self.manifest)
        specs = self.manifest["trials"]
        self.assertEqual(len(specs), 200)
        self.assertEqual(len({s["seed"] for s in specs}), 200)
        self.assertEqual(sorted(Counter(s["regime"] for s in specs).values()), [66, 67, 67])
        self.assertEqual(set(Counter((s["regime"], s["scenario"], s["motion_variant"]) for s in specs).values()), {3, 4})
        self.assertEqual(set(Counter(s["time_stratum"] for s in specs).values()), {10})
        self.assertTrue(all(len({s["time_stratum"] for s in specs if s["regime"]==r and (s["motion_variant"],s["scenario"])==case})>=3
                            for r in read_json(ROOT/CONTRACT)["regimes"] for case in q.CASES))
        self.assertTrue(all(3000000 <= s["coverage_query_us"] <= 13000000 for s in specs))
        self.assertEqual(self.manifest["policy"]["execution_workers"], 2)
        self.assertEqual(self.manifest["policy"]["sampling_contract_amendment"]["authority"],"user_2026-11-03_200_total_cap")
        self.assertFalse(self.manifest["control_authority"])

    def test_manifest_rejects_changed_seed_time_denominator_or_authority(self):
        for variant in ("seed", "time", "missing", "policy", "authority", "source", "binary", "missing_source", "scope_hash"):
            m = copy.deepcopy(self.manifest)
            if variant == "seed":m["trials"][0]["seed"] += 1
            elif variant == "time":m["trials"][0]["coverage_query_us"] += 5000
            elif variant == "missing":m["trials"].pop()
            elif variant == "policy":m["policy"]["total_trials"] = 1200
            elif variant == "authority":m["control_authority"] = 0
            elif variant == "source":m["source_sha256"][q.SOURCES[0]] = "0"*64
            elif variant == "missing_source":m["source_sha256"].pop(q.SOURCES[0])
            elif variant == "scope_hash":m["scope_contract_sha256"] = "0"*64
            else:m["candidate"]["sha256"] = "0"*64
            rehash(m)
            with self.subTest(variant=variant), self.assertRaises(ValueError):
                q.validate_manifest(m)

    def test_public_stream_has_no_selected_scoring_time_or_truth(self):
        inputs, refs, _, manifest = self.bundle
        self.assertNotIn("coverage_query_us", inputs)
        self.assertNotIn("scenario", inputs)
        self.assertNotIn("seed", inputs)
        self.assertNotIn("motion_variant", inputs)
        self.assertEqual([r["query_us"] for r in refs if r["coverage_query"]], [self.spec["coverage_query_us"]])
        self.assertEqual(manifest["coverage_query_us"], self.spec["coverage_query_us"])

    def test_historical_full_profile_manifests_cannot_be_resumed_or_regraded(self):
        for schema in ("practical-probabilistic-b4-statistical-launch-v1", "practical-probabilistic-b4-statistical-launch-v2-200"):
            old=copy.deepcopy(self.manifest);old["schema"]=schema;rehash(old)
            with self.subTest(schema=schema), self.assertRaises(ValueError):q.validate_manifest(old,current=False)

    def test_scope_contract_is_prospective_strict_and_preserves_base(self):
        contract = read_json(ROOT/q.SCOPE_CONTRACT)
        q.validate_scope(contract)
        self.assertEqual(contract["required_outputs"], ["height", "velocity"])
        self.assertEqual(q.sha(ROOT/CONTRACT), contract["base_contract_sha256"])
        self.assertEqual(self.manifest["scope_contract_sha256"], q.sha(ROOT/q.SCOPE_CONTRACT))
        for variant in ("outputs", "model", "authority", "new_data", "sample", "extra"):
            bad = copy.deepcopy(contract)
            if variant == "outputs":bad["required_outputs"].remove("velocity")
            elif variant == "model":bad["retained_model"] = "ignore_attitude_uncertainty"
            elif variant == "authority":bad["control_authority"] = 0
            elif variant == "new_data":bad["new_data_required"] = False
            elif variant == "sample":bad["sampling"]["total_trials"] = 1200
            else:bad["optional_bypass"] = True
            with self.subTest(variant=variant), self.assertRaises(ValueError):q.validate_scope(bad)

    def test_new_seed_domain_does_not_reuse_failed_v2_launch(self):
        # The exposed v2 manifest is historical evidence, not fresh v3 input.
        for spec in self.manifest["trials"]:
            domain = (f"independent-b4-statistical-v2-200/{self.manifest['launch_id']}/"
                      f"{spec['regime']}/{spec['motion_variant']}/{spec['scenario']}/{spec['replicate']}")
            old_seed = int.from_bytes(hashlib.sha256(domain.encode()).digest()[:8], "big") & ((1 << 63)-1)
            self.assertNotEqual(spec["seed"], old_seed)

    def test_same_packet_alias_stays_an_assumption_stress_not_a_nominal_pass(self):
        # Additional 160 ms startup probe, NOT a retiming/regrading of the
        # frozen 162 ms proof (which its existing independent test preserves).
        inputs = make_trial("stationary", "nominal", 20261116, noiseless=True, delivery="ordered")[0]
        inputs["queries_us"] = [t for t in inputs["queries_us"] if t <= inputs["trial_start_us"]+160000]
        payload = "".join(json.dumps(m)+"\n" for m in causal_messages(inputs))
        outputs = []
        for _ in range(2):
            child = subprocess.run([str(ROOT/q.CANDIDATE)], input=payload, text=True, capture_output=True, timeout=10)
            self.assertEqual(child.returncode, 0, child.stderr)
            outputs.append(candidate_json(child.stdout.splitlines()[-1]))
        a, b = [r["estimate"] for r in outputs]
        self.assertEqual(a["mean_h_vx_vy"], b["mean_h_vx_vy"])
        self.assertEqual(a["covariance_h_vx_vy"], b["covariance_h_vx_vy"])
        truths = [float(alias.at(alias.history(sign), 160000)[1]) for sign in (-1, 1)]
        self.assertGreater(abs(truths[1]-truths[0]), .12)
        self.assertTrue(all(abs(v-a["mean_h_vx_vy"][1]) > .06 for v in truths))
        self.assertNotIn("valid", a["status"].values())
        self.assertFalse(outputs[0]["diagnostics"]["control_authority"])

    def test_actual_candidate_is_independently_rescored_from_raw(self):
        receipt = q.verify_receipt(self.manifest, self.spec, self.trial, q.sha(self.trial/"receipt.json"))
        self.assertEqual(receipt["status"], "scored")
        self.assertEqual(receipt["metrics"]["scheduled_queries"], 2401)
        self.assertEqual(receipt["metrics"]["post_startup_queries"], 2001)

    def test_unavailable_selected_query_is_not_coverage_success(self):
        rows = copy.deepcopy(self.rows)
        selected = next(r for r in rows if r["estimate"]["query_us"] == self.spec["coverage_query_us"])
        selected["estimate"]["status"] = {"height": "unavailable", "velocity": "unavailable"}
        selected["auxiliary"]["tilt_status"] = "unavailable"
        result = q.metrics(*self.bundle, rows)
        self.assertEqual(result["coverage"], {"height": False, "velocity": False, "tilt": False})
        self.assertEqual(result["post_startup_queries"], 2001)

    def test_missing_query_cannot_improve_accuracy_or_coverage(self):
        rows = copy.deepcopy(self.rows)
        rows.pop(1500)
        with self.assertRaises(ValueError):q.metrics(*self.bundle, rows)

    def test_wide_covariance_cannot_pass_by_covering_everything(self):
        rows = copy.deepcopy(self.rows)
        selected = next(r for r in rows if r["estimate"]["query_us"] == self.spec["coverage_query_us"])
        selected["auxiliary"]["tilt_covariance_rp"] = [[1., 0.], [0., 1.]]
        selected["auxiliary"]["tilt_status"] = "valid"
        selected["estimate"]["covariance_h_vx_vy"][0][0] = 1.
        selected["estimate"]["status"]["height"] = "valid"
        result = q.metrics(*self.bundle, rows)
        self.assertFalse(result["checks"]["no_integrity_failure"])
        self.assertFalse(result["coverage"]["height"])
        self.assertFalse(result["coverage"]["tilt"])

    def test_auxiliary_tilt_error_is_reported_not_height_velocity_admission(self):
        original = q.metrics(*self.bundle, self.rows)
        rows = copy.deepcopy(self.rows)
        for row in rows:
            if row["auxiliary"]["tilt_rp_rad"] is not None:
                row["auxiliary"]["tilt_rp_rad"][0] += .1
        result = q.metrics(*self.bundle, rows)
        self.assertEqual(result["checks"], original["checks"])
        self.assertFalse(result["auxiliary_checks"]["tilt_accuracy_and_completeness"])
        self.assertFalse(result["coverage"]["tilt"])
        self.assertIs(result["tilt_qualified"], False)

    def test_auxiliary_corruption_and_shared_context_rejection_still_block(self):
        for variant in ("nan", "epoch", "covariance", "rejected_input"):
            rows = copy.deepcopy(self.rows)
            row = rows[1500]
            with self.subTest(variant=variant):
                if variant == "nan":
                    row["auxiliary"]["tilt_rp_rad"][0] = float("nan")
                elif variant == "epoch":row["auxiliary"]["epoch"] += 1
                elif variant == "covariance":row["auxiliary"]["tilt_covariance_rp"][0][0] = -1.
                else:
                    rows[-1]["diagnostics"]["rejected_events"] += 1
                    self.assertFalse(q.metrics(*self.bundle, rows)["checks"]["no_integrity_failure"])
                    continue
                with self.assertRaises(ValueError):q.metrics(*self.bundle, rows)

    def test_exposure_and_late_results_do_not_count_as_current_fresh(self):
        for variant in ("exposure", "late"):
            rows = copy.deepcopy(self.rows)
            for row in rows:
                if variant == "exposure":row["estimate"]["kind"] = "exposure_mean"
                else:row["estimate"]["completed_us"] = row["estimate"]["query_us"]+50001
            result = q.metrics(*self.bundle, rows)
            self.assertFalse(result["checks_pass"])
            self.assertFalse(result["coverage"]["velocity"])

    def test_raw_and_summary_tampering_are_rejected(self):
        artifact = self.trial/"replay/candidate.jsonl"
        original = artifact.read_bytes()
        try:
            artifact.write_bytes(original+b"\n")
            with self.assertRaises(ValueError):q.verify_receipt(self.manifest, self.spec, self.trial)
        finally:artifact.write_bytes(original)
        receipt_path = self.trial/"receipt.json"
        original = receipt_path.read_bytes()
        try:
            bad = json.loads(original)
            bad["metrics"]["coverage"]["height"] = not bad["metrics"]["coverage"]["height"]
            receipt_path.write_text(json.dumps(bad))
            with self.assertRaises(ValueError):q.verify_receipt(self.manifest, self.spec, self.trial)
        finally:receipt_path.write_bytes(original)

    def fake_results(self):
        return [{"manifest_sha256": self.manifest["manifest_sha256"], "specification": s, "status": "scored",
                 "metrics": {"checks_pass": True, "coverage": {k: True for k in ("height", "velocity", "tilt")}}} for s in self.manifest["trials"]]

    def test_aggregation_uses_frozen_200_total_not_correlated_ticks(self):
        result = q.aggregate(self.manifest, [self.receipt], False)
        self.assertFalse(result["statistical_component_pass"])
        self.assertEqual(result["scheduled_trials"], 200)
        self.assertEqual(result["sampling_contract_amendment"]["original_minimum_per_regime"],400)
        self.assertEqual(sorted(r["coverage"]["height"]["scheduled_independent_trials"] for r in result["regimes"]), [66,67,67])
        with self.assertRaises(ValueError):q.aggregate(self.manifest, [self.receipt, self.receipt], False)

    def test_incomplete_failed_or_bad_case_never_qualifies_via_pooled_success(self):
        results = self.fake_results()
        self.assertFalse(q.aggregate(self.manifest, results, False)["statistical_component_pass"])
        self.assertFalse(q.aggregate(self.manifest, results[:-1], True)["statistical_component_pass"])
        results[0]["metrics"]["checks_pass"] = False
        self.assertFalse(q.aggregate(self.manifest, results, True)["statistical_component_pass"])
        results[0]["status"] = "failed";results[0]["metrics"] = None
        report = q.aggregate(self.manifest, results, True)
        self.assertFalse(report["statistical_component_pass"])
        self.assertEqual(sum(r["coverage"]["height"]["successes"] for r in report["regimes"]), 199)

    def test_statistical_pass_never_grants_software_or_hardware_authority(self):
        result = q.aggregate(self.manifest, self.fake_results(), True)
        self.assertTrue(result["statistical_component_pass"])
        for key in ("software_qualified", "uncertainty_qualified", "hardware_qualified", "control_authority"):
            self.assertIs(result[key], False)

    def test_tilt_coverage_does_not_regrade_full_profile_or_grant_tilt_authority(self):
        results = self.fake_results()
        for result in results:
            result["metrics"]["coverage"]["tilt"] = False
            result["metrics"]["auxiliary_checks"] = {"tilt_accuracy_and_completeness": False}
        report = q.aggregate(self.manifest, results, True)
        self.assertTrue(report["height_velocity_component_pass"])
        self.assertFalse(report["full_profile_qualified"])
        self.assertFalse(report["tilt_qualified"])
        for regime in report["regimes"]:
            self.assertEqual(set(regime["coverage"]), {"height", "velocity"})
            self.assertEqual(regime["auxiliary_coverage"]["tilt"]["successes"], 0)
            self.assertEqual(len(regime["auxiliary_failed_checks"]), regime["scheduled_trials"])
        # A velocity coverage failure cannot be hidden by dropping tilt.
        regime = results[0]["specification"]["regime"]
        same = [r for r in results if r["specification"]["regime"] == regime]
        for result in same[:3]:result["metrics"]["coverage"]["velocity"] = False
        self.assertFalse(q.aggregate(self.manifest, results, True)["height_velocity_component_pass"])

    def test_smaller_regime_denominator_keeps_original_confidence_gate(self):
        results=self.fake_results();regime=results[0]["specification"]["regime"]
        same=[r for r in results if r["specification"]["regime"]==regime]
        for r in same[:2]:r["metrics"]["coverage"]["height"]=False
        self.assertTrue(q.aggregate(self.manifest,results,True)["statistical_component_pass"])
        same[2]["metrics"]["coverage"]["height"]=False
        self.assertFalse(q.aggregate(self.manifest,results,True)["statistical_component_pass"])

    def test_partial_disk_run_is_reported_not_admitted(self):
        result = q.score_campaign(self.manifest, self.directory)
        self.assertEqual(result["receipts"], 1)
        self.assertFalse(result["evaluation_complete"])
        self.assertFalse(result["statistical_component_pass"])
        with self.assertRaises(FileExistsError):q.execute_trial(self.manifest, self.spec, self.trial)
        with self.assertRaises(ValueError):q.run_campaign(self.manifest, self.directory.parent/"retry-elsewhere")


if __name__ == "__main__":
    unittest.main()
