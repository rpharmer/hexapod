#!/usr/bin/env python3
"""Held-out orchestration contracts: no sampler or hardware invocation."""
import copy
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock
from types import SimpleNamespace

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import run_relative_navigation_holdout as H


def fixture(request):
    missing=[i for i in range(7,13) if i<=request["steps"] and request["profile"]=="missing"]
    return dict(schema_version=1,case="original_stochastic_fixture_description",steps=request["steps"],seed=request["seed"],
        profile=request["profile"],sampling_performed=False,truth_used_to_select_kernel=False,
        packet_ids=H.T.expected_packet_ids(request["profile"],request["steps"]),exogenous_missing_ids=missing,
        declared_arrivals=[dict(packet_id=i,start_us=1000000+max(i-2,0)*20000,end_us=1000000+i*20000,
            arrival_us=1000000+(i+(i%2) if request["profile"]=="missing" else i)*20000,raw_retained=i not in missing) for i in range(1,request["steps"]+1)],
        stimulus_fnv1a64="17",truth_fnv1a64="19",state_names=[str(i) for i in range(15)],final_truth=[0.]*15)


class Contracts(unittest.TestCase):
    def test_predeclared_cohort_and_separate_roots(self):
        smoke,prefix,full=[H.plan(20261018,p) for p in ("smoke","prefix","full")]
        self.assertEqual([r["profile"] for r in full],["drift","drift","missing","missing"])
        self.assertEqual(len({r["seed"] for r in smoke+full}),8)
        self.assertEqual([r["seed"] for r in prefix],[r["seed"] for r in full])
        self.assertEqual(len({r["chain_seed"] for r in smoke+prefix+full}),12)
        self.assertEqual(full,H.plan(20261018,"full"))
        for phase in ("bad",None):
            with self.assertRaises(ValueError):H.plan(0,phase)
            with self.assertRaises(ValueError):H.settings(phase)

    def test_fixed_budgets_not_truth_selected(self):
        self.assertEqual(H.settings("full")["draws"],1024)
        self.assertEqual(H.settings("full")["warmup"],512)
        self.assertEqual(H.settings("prefix")["warmup"],0)
        self.assertEqual(len(H.settings("full")["beta"]),16)
        self.assertEqual(H.settings("smoke")["chains"],2)
        self.assertTrue(all(r["steps"]==16 for r in H.plan(0,"smoke")))

    def test_new_new_audit(self):
        roles=H.study_roles(20261018)
        self.assertGreater(int(H.T.cycle_audit(roles)["minimum_cycle_gap"]),2**32)
        with self.assertRaises(ValueError):H.T.cycle_audit(dict(a=0,b=0))

    def test_old_old_overlap_is_not_new_new_failure(self):
        gap=H.C.SPLITMIX_INCREMENT*(2**40)&H.C.MASK64
        report=H.audit_new_against_history(dict(new=gap,second=2*gap&H.C.MASK64),dict(a=0,b=0))
        self.assertEqual(report["historical_distinct_positions"],1)
        self.assertTrue(report["historical_old_old_independence_not_claimed"])

    def test_new_old_near_and_wrapped_overlap_reject(self):
        for old in (0,H.C.SPLITMIX_INCREMENT,(-H.C.SPLITMIX_INCREMENT)&H.C.MASK64):
            with self.assertRaisesRegex(ValueError,"new/historical"):H.audit_new_against_history(dict(new=0,second=H.C.SPLITMIX_INCREMENT*2**40&H.C.MASK64),dict(old=old))
        with self.assertRaises(ValueError):H.audit_new_against_history(dict(new=0,second=H.C.SPLITMIX_INCREMENT*2**40&H.C.MASK64),{})

    def test_fixture_profiles_preserve_raw_ids_and_arrivals(self):
        for request in H.plan(20261018,"smoke")+H.plan(20261018,"full"):
            raw=fixture(request)
            self.assertEqual(H.validate_fixture(raw,request),raw)
            if request["profile"]=="missing":self.assertNotIn(7,raw["packet_ids"])

    def test_fixture_mutation_rejects(self):
        request=H.plan(20261018,"full")[3];raw=fixture(request)
        for mutate in (lambda r:r.update(seed=1),lambda r:r.update(packet_ids=list(range(1,65))),
            lambda r:r.update(final_truth=[float("nan")]*15),lambda r:r.update(stimulus_fnv1a64="-1"),
            lambda r:r.update(state_names=["x"]*15),lambda r:r["declared_arrivals"][0].update(arrival_us=1),
            lambda r:r.update(sampling_performed=True)):
            bad=copy.deepcopy(raw);mutate(bad)
            with self.assertRaises(ValueError):H.validate_fixture(bad,request)

    def test_all_failed_denominators_and_profile_separation(self):
        requests=H.plan(20261018,"full");outcomes=[dict(id=r["id"],computed=False) for r in requests]
        result=H.aggregate(requests,outcomes,Path("unused"))
        self.assertEqual(result["requested"],4);self.assertEqual(result["computed"],0)
        for profile in result["profiles"].values():
            self.assertEqual(profile["requested_runs"],2)
            self.assertIsNone(profile["groups"][0]["point_estimate_original_statistical_screen_passed"])
            self.assertEqual(profile["groups"][0]["axes"][0]["coverage_including_unavailable_bounds"],[0.,1.])
        self.assertFalse(result["approximate_candidate_comparison"]["available"])
        for bad in (outcomes[:-1],outcomes[:3]+outcomes[:1]):
            with self.assertRaises(ValueError):H.aggregate(requests,bad,Path("unused"))

    def test_historical_manifest_required(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):H.historical_inventory([Path(d)],20261018)

    def test_current_study_manifest_not_false_historical_collision(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);sub=root/"hexapod-heldout-prefix";sub.mkdir()
            H.C.write_json(sub/"manifest.json",dict(campaign_domain=f"{H.DOMAIN}:20261018",requests=H.plan(20261018,"prefix")))
            _,ledger=H.historical_inventory([root],20261018)
            self.assertTrue(ledger["manifests"][0]["intentional_current_study_reuse"])
            self.assertNotIn(str(H.plan(20261018,"full")[0]["seed"]),ledger["old_data_seeds"])

    def test_prefix_binary_cohort_and_cost_are_frozen(self):
        with tempfile.TemporaryDirectory() as d:
            directory=Path(d);binary=directory/"screen-binary";binary.write_bytes(b"frozen")
            manifest=dict(campaign_domain=f"{H.DOMAIN}:20261018",phase="prefix",requests=H.plan(20261018,"prefix"),settings=H.settings("prefix"),binary_sha256=H.C.sha256(binary))
            outcomes=dict(computed=4,outcomes=[dict(id=r["id"],computed=True,wall_s=10.) for r in manifest["requests"]])
            H.C.write_json(directory/"manifest.json",manifest);H.C.write_json(directory/"outcomes.json",outcomes)
            self.assertEqual(H.validate_prefix(directory,20261018,binary)["cost_multiplier"],24)
            for value in (25.,float("nan"),0.):
                bad=copy.deepcopy(outcomes);bad["outcomes"][0]["wall_s"]=value
                if value!=value: # strict JSON writer already refuses this case
                    with self.assertRaises(ValueError):H.C.write_json(directory/"bad.json",bad)
                    continue
                (directory/"outcomes.json").unlink();H.C.write_json(directory/"outcomes.json",bad)
                with self.assertRaises(ValueError):H.validate_prefix(directory,20261018,binary)
            (directory/"outcomes.json").unlink();H.C.write_json(directory/"outcomes.json",outcomes)
            for mutate in (lambda m:m["settings"].update(draws=128),lambda m:m.update(binary_sha256="0"*64),lambda m:m["requests"][0].update(seed=1)):
                bad=copy.deepcopy(manifest);mutate(bad);(directory/"manifest.json").unlink();H.C.write_json(directory/"manifest.json",bad)
                with self.assertRaises(ValueError):H.validate_prefix(directory,20261018,binary)

    def test_preflight_failure_keeps_all_four_and_never_launches_sampler(self):
        with tempfile.TemporaryDirectory() as d:
            directory=Path(d);binary=directory/"binary";binary.write_bytes(b"unused")
            out=directory/"stage"
            def freeze(binary,target,manifest,**kwargs):
                H.C.write_json(target/"manifest.json",manifest)
            def fixture_child(args,**kwargs):
                kwargs["stdout"].write("{}");return SimpleNamespace(returncode=0)
            with mock.patch.object(sys,"argv",["holdout","--binary",str(binary),"--phase","smoke","--output-dir",str(out)]),\
                 mock.patch.object(H,"historical_inventory",return_value=({},dict(manifests=[]))),\
                 mock.patch.object(H,"audit_new_against_history",return_value={}),\
                 mock.patch.object(H.P,"freeze",side_effect=freeze),\
                 mock.patch.object(H.subprocess,"run",side_effect=fixture_child),\
                 mock.patch.object(H.T,"execute") as execute,\
                 mock.patch.object(sys,"stderr"):
                with self.assertRaises(SystemExit) as error:H.main()
                self.assertEqual(error.exception.code,2);execute.assert_not_called()
            outcome=H.C.read_json(out/"outcomes.json")
            self.assertEqual(outcome["requested"],4);self.assertEqual(outcome["computed"],0)
            self.assertTrue(all(o["sampler_not_launched"] for o in outcome["outcomes"]))

    def cost_screen(self,directory):
        binary=directory/"screen-binary";binary.write_bytes(b"frozen")
        requests=H.plan(20261018,"full")
        manifest=dict(phase="implementation-cost-only-whole-replay",settings=H.settings("full"),timeout_s=600,automatic_retries=0,
            binary_sha256=H.C.sha256(binary),requests=requests)
        outcomes=dict(requested=4,computed=4,outcomes=[dict(id=r["id"],computed=True,wall_s=500.) for r in requests])
        H.C.write_json(directory/"manifest.json",manifest);H.C.write_json(directory/"outcomes.json",outcomes)
        for r in requests:
            H.C.write_json(directory/(r["id"]+".fixture.json"),fixture(r));H.C.write_json(directory/(r["id"]+".json"),{})
        return binary,manifest,outcomes

    def test_whole_request_screen_requires_all_four_validated_and_separate_data(self):
        with tempfile.TemporaryDirectory() as d:
            directory=Path(d);binary,_,_=self.cost_screen(directory)
            with mock.patch.object(H,"validate_result") as validate:
                value=H.validate_cost_screen(directory,binary,H.settings("full"),H.plan(20261019,"full"))
                self.assertEqual(validate.call_count,4);self.assertEqual(value["computed"],4)
                self.assertTrue(value["future_runtime_not_guaranteed"])
                with self.assertRaisesRegex(ValueError,"separate"):H.validate_cost_screen(directory,binary,H.settings("full"),H.plan(20261018,"full"))

    def test_whole_request_screen_rejects_incomplete_timeout_or_duplicate_slots(self):
        with tempfile.TemporaryDirectory() as d:
            directory=Path(d);binary,_,outcomes=self.cost_screen(directory)
            for mutate in (lambda o:o.update(computed=3),lambda o:o["outcomes"][0].update(computed=False),
                lambda o:o["outcomes"][0].update(wall_s=600.),lambda o:o["outcomes"][0].update(wall_s=0.),
                lambda o:o["outcomes"].__setitem__(0,o["outcomes"][1])):
                bad=copy.deepcopy(outcomes);mutate(bad);(directory/"outcomes.json").unlink();H.C.write_json(directory/"outcomes.json",bad)
                with self.assertRaises(ValueError):H.validate_cost_screen(directory,binary,H.settings("full"),H.plan(20261019,"full"))

    def test_whole_request_screen_rejects_wrong_binary_settings_profile_or_truncated_budget(self):
        with tempfile.TemporaryDirectory() as d:
            directory=Path(d);binary,manifest,_=self.cost_screen(directory)
            for mutate in (lambda m:m.update(binary_sha256="0"*64),lambda m:m["settings"].update(warmup=0),
                lambda m:m.update(phase="prefix"),lambda m:m.update(timeout_s=900),lambda m:m.update(automatic_retries=1),
                lambda m:m["requests"][0].update(profile="missing"),lambda m:m["requests"][1].update(seed=m["requests"][0]["seed"]),
                lambda m:m["requests"][1].update(chain_seed=m["requests"][0]["chain_seed"])):
                bad=copy.deepcopy(manifest);mutate(bad);(directory/"manifest.json").unlink();H.C.write_json(directory/"manifest.json",bad)
                with self.assertRaises(ValueError):H.validate_cost_screen(directory,binary,H.settings("full"),H.plan(20261019,"full"))

    def test_full_cli_cannot_launch_with_prefix_only(self):
        with tempfile.TemporaryDirectory() as d:
            directory=Path(d);binary=directory/"binary";binary.write_bytes(b"frozen")
            with mock.patch.object(sys,"argv",["holdout","--binary",str(binary),"--phase","full","--prefix-dir",str(directory),"--output-dir",str(directory/"new")]),\
                 mock.patch.object(H.T,"execute") as execute,mock.patch.object(sys,"stderr"):
                with self.assertRaises(SystemExit) as error:H.main()
                self.assertEqual(error.exception.code,2);execute.assert_not_called()
            self.assertFalse((directory/"new").exists())


if __name__=="__main__":unittest.main()
