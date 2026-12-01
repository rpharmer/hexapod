#!/usr/bin/env python3
"""Offline localization runner contracts; no sampler/hardware invocation."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import run_relative_navigation_prefix_localization as L


def original():return L.H.plan(20261018,"full")


class Contracts(unittest.TestCase):
    def test_fixed_prefix_grid_and_distinct_sampling_roles(self):
        p=L.plan(original())
        self.assertEqual(len(p),12);self.assertEqual({r["steps"] for r in p},{4,8,16})
        self.assertEqual(len({r["chain_seed"] for r in p}),12)
        self.assertEqual({r["seed"] for r in p},{r["seed"] for r in original()})
        self.assertEqual(p,L.plan(original()));self.assertEqual(L.CANARY,"h0-drift-f16")
        self.assertEqual(L.TIMEOUT,120)
        self.assertEqual(L.H.settings("full")["draws"],1024)

    def test_bad_original_histories_rejected(self):
        for mutation in (lambda p:p.pop(),lambda p:p[0].update(id="../escape"),lambda p:p[0].update(profile="missing"),
            lambda p:p[0].update(seed=True),lambda p:p[1].update(seed=p[0]["seed"]),lambda p:p[0].update(steps=16)):
            p=original();mutation(p)
            with self.assertRaises(ValueError):L.plan(p)

    def test_expanded_new_new_and_old_role_separation(self):
        requested=L.plan(original())
        old={"prior:"+k:v for r in original() for k,v in [(r["id"]+":"+n,v) for n,v in L.T.role_seeds(int(r["chain_seed"]),4,16).items()]}
        roles,report=L.role_audit(requested,old)
        self.assertEqual(len(roles),12*4*34);self.assertGreater(int(report["minimum_cycle_gap"]),2**32)
        with self.assertRaises(ValueError):L.role_audit(requested,{"overlap":next(iter(roles.values()))})

    def test_future_inventory_reserves_prefix_roots(self):
        with tempfile.TemporaryDirectory() as temp:
            directory=Path(temp)/"hexapod-prefix-localization-test";directory.mkdir()
            L.C.write_json(directory/"manifest.json",dict(chain_seed="31",seed=17))
            roles,ledger=L.H.historical_inventory([Path(temp)],20261019)
            self.assertIn("31",ledger["conservative_old_sampling_roots"])
            self.assertTrue(any("root:31:temperature" in key for key in roles))

    def test_identity_metadata_strict(self):
        r=original()[0]
        value=dict(schema_version=1,case="stochastic_prefix_bitwise_identity",seed=r["seed"],profile="drift",original_steps=64,
            all_fields_including_noise_mount_signed_zero=True,sampling_performed=False,fingerprint_is_authentication=False,
            prefixes=[dict(steps=n,bitwise_equal=True,identity_words=17,all_field_fnv1a64="19",stimulus_fnv1a64="23") for n in L.FRAMES])
        self.assertEqual(L.validate_identity(value,r),value)
        for mutation in (lambda v:v.update(seed=1),lambda v:v["prefixes"].pop(),
            lambda v:v["prefixes"][0].update(bitwise_equal=False),lambda v:v["prefixes"][0].update(steps=8),
            lambda v:v["prefixes"][0].update(stimulus_fnv1a64="-1")):
            bad=copy.deepcopy(value);mutation(bad)
            with self.assertRaises(ValueError):L.validate_identity(bad,r)

    def test_canary_failure_retains_all_slots_without_launching_others(self):
        requested=L.plan(original())
        with tempfile.TemporaryDirectory() as temp,mock.patch.object(L.T,"execute",return_value=dict(id=L.CANARY,computed=False,timeout=True)) as execute:
            outcomes=L.run_stage(requested,L.H.settings("full"),Path("fake"),Path(temp),2)
            self.assertEqual(execute.call_count,1);self.assertEqual(len(outcomes),12)
            self.assertEqual(sum(r.get("not_started",False) for r in outcomes),11)
            self.assertTrue(all(not r["computed"] for r in outcomes))

    def test_canary_success_launches_each_slot_once(self):
        requested=L.plan(original())
        def child(r,*args):return dict(id=r["id"],computed=True)
        with tempfile.TemporaryDirectory() as temp,mock.patch.object(L.T,"execute",side_effect=child) as execute:
            outcomes=L.run_stage(requested,L.H.settings("full"),Path("fake"),Path(temp),2)
            self.assertEqual(execute.call_count,12);self.assertEqual(execute.call_args_list[0].args[0]["id"],L.CANARY)
            self.assertEqual({r["id"] for r in outcomes},{r["id"] for r in requested})

    def test_all_failed_reference_candidate_denominators(self):
        requested=L.plan(original());outcomes=[dict(id=r["id"],computed=False) for r in requested]
        candidates=[dict(id=r["id"]+"-"+u,reference_id=r["id"],update=u,completed=False,available=False) for r in requested for u in L.UPDATES]
        result=L.aggregate(requested,outcomes,candidates)
        self.assertEqual((result["requested"],result["computed"],result["candidate_requested"],result["candidate_available"]),(12,0,24,0))
        with self.assertRaises(ValueError):L.aggregate(requested,outcomes[:-1],candidates)
        with self.assertRaises(ValueError):L.aggregate(requested,outcomes,candidates[:-1])

    def candidate_case(self,available=True):
        request=L.plan(original())[0]
        reference=dict(stimulus_fnv1a64="17",packet_ids=[1,2,3,4])
        raw=dict(case="matched_law_candidate_screen",seed=request["seed"],profile=request["profile"],steps=4,**reference,
            confidence_qualified=False,control_qualified=False,deadline_qualified=False,
            candidate=dict(computed=available,failure=None if available else dict(reason="fenced"),comparison=dict(axes=[
                dict(name=str(i),mean_difference_over_reference_SD=0.,candidate_cdf_at_truth=.6,reference_cdf_at_truth=.5,
                    quantiles=[dict(difference_over_reference_SD=0.) for _ in range(3)]) for i in range(15)])))
        return request,reference,raw

    def execute_candidate(self,raw):
        request,reference,_=self.candidate_case()
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp);L.C.write_json(path/(request["id"]+".json"),reference)
            def child(*args,**kwargs):kwargs["stdout"].write(json.dumps(raw));return SimpleNamespace(returncode=0)
            with mock.patch.object(L.subprocess,"run",side_effect=child):return L.candidate(request,L.UPDATES[0],Path("fake"),path)

    def test_candidate_unavailable_is_not_zero_accuracy(self):
        _,_,raw=self.candidate_case(False);out=self.execute_candidate(raw)
        self.assertTrue(out["completed"]);self.assertFalse(out["available"]);self.assertNotIn("effects",out)

    def test_candidate_invalid_data_and_authority_do_not_remain_completed(self):
        for key,value in (("seed",0),("packet_ids",[1]),("confidence_qualified",True)):
            _,_,raw=self.candidate_case();raw[key]=value;out=self.execute_candidate(raw)
            self.assertFalse(out["completed"]);self.assertFalse(out["available"])

    def test_zero_reference_variance_is_explicitly_unscorable(self):
        _,_,raw=self.candidate_case();raw["candidate"]["comparison"]["axes"][0]["mean_difference_over_reference_SD"]=None
        out=self.execute_candidate(raw)
        self.assertTrue(out["completed"]);self.assertEqual(out["effects"]["scorable_mean_axes"],14)
        self.assertEqual(out["effects"]["unscorable_mean_axes"],["0"])


if __name__=="__main__":unittest.main()
