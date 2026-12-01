#!/usr/bin/env python3
"""Temperature-screen orchestration contracts, not model/coverage calculations."""
import copy
import json
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
SPEC = importlib.util.spec_from_file_location("temperature", Path(__file__).resolve().parents[1]/"tools/run_relative_navigation_temperature_bridge.py")
T = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(T)
SETTINGS = dict(chains=2, warmup=16, draws=64, beta=[1., .5, .125, 0.], smoke=True)


def fixture(request):
    root = int(request["chain_seed"])
    data = dict(schema_version=1, case="original_mixture_power_temperature_bridge", computed=True,
                seed=request["seed"], steps=request["steps"], profile="drift", chain_seed_override=request["chain_seed"],
                chains=2, warmup_per_chain=16, draws_per_chain=64, slice_max_trials_per_scan=256,
                node_update_period=8, exchanges_enabled=request["exchanges"], temperature_ladder=SETTINGS["beta"],
                cold_only_posterior_samples=True, ladder_frozen_before_sampling=True, auxiliary_gaussian_dimension=0,
                failures=[], audit=[], temperature_traces=[], packet_ids=list(range(1, 5)), mean=[0.]*15,
                covariance=[[float(i == j) for j in range(15)] for i in range(15)],
                mean_diagnostics=[dict(classical_split_rhat=1.1)]*15, cdf_diagnostics=[dict(classical_split_rhat=1.2)]*15)
    for flag in ["mixing_qualified", "confidence_qualified", "control_qualified", "deadline_qualified", "importance_weights", "hypothesis_pruning"]:
        data[flag] = False
    roles = T.role_seeds(root, 2, 4)
    roles.update({"data:"+name: seed for name, seed in T.data_roles(request["seed"]).items()})
    data["stream_audit"] = T.cycle_audit(roles)
    for c in range(2):
        data["audit"].append(dict(chain=c, retained=64, scans=80, failures=0,
            swap_rng_seed=str(T.role_seed(root, c, 64)), cold_output_rng_seed=str(T.role_seed(root, c, 65)),
            swap_attempts=[40 if request["exchanges"] else 0]*3, swap_accepts=[0]*3,
            walker_round_trips=[0]*4, warmup_swap_accepts=[0]*3, warmup_walker_round_trips=[0]*4, target_evaluations=1000,
            replicas=[dict(replica=r, beta=SETTINGS["beta"][r], scans=80,
                           sampling_rng_seed=str(T.role_seed(root, c, r)), initial_rng_seed=str(T.role_seed(root, c, 32+r))) for r in range(4)]))
        data["temperature_traces"].append(dict(chain=c, rows=[dict(iteration=i, retained=i >= 16,
            walker_by_replica=list(range(4)), node_by_replica=[0]*4, cold_node=0, cold_state=[0.]*15,
            untempered_log_likelihood_by_replica=[-3.]*4, cold_fault_probability=[.1]*4, cold_labels="0") for i in range(80)]))
    return data


class Contracts(unittest.TestCase):
    def test_missing_fixture_packet_ids_and_launch_profile(self):
        self.assertEqual(T.expected_packet_ids("missing",4),[1,2,3,4])
        self.assertEqual(T.expected_packet_ids("missing",16),[1,2,3,4,5,6,13,14,15,16])
        self.assertEqual(len(T.expected_packet_ids("missing",64)),58)
        for profile,steps in [("bad",16),("missing",True),("drift",3),("drift",65)]:
            with self.assertRaises(ValueError):T.expected_packet_ids(profile,steps)
        request=dict(T.request_plan(20261018,True,"collapsed")[0],profile="missing",steps=16)
        raw=self.collapsed_fixture(request);raw.update(profile="missing",packet_ids=T.expected_packet_ids("missing",16))
        settings=dict(SETTINGS,bridge="collapsed")
        self.assertTrue(T.validate(raw,request,settings)["computed"])
        for ids in [list(range(1,11)),list(range(1,17)),[1,2,3,4,5,6,7,14,15,16]]:
            bad=copy.deepcopy(raw);bad["packet_ids"]=ids
            with self.assertRaises(ValueError):T.validate(bad,request,settings)
        calls=[]
        def child(args,**kwargs):
            calls.append(args);kwargs["stdout"].write(json.dumps(raw));return SimpleNamespace(returncode=0)
        with tempfile.TemporaryDirectory() as directory,mock.patch.object(T.subprocess,"run",side_effect=child):
            self.assertTrue(T.execute(request,settings,Path("sampler"),Path(directory),60)["computed"])
        self.assertEqual(calls[0][calls[0].index("--profile")+1],"missing")
        request=dict(request,profile="drift");raw["profile"]="drift";raw["packet_ids"]=T.expected_packet_ids("drift",16)
        with tempfile.TemporaryDirectory() as directory,mock.patch.object(T.subprocess,"run",side_effect=child):
            self.assertTrue(T.execute(request,settings,Path("sampler"),Path(directory),60)["computed"])
        self.assertNotIn("--profile",calls[1]) # Original default argv stays unchanged.

    @staticmethod
    def collapsed_fixture(request):
        raw = fixture(request)
        raw.update(case="original_collapsed_evidence_temperature_bridge", input_pcn_step=.8,
                   collapsed_label_updates=4, collapsed_label_width=1, input_dimension=2,
                   motion_covariance_retained_analytically=True, augmented_hot_label_refresh=False,
                   within_motion_conditional_at_cold_beta_only=True,
                   fault_label_semantics="posterior_mask_occupancy_not_full_motion_conditional_responsibilities",
                   temperature_target="pi(node)*phi(original_inputs)*p(labels|node)*Z_labels^beta*original_input_domain_indicator")
        del raw["slice_max_trials_per_scan"], raw["auxiliary_gaussian_dimension"]
        for audit in raw["audit"]:
            audit["unused_reserved_output_rng_seed"] = audit.pop("cold_output_rng_seed")
        for chain in raw["temperature_traces"]:
            for row in chain["rows"]:
                row["untempered_log_evidence_by_replica"] = row.pop("untempered_log_likelihood_by_replica")
                del row["cold_fault_probability"]
                row.update(labels_by_replica=["0"]*4, cold_input_innovations=[0., 0.],
                           cold_motion_covariance=[[float(a == b) for b in range(6)] for a in range(6)])
        return raw

    def test_collapsed_roots_and_historical_separation(self):
        plan = T.request_plan(20261018, bridge="collapsed")
        self.assertNotEqual(plan[0]["chain_seed"], T.request_plan(20261018)[0]["chain_seed"])
        report = T.audit_plan(plan, dict(chains=4, beta=list(range(16)), bridge="collapsed"))
        self.assertGreaterEqual(int(report["minimum_cycle_gap"]), 2**32)
        self.assertIn("collapsed-temperature", report["root_algorithm"])
        with self.assertRaises(ValueError):
            T.request_plan(0, bridge="unknown")

    def test_joint_collapsed_width_and_exact_work(self):
        request = T.request_plan(20261018, True, "collapsed")[0]
        raw = self.collapsed_fixture(request)
        settings = dict(SETTINGS, bridge="collapsed", fault_width=4)
        raw.update(collapsed_label_width=4,
            collapsed_fault_block_schedule="four_consecutive_canonical_ID_labels_by_scan; rotate_partition_each_ID_sweep; complete_2^k_heatbath; no_residual_selection")
        for audit in raw["audit"]:
            for cell in audit["replicas"]:
                cell.update(label_block_attempts=80, label_block_candidates=80*16)
        self.assertTrue(T.validate(raw, request, settings)["computed"])
        for field, value in [("label_block_attempts", 79), ("label_block_candidates", 80*15)]:
            bad = copy.deepcopy(raw);bad["audit"][0]["replicas"][0][field] = value
            with self.assertRaises(ValueError):
                T.validate(bad, request, settings)
        for value in (0, 2, True, "4"):
            with self.assertRaises(ValueError):
                T.validate(raw, request, dict(settings, fault_width=value))
        with self.assertRaises(ValueError):
            T.validate(raw, request, dict(settings, bridge="mixture"))
        with self.assertRaises(ValueError):
            T.validate(raw, request, dict(settings, fault_width=1))

    def test_joint_runner_roots_and_completed_campaign_reservations(self):
        joint = T.request_plan(20261018, bridge="collapsed", fault_width=4)
        original = T.request_plan(20261018, bridge="collapsed")
        self.assertNotEqual(joint[0]["chain_seed"], original[0]["chain_seed"])
        self.assertEqual(joint[0]["chain_seed"], joint[1]["chain_seed"])
        self.assertNotEqual(joint[0]["chain_seed"], joint[2]["chain_seed"])
        settings = dict(chains=4, beta=list(range(16)), bridge="collapsed", fault_width=4)
        audit = T.audit_plan(joint, settings)
        self.assertGreaterEqual(int(audit["minimum_cycle_gap"]), 2**32)
        self.assertIn("block-temperature", audit["root_algorithm"])
        self.assertEqual(len(T.completed_fault_block_roles()), 8*4*(16+16+2))
        for bridge, width in [("mixture", 4), ("collapsed", 2), ("collapsed", True)]:
            with self.assertRaises(ValueError):
                T.request_plan(20261018, bridge=bridge, fault_width=width)

    def test_context_control_and_marginal_are_explicit_and_cold_only(self):
        original = T.request_plan(20261018, True, "collapsed", 4)
        control = T.request_plan(20261018, True, "collapsed", 4, "fixed")
        marginal = T.request_plan(20261018, True, "collapsed", 4, "marginal")
        self.assertEqual(control, marginal)
        self.assertNotEqual(control[0]["chain_seed"], original[0]["chain_seed"])
        self.assertGreaterEqual(int(T.audit_plan(control, dict(SETTINGS, bridge="collapsed", fault_width=4, context_move="fixed"))["minimum_cycle_gap"]), 2**32)
        for mode in ("fixed", "marginal"):
            request = control[0];raw = self.collapsed_fixture(request)
            raw.update(collapsed_label_width=4, collapsed_context_move=mode, context_move_site="cold_only",
                context_move_refresh="selected_input_before_node_even_after_input_rejection",
                collapsed_fault_block_schedule="four_consecutive_canonical_ID_labels_by_scan; rotate_partition_each_ID_sweep; complete_2^k_heatbath; no_residual_selection")
            for audit in raw["audit"]:
                for r,cell in enumerate(audit["replicas"]):
                    cell.update(label_block_attempts=80, label_block_candidates=80*16,
                        context_attempts=80 if r==0 else 0,context_accepts=20 if r==0 else 0,
                        context_domain_rejections=0,context_assignments=80*32 if r==0 else 0,
                        context_refreshes=80 if r==0 else 0,context_label_changes=40 if r==0 else 0)
            settings=dict(SETTINGS,bridge="collapsed",fault_width=4,context_move=mode)
            self.assertTrue(T.validate(raw,request,settings)["computed"])
            for replica,key,value in [(0,"context_refreshes",79),(1,"context_attempts",1),(0,"context_assignments",80*16),(0,"context_accepts",81)]:
                bad=copy.deepcopy(raw);bad["audit"][0]["replicas"][replica][key]=value
                with self.assertRaises(ValueError):T.validate(bad,request,settings)
            bad=copy.deepcopy(raw);bad["context_move_site"]="all_sites"
            with self.assertRaises(ValueError):T.validate(bad,request,settings)
        for bridge,width,mode in [("mixture",4,"fixed"),("collapsed",1,"marginal"),("collapsed",4,"unknown")]:
            with self.assertRaises(ValueError):T.request_plan(20261018,bridge=bridge,fault_width=width,context_move=mode)

    def test_context_slice_exact_work_and_separate_roots(self):
        control=T.request_plan(20261018,True,"collapsed",4,"fixed-slice")
        self.assertEqual(control,T.request_plan(20261018,True,"collapsed",4,"marginal-slice"))
        self.assertNotEqual(control[0]["chain_seed"],T.request_plan(20261018,True,"collapsed",4,"fixed")[0]["chain_seed"])
        self.assertGreaterEqual(int(T.audit_plan(control,dict(SETTINGS,bridge="collapsed",fault_width=4,context_move="fixed-slice"))["minimum_cycle_gap"]),2**32)
        for mode in ("fixed-slice","marginal-slice"):
            request=control[0];raw=self.collapsed_fixture(request)
            raw.update(collapsed_label_width=4,collapsed_context_move=mode,context_move_site="cold_only",
                context_move_refresh="selected_input_before_node_even_after_input_rejection",input_pcn_step=None,
                context_input_kernel="original_whitened_elliptical_slice",context_slice_trial_limit=256,
                collapsed_fault_block_schedule="four_consecutive_canonical_ID_labels_by_scan; rotate_partition_each_ID_sweep; complete_2^k_heatbath; no_residual_selection")
            for audit in raw["audit"]:
                for r,cell in enumerate(audit["replicas"]):
                    cell.update(label_block_attempts=80,label_block_candidates=1280,
                        context_attempts=80 if r==0 else 0,context_accepts=80 if r==0 else 0,
                        context_domain_rejections=100 if r==0 else 0,context_assignments=16*(80+240-100) if r==0 else 0,
                        context_refreshes=80 if r==0 else 0,context_label_changes=40 if r==0 else 0,context_slice_trials=240 if r==0 else 0)
            settings=dict(SETTINGS,bridge="collapsed",fault_width=4,context_move=mode)
            self.assertTrue(T.validate(raw,request,settings)["computed"])
            for replica,key,value in [(0,"context_slice_trials",79),(0,"context_slice_trials",256*80+1),(0,"context_slice_trials",True),
                    (0,"context_domain_rejections",161),(0,"context_accepts",79),(0,"context_assignments",16*(80+240)),
                    (1,"context_slice_trials",1),(0,"context_refreshes",79)]:
                bad=copy.deepcopy(raw);bad["audit"][0]["replicas"][replica][key]=value
                with self.assertRaises(ValueError):T.validate(bad,request,settings)

            for key,value in [("context_slice_trial_limit",257),("input_pcn_step",.8),("context_input_kernel","pcn")]:
                bad=copy.deepcopy(raw);bad[key]=value
                with self.assertRaises(ValueError):T.validate(bad,request,settings)

    def test_context_slice_repeat_roles_reserved(self):
        roles=T.completed_context_roles()
        for history in (0,1):
            self.assertEqual(len([name for name in roles if name.startswith(f"hexapod-collapsed-context-slice-repeat-v1:20261018:{history}:")]),4*34)
        self.assertGreaterEqual(int(T.cycle_audit(roles)["minimum_cycle_gap"]),2**32)

    def test_collapsed_on_off_validated_separately(self):
        settings = dict(SETTINGS, bridge="collapsed")
        for request in T.request_plan(20261018, True, "collapsed"):
            self.assertTrue(T.validate(self.collapsed_fixture(request), request, settings)["computed"])
            with self.assertRaises(ValueError):
                T.validate(self.collapsed_fixture(request), request, SETTINGS)

    def test_collapsed_target_and_covariance_fail_closed(self):
        request = T.request_plan(20261018, True, "collapsed")[0]
        for field, value in [("augmented_hot_label_refresh", True), ("motion_covariance_retained_analytically", False),
                             ("temperature_target", "L_mix^beta"), ("collapsed_label_updates", 0)]:
            raw = self.collapsed_fixture(request);raw[field] = value
            with self.assertRaises(ValueError):
                T.validate(raw, request, dict(SETTINGS, bridge="collapsed"))
        for field, value in [("labels_by_replica", ["1", "0", "0", "0"]), ("cold_input_innovations", [0.]),
                             ("cold_motion_covariance", [[float("nan")]*6]*6), ("cold_motion_covariance", [[-1.]*6]*6)]:
            raw = self.collapsed_fixture(request);raw["temperature_traces"][0]["rows"][0][field] = value
            with self.assertRaises(ValueError):
                T.validate(raw, request, dict(SETTINGS, bridge="collapsed"))

    def test_plan_pairing_and_denominator(self):
        plan = T.request_plan(20261018)
        self.assertEqual(len(plan), 4)
        self.assertEqual([r["steps"] for r in plan], [16, 16, 64, 64])
        self.assertEqual(plan[0]["chain_seed"], plan[1]["chain_seed"])
        self.assertNotEqual(plan[0]["chain_seed"], plan[2]["chain_seed"])
        report = T.audit_plan(plan, dict(chains=4, beta=list(range(16))))
        self.assertGreaterEqual(int(report["minimum_cycle_gap"]), 2**32)

    def test_role_known_vector_and_wrap(self):
        self.assertEqual(T.role_seed(0, 0, 0), 0xe220a8397b1dcdaf)
        self.assertNotEqual(T.role_seed(2**64-1, 7, 65), T.role_seed(0, 7, 65))
        self.assertEqual(len(set(T.role_seeds(20261018, 8, 32).values())), 8*66)
        for args in [(-1, 0, 0), (2**64, 0, 0), (0, 8, 0), (0, 0, 66)]:
            with self.assertRaises(ValueError):
                T.role_seed(*args)

    def test_cycle_collisions_and_adjacent_states(self):
        for seeds in [dict(a=0, b=0), dict(a=0, b=T.SPLITMIX_INCREMENT), dict(a=0, b=(-T.SPLITMIX_INCREMENT)&T.MASK64)]:
            with self.assertRaises(ValueError):
                T.cycle_audit(seeds)

    def test_paired_identity_mismatch_rejects(self):
        plan = T.request_plan(20261018, True)
        plan[1]["chain_seed"] = "0"
        with self.assertRaises(ValueError):
            T.audit_plan(plan, SETTINGS)

    def test_valid_enabled_and_disabled_outputs(self):
        for request in T.request_plan(20261018, True):
            result = T.validate(fixture(request), request, SETTINGS)
            self.assertTrue(result["computed"])
            self.assertEqual(result["round_trips"], 0)  # availability is NOT mixing

    def test_mismatches_and_missing_trace_reject(self):
        request = T.request_plan(20261018, True)[0]
        for key, value in [("computed", False), ("chains", 3), ("exchanges_enabled", False),
                           ("mixing_qualified", True), ("auxiliary_gaussian_dimension", 1),
                           ("packet_ids", [1, 1, 2, 3]), ("failures", [{"reason": "budget"}])]:
            raw = fixture(request);raw[key] = value
            with self.assertRaises(ValueError):
                T.validate(raw, request, SETTINGS)
        raw = fixture(request);raw["temperature_traces"][0]["rows"].pop()
        with self.assertRaises(ValueError):
            T.validate(raw, request, SETTINGS)

    def test_actual_seed_and_swap_budget_reject(self):
        request = T.request_plan(20261018, True)[0]
        for mode in [0, 1, 2]:
            raw = fixture(request)
            if mode == 0:
                raw["audit"][0]["replicas"][0]["sampling_rng_seed"] = "0"
            elif mode == 1:
                raw["audit"][0]["swap_attempts"][0] -= 1
            else:
                raw["stream_audit"]["minimum_cycle_gap"] = "0"
            with self.assertRaises(ValueError):
                T.validate(raw, request, SETTINGS)

    def test_nonfinite_diagnostic_not_silently_zero(self):
        request = T.request_plan(20261018, True)[0];raw = fixture(request)
        raw["mean_diagnostics"][0] = dict(classical_split_rhat=None)
        result = T.validate(raw, request, SETTINGS)
        self.assertIsNone(result["maximum_mean_rhat"])
        self.assertEqual(result["nonfinite_rhat_diagnostics"], 1)

    def test_counters_recomputed_from_walkers(self):
        request = T.request_plan(20261018, True)[0]
        for field, value in [("swap_accepts", [1, 0, 0]), ("walker_round_trips", [1, 0, 0, 0]), ("warmup_swap_accepts", [1, 0, 0])]:
            raw = fixture(request);raw["audit"][0][field] = value
            with self.assertRaises(ValueError):
                T.validate(raw, request, SETTINGS)

    def test_negative_label_and_nonfinite_state_reject(self):
        request = T.request_plan(20261018, True)[0]
        for field, value in [("cold_labels", "-1"), ("cold_fault_probability", [1.1]*4), ("cold_state", [float("nan")]*15)]:
            raw = fixture(request);raw["temperature_traces"][0]["rows"][0][field] = value
            with self.assertRaises(ValueError):
                T.validate(raw, request, SETTINGS)

    def test_launch_failure_kept(self):
        with tempfile.TemporaryDirectory() as temp:
            request = T.request_plan(20261018, True)[0]
            result = T.execute(request, SETTINGS, Path(temp)/"missing", Path(temp), 1)
            self.assertFalse(result["computed"])
            self.assertIn("launch_error", result)
            self.assertTrue((Path(temp)/(request["id"]+".json")).exists())


if __name__ == "__main__":
    unittest.main()
