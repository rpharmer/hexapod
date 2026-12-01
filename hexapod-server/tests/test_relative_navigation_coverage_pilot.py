#!/usr/bin/env python3
"""Software-only tests of the fixed-denominator pilot runner and reports."""
import copy
import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile
import unittest

SPEC = importlib.util.spec_from_file_location("coverage_pilot", Path(__file__).resolve().parents[1]/"tools/run_relative_navigation_coverage_pilot.py")
PILOT = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(PILOT)
SETTINGS = dict(steps=4, draws=64, warmup=32, pilot_draws=64, pilot_warmup=32)


def metric():
    return dict(batch_mean_mc_se_diagnostic=.01, classical_split_rhat=1.01,
                split_rhat_finite=True, constant_estimator=False)


def data(request):
    seeds = PILOT.expanded_rng_seeds(int(request["chain_seed"]))
    axes = [dict(name=str(i), truth=0., lower_025=-1., upper_975=1., covered=True,
                 cdf_left=.5, cdf_right=.5, pit_uniform=.25, randomized_pit=.5,
                 left_metric=metric(), right_metric=metric(), pit_metric=metric(),
                 tail_screen_diagnostic="inside_3_batch_SE") for i in range(15)]
    return dict(schema_version=5, profile=request["profile"], seed=request["seed"],
                input_scheme=request["scheme"], chain_seed_override=request["chain_seed"],
                steps=4, chains=4, draws_per_chain=64, warmup_per_chain=32,
                input_pcn_step=.8, node_update_period=8, collapsed_label_updates=4,
                collapsed_label_width=1, input_moves_per_scan=1,
                computed=True, failures=[], mixing_qualified=False, confidence_qualified=False,
                control_qualified=False, deadline_qualified=False, importance_weights=False,
                hypothesis_pruning=False, stimulus_fnv1a64="12345",
                pilot_control_not_applied=request["scheme"] == "global",
                input_metric_pilot=dict(draws_per_chain=64, warmup_per_chain=32, samples=256,
                                        input_data_fnv1a64="54321", pilot_mean=[0],
                                        proposal_metric_standard_input_coordinates=[[1]],
                                        audit=[dict(sampling_rng_seed=seeds["pilot_sampling"][c], initial_rng_seed=seeds["pilot_initial"][c]) for c in range(4)]),
                state_names=[str(i) for i in range(15)],
                audit=[dict(retained=64, input_attempts=96, sampling_rng_seed=seeds["sampling"][c], initial_rng_seed=seeds["initial"][c]) for c in range(4)],
                coverage_diagnostic=dict(computed=True, MC_error_or_coverage_qualified=False,
                                         axes=axes, joint_bonferroni_covered=True),
                **{key: [metric()] for key in ("mean_diagnostics", "node_diagnostics", "label_diagnostics", "cdf_diagnostics")})


def outcomes(requested):
    return [dict(request=r, status="computed", data=data(r)) for r in requested]


class PilotContracts(unittest.TestCase):
    def setUp(self):
        self.requested = PILOT.requests([("drift", 5), ("missing", 7)], 2, 11)

    def test_declared_plan_and_independent_seeds(self):
        self.assertEqual(len(self.requested), 8)
        for h in range(2):
            for repeat in range(2):
                group = [r for r in self.requested if r["history"] == h and r["repeat"] == repeat]
                self.assertEqual(group[0]["chain_seed"], group[1]["chain_seed"])
        seeds = {r["chain_seed"] for r in self.requested}
        self.assertEqual(len(seeds), 4)
        for histories, repeats, base in (([("drift", 1), ("missing", 1)], 2, 3),
                                          ([("bad", 1)], 2, 3), ([], 2, 3),
                                          ([("drift", 1)], 4, 3), ([("drift", 1)], 2, 2**64)):
            with self.assertRaises(ValueError):
                PILOT.requests(histories, repeats, base)

    def test_valid_and_invalid_output(self):
        r = self.requested[0]
        self.assertTrue(PILOT.validate(data(r), r, SETTINGS)["computed"])
        changes = [("seed", 999), ("chain_seed_override", "999"), ("computed", False),
                   ("failures", [1]), ("draws_per_chain", 32), ("confidence_qualified", True),
                   ("pilot_control_not_applied", False), ("audit", [])]
        for key, value in changes:
            d = data(r); d[key] = value
            with self.assertRaises(ValueError, msg=key):
                PILOT.validate(d, r, SETTINGS)
        for key, value in (("truth", float("nan")), ("cdf_left", -.1), ("covered", False),
                           ("randomized_pit", .9), ("name", "wrong")):
            d = data(r); d["coverage_diagnostic"]["axes"][0][key] = value
            with self.assertRaises(ValueError, msg=key):
                PILOT.validate(d, r, SETTINGS)

    def test_missing_results_never_shrink_denominator(self):
        o = outcomes(self.requested)
        o[0] = dict(request=self.requested[0], status="unavailable", reason="timeout")
        result = PILOT.aggregate(self.requested, o)
        self.assertEqual(result["requested_runs"], 8)
        self.assertEqual(result["computed_runs"], 7)
        self.assertEqual(result["generated_histories"], 2)
        self.assertFalse(result["coverage_or_mixing_or_physical_or_deadline_qualified"])
        group = next(g for g in result["groups"] if g["scheme"] == "global" and g["repeat"] == 0)
        self.assertEqual(group["axes"][0]["requested_histories"], 2)
        self.assertEqual(group["axes"][0]["coverage_including_unavailable_bounds"], [.5, 1])
        self.assertTrue(any(not c["available"] for c in result["comparisons"]))
        for invalid in (o[:-1], o+[o[0]]):
            with self.assertRaises(ValueError):
                PILOT.aggregate(self.requested, invalid)

    def test_repeat_and_method_flips_and_shared_randomizer(self):
        o = outcomes(self.requested)
        o[1]["data"]["coverage_diagnostic"]["axes"][0].update(covered=False, lower_025=1.)
        result = PILOT.aggregate(self.requested, o)
        flips = [c for c in result["comparisons"] if c.get("coverage_flip_axes")]
        self.assertEqual(len(flips), 2)  # one method and one independent repeat
        paired = next(c for c in flips if c["comparison"] == "paired_methods")
        self.assertTrue(paired["identical_pilot"])
        self.assertFalse(paired["combined_SE_assumes_independence"])
        wrong = copy.deepcopy(o[1])
        wrong["data"]["coverage_diagnostic"]["axes"][0]["pit_uniform"] = .75
        self.assertFalse(PILOT.compare(o[0], wrong, "paired_methods")["available"])
        wrong = copy.deepcopy(o[1]);wrong["data"]["input_metric_pilot"]["input_data_fnv1a64"] = "123"
        self.assertFalse(PILOT.compare(o[0], wrong, "paired_methods")["identical_pilot"])

    def test_zero_mc_error_not_infinite_confidence(self):
        a, b = outcomes(self.requested)[:2]
        for o in (a, b):
            o["data"]["coverage_diagnostic"]["axes"][0]["pit_metric"]["batch_mean_mc_se_diagnostic"] = 0
        b["data"]["coverage_diagnostic"]["axes"][0]["randomized_pit"] = .9
        row = PILOT.compare(a, b, "paired_methods")["axes"][0]
        self.assertIsNone(row["pit_delta_in_combined_batch_SE"])
        self.assertTrue(row["zero_MC_error_does_not_certify_equality"])
        json.dumps(row, allow_nan=False)

    def test_strict_json_and_exclusive_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"sample.json"
            PILOT.write_json(path, dict(value=1))
            self.assertEqual(PILOT.read_json(path), dict(value=1))
            with self.assertRaises(FileExistsError):
                PILOT.write_json(path, {})
            for text in ('{"a":1,"a":2}', '{"a":NaN}', '{"a":Infinity}', '{"a":1e999}'):
                other = Path(directory)/str(len(text))
                other.write_text(text)
                with self.assertRaises(ValueError):
                    PILOT.read_json(other)

    def test_cohort_ranges_and_method_choices(self):
        histories = PILOT.history_list(count=128, seed=990901, profile="drift")
        self.assertEqual(histories[0], ("drift", 990901))
        self.assertEqual(histories[-1], ("drift", 991028))
        r = PILOT.requests(histories, 1, 881911, ("global",))
        self.assertEqual(len(r), 128)
        self.assertEqual({x["scheme"] for x in r}, {"global"})
        self.assertEqual(len(PILOT.history_list()), 4)
        for args in (dict(count=129, seed=1, profile="drift"),
                     dict(count=4, seed=2**64-2, profile="drift"),
                     dict(count=4, seed=1), dict(seed=1),
                     dict(count=4, seed=1, profile="drift", explicit="drift:3")):
            with self.assertRaises(ValueError):
                PILOT.history_list(**args)
        for schemes in ((), ("bad",), ("global", "global")):
            with self.assertRaises(ValueError):
                PILOT.requests(histories, 1, 881911, schemes)

    def test_original_statistics_independent_binomial_and_KS(self):
        import math
        for n in range(1, 10):
            for k in range(n+1):
                exact = sum(math.comb(n, j)*.95**j*.05**(n-j) for j in range(k+1))
                self.assertAlmostEqual(PILOT.binomial_lower(k, n), exact, places=13)
        self.assertAlmostEqual(PILOT.pit_ks([.125, .375, .625, .875]), .125)
        self.assertEqual(PILOT.pit_ks([0, 0]), 1.)
        self.assertIsNone(PILOT.pit_ks([]))
        self.assertAlmostEqual(PILOT.binomial_lower(0, 128)/(1-.95)**128, 1., places=12)
        for k, n in ((0, 0), (2, 1), (-1, 1)):
            with self.assertRaises(ValueError):
                PILOT.binomial_lower(k, n)

    def test_old_repeat_stride_reuses_three_chains(self):
        old = PILOT.requests([("drift", 990901)], 2, 881911, ("global",))
        old[0]["chain_seed"] = "881911"
        old[1]["chain_seed"] = str(881911+31263)
        a = set(PILOT.expanded_rng_seeds(881911)["sampling"])
        b = set(PILOT.expanded_rng_seeds(881911+31263)["sampling"])
        self.assertEqual(len(a & b), 3)
        with self.assertRaisesRegex(ValueError, "overlapping RNG streams"):
            PILOT.audit_seed_plan(old)
        # Distinct seeds can also address overlapping positions on SplitMix's
        # cycle; checking string uniqueness alone would miss a one-bit shift.
        shifted = copy.deepcopy(old)
        shifted[1]["chain_seed"] = str((881911+PILOT.SPLITMIX_INCREMENT)&PILOT.MASK64)
        with self.assertRaisesRegex(ValueError, "overlapping RNG streams"):
            PILOT.audit_seed_plan(shifted)

    def test_new_expanded_roles_nonoverlapping_and_reported_seeds_checked(self):
        r = PILOT.requests(PILOT.history_list(count=128, seed=990901, profile="drift"), 3, 881911)
        audit = PILOT.audit_seed_plan(r)
        self.assertEqual(audit["unique_reserved_streams"], 128*(4+3*16))
        self.assertGreaterEqual(int(audit["minimum_cycle_gap"]), 2**32)
        self.assertEqual(r, PILOT.requests(PILOT.history_list(count=128, seed=990901, profile="drift"), 3, 881911))
        d = data(self.requested[0]);d["audit"][0]["sampling_rng_seed"] = "1"
        with self.assertRaisesRegex(ValueError, "RNG seed mismatch"):
            PILOT.validate(d, self.requested[0], SETTINGS)
        d = data(self.requested[0]);d["input_metric_pilot"]["audit"][0]["initial_rng_seed"] = "1"
        with self.assertRaisesRegex(ValueError, "RNG seed mismatch"):
            PILOT.validate(d, self.requested[0], SETTINGS)

    def test_single_method_cohort_screen_not_qualification(self):
        r = PILOT.requests(PILOT.history_list(count=128, seed=990901, profile="drift"), 1, 23, ("global",))
        o = outcomes(r)
        for i, item in enumerate(o):
            value = (i+.5)/128
            for axis in item["data"]["coverage_diagnostic"]["axes"]:
                axis.update(randomized_pit=value, covered=.025 <= value <= .975)
        report = PILOT.aggregate(r, o)
        group = report["groups"][0]
        self.assertEqual(len(report["groups"]), 1)
        self.assertEqual(report["comparisons"], [])
        self.assertTrue(group["point_estimate_original_statistical_screen_passed"])
        self.assertFalse(group["MC_error_and_coverage_qualified"])
        self.assertEqual(group["original_checks"], 31*3*2)
        self.assertEqual(group["axes"][0]["point_estimate_covered"], 122)
        o[0] = dict(request=r[0], status="unavailable", reason="timeout")
        group = PILOT.aggregate(r, o)["groups"][0]
        self.assertFalse(group["point_estimate_original_statistical_screen_passed"])
        self.assertEqual(group["requested_histories"], 128)
        small = PILOT.aggregate(self.requested, outcomes(self.requested))
        self.assertTrue(all(g["point_estimate_original_statistical_screen_passed"] is None for g in small["groups"]))

    def test_timeout_is_recorded_as_unavailable(self):
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory)/"sampler"
            binary.write_bytes(b"not executed")
            with patch.object(PILOT.subprocess, "run", side_effect=subprocess.TimeoutExpired("sampler", 1)):
                o = PILOT.execute(self.requested[0], SETTINGS, binary, PILOT.sha256(binary), Path(directory), 1)
            self.assertEqual(o["status"], "unavailable")
            self.assertIn("timed out", o["reason"])
            self.assertNotIn("data", PILOT.public_outcome(o))


if __name__ == "__main__":
    unittest.main()
