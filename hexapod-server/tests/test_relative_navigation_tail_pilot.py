#!/usr/bin/env python3
import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
import run_relative_navigation_tail_pilot as P
import test_relative_navigation_temperature_bridge as BASE


def records():
    return [dict(history=h, floor=f, computed=True, retained_edge_counts=[(128, 10 if f==10 else 40 if f==14 else 20)]*60)
            for h in (0,1) for f in P.FLOORS]


class Contracts(unittest.TestCase):
    def test_fixed_denominators_targets_and_pairing(self):
        pilot, sample = P.plans(20261018)
        self.assertEqual(len(pilot), 6);self.assertEqual(len(sample), 4)
        self.assertEqual([r["steps"] for r in sample], [16,16,64,64])
        self.assertEqual(sample[0]["chain_seed"], sample[1]["chain_seed"])
        self.assertNotEqual(sample[0]["chain_seed"], pilot[0]["chain_seed"])
        self.assertNotEqual(P.plans(20261018, True)[0][0]["chain_seed"], pilot[0]["chain_seed"])
        audit = P.stream_audit(20261018, False, 4)
        self.assertGreaterEqual(int(audit["minimum_cycle_gap"]), 2**32)
        future = P.stream_audit(20261019, False, 4)
        self.assertGreater(future["streams"], audit["streams"])
        self.assertGreaterEqual(int(future["minimum_cycle_gap"]), 2**32)

    def test_ladders_keep_sixteen_sites_and_both_endpoints(self):
        for floor in P.FLOORS:
            beta = P.ladder(floor)
            self.assertEqual(len(beta), 16);self.assertEqual(beta[0], 1);self.assertEqual(beta[-1], 0)
            self.assertEqual(beta[-2], 2**(-floor))
            self.assertTrue(all(a>b for a,b in zip(beta,beta[1:])))
        with self.assertRaises(ValueError):P.ladder(7)

    def test_all_pilot_slots_and_failures_required(self):
        with self.assertRaises(ValueError):P.choose(records()[:-1])
        duplicate = records();duplicate[-1] = copy.deepcopy(duplicate[0])
        with self.assertRaises(ValueError):P.choose(duplicate)
        failed = records();failed[-1]["computed"] = False
        self.assertFalse(P.choose(failed)["selected"])

    def test_worst_individual_edge_not_pooled_average(self):
        rows = records();best = P.choose(rows)
        self.assertEqual(best["floor"], 14);self.assertFalse(best["pilot_states_reused"])
        for row in rows:
            if row["floor"] == 14:row["retained_edge_counts"][0] = (128, 1)
        self.assertEqual(P.choose(rows)["floor"], 18)
        self.assertEqual(P.choose(list(reversed(rows))), P.choose(rows))

    def test_disconnected_pilot_blocks_sampling(self):
        rows = records()
        for row in rows:row["retained_edge_counts"][0] = (128, 0)
        self.assertFalse(P.choose(rows)["selected"])
        for a,b in [(0,0),(1,0),(129,128),(-1,128),(True,128)]:
            with self.assertRaises(ValueError):P.wilson_lower(a,b)

    def test_no_truth_or_posterior_selection(self):
        rows = records();before = P.choose(rows)
        for i,row in enumerate(rows):row.update(truth_error=10**i, rhat=100-i, fault_probability=i*.1)
        self.assertEqual(P.choose(rows), before)

    def test_custom_ladder_schema_and_fixed_budgets(self):
        request = P.T.request_plan(20261018, True, "collapsed")[0]
        settings = dict(BASE.SETTINGS, bridge="collapsed", custom_ladder=True)
        raw = BASE.Contracts.collapsed_fixture(request)
        self.assertTrue(P.T.validate(raw, request, settings)["computed"])
        self.assertEqual(P.settings(False, True, P.ladder(10))["draws"], 256)
        self.assertEqual(P.settings(False, False, P.ladder(10))["warmup"], 512)


if __name__ == "__main__":unittest.main()
