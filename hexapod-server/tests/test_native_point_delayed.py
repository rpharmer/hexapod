import copy
from fractions import Fraction as F
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
import check_native_point_delayed as check
import audit_native_point_history as history
import check_native_point_history as history_check


def fixture():
    contract = {"flow_count": 2, "packet_count": 2, "retained_flow_count": 8}
    packets = [{}]
    report = {"kind": "declared_point_delayed_replay_not_native_qualification", "schema_version": 1,
              "packets": 2, "available": 2, "history_available": 2, "retained_flow_count": 8, "queries": []}
    for name in ("control_authority", "native_qualified", "truth_read", "physical_input_contract_satisfied", "precise_force_span_observations"):
        report[name] = False
    knots = [{"time_us": t, "velocity": [.1, -.2, 0]} for t in (1000000, 1020000, 1022000, 1040000, 1042000)]
    for seq in (1, 2):
        t = 1000000+20000*seq
        flow = {"role": "flow", "sequence": seq, "acquired_us": t, "arrival_us": t+2000, "earliest_end_us": t, "latest_end_us": t}
        packets.append(flow)
        report["queries"].append({"original_flow": flow, "sequence": seq, "analysis_time_us": t+2000,
            "logical_replay_availability_us": t+2000, "estimate_earliest_us": t, "estimate_latest_us": t,
            "available": True, "current_available": True, "history_available": True, "source_fault": False,
            "history_sequences": list(range(1, seq+1)), "endpoint_velocity_mps": [[.09, .11], [-.21, -.19]],
            "current_velocity_mps": [[-.5, .5], [-.5, .5]], "history_endpoint_velocity_mps": [[.09, .11], [-.21, -.19]]})
    return report, packets, contract, knots


class PointDelayedTests(unittest.TestCase):
    def test_exact_fixed_local_containment(self):
        r = check.audit(*fixture())
        self.assertEqual(r["flow_queries"], 2)
        self.assertFalse(r["containment_misses"])
        self.assertEqual(r["containment_epsilon"], 0)

    def test_no_source_extension_to_last_current_query(self):
        report, packets, contract, knots = fixture()
        r = check.audit(report, packets, contract, knots[:-1])
        self.assertEqual(r["flow_queries"], 2)
        self.assertEqual(r["current_reference_unavailable_sequences"], [2])
        self.assertFalse(r["containment_misses"])

    def test_estimate_time_and_availability_cannot_be_interchanged(self):
        for key in ("analysis_time_us", "logical_replay_availability_us", "estimate_latest_us", "estimate_earliest_us"):
            report, *rest = fixture();report["queries"][0][key] += 1
            with self.assertRaises(ValueError):check.audit(report, *rest)

    def test_missing_queries_or_changed_source_rejected(self):
        for kind in range(4):
            report, packets, contract, knots = copy.deepcopy(fixture())
            if kind == 0:report["queries"].pop()
            if kind == 1:report["queries"][0]["original_flow"]["sequence"] = 99
            if kind == 2:report["queries"][1]["history_sequences"] = [2]
            if kind == 3:report["queries"][0]["source_fault"] = True
            with self.assertRaises(ValueError):check.audit(report, packets, contract, knots)

    def test_scope_cannot_be_promoted(self):
        for name in ("control_authority", "native_qualified", "truth_read", "physical_input_contract_satisfied", "precise_force_span_observations"):
            report, *rest = fixture();report[name] = True
            with self.assertRaises(ValueError):check.audit(report, *rest)

    def test_nonfinite_or_widened_history_rejected(self):
        for value in ([[float("nan"), 1], [-1, 1]], [[-.5, .5], [-.5, .5]]):
            report, *rest = fixture();report["queries"][0]["history_endpoint_velocity_mps"] = value
            with self.assertRaises(ValueError):check.audit(report, *rest)

    def test_source_misses_are_counted_without_an_epsilon(self):
        report, *rest = fixture();report["queries"][0]["endpoint_velocity_mps"][0] = [.10000000000000002, .2]
        report["queries"][0]["history_available"] = False;report["history_available"] = 1
        del report["queries"][0]["history_endpoint_velocity_mps"]
        self.assertEqual(len(check.audit(report, *rest)["containment_misses"]), 1)

    def test_unavailable_payload_cannot_survive(self):
        report, *rest = fixture();report["queries"][0]["available"] = False
        with self.assertRaises(ValueError):check.audit(report, *rest)

    def test_exact_lagrangian_replay_does_not_need_optimal_multipliers(self):
        bounds = [(-2, 3)];rows = [({0: 1}, (1, 1))]
        self.assertEqual(history.exact_bound(bounds, rows, {0: 1}, 1, [1]), 1)
        self.assertEqual(history.exact_bound(bounds, rows, {0: 1}, -1, [-1]), -1)
        self.assertEqual(history.exact_bound(bounds, rows, {0: 1}, 1, [0]), -2)
        with self.assertRaises(ValueError):history.exact_bound(bounds, rows, {0: 1}, 1, [])

    def test_capture_hook_restored_even_if_point_builder_rejects(self):
        original = history.angular.AngularHook
        def fail(context, frames, attitudes, model, forces, cap, factory):
            self.assertEqual(forces, {7: {"raw": [], "projected": []}})
            raise RuntimeError("test builder rejection")
        with patch.object(history.history, "build", fail):
            with self.assertRaises(RuntimeError):history.point_graph({}, [{"sequence": 7}], {}, {}, object)
        self.assertIs(history.angular.AngularHook, original)

    def test_certificate_corruptions_rejected_without_a_numeric_solver(self):
        bounds, rows = [(-2, 3)], [({0: 1}, (1, 1))]
        cert = {"objective": 0, "sign": 1, "row_dual": [1], "exact_lower": ["1", "1"], "bound": 1}
        self.assertEqual(history_check.replay_certificate(bounds, rows, cert), 1)
        for key, value in (("objective", 1), ("objective", True), ("sign", 0), ("row_dual", []),
                           ("row_dual", [float("nan")]), ("exact_lower", ["0", "1"]), ("bound", 1.0000000000000002)):
            bad = copy.deepcopy(cert);bad[key] = value
            with self.assertRaises(ValueError):history_check.replay_certificate(bounds, rows, bad)


if __name__ == "__main__":unittest.main()
