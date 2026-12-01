import copy
import importlib.util
from pathlib import Path
import sys
import unittest

TOOLS = Path(__file__).resolve().parents[1]/"tools";sys.path.insert(0, str(TOOLS))
SPEC = importlib.util.spec_from_file_location("delivery", TOOLS/"verify_practical_software_delivery.py")
verify = importlib.util.module_from_spec(SPEC);SPEC.loader.exec_module(verify)


class Delivery(unittest.TestCase):
    def test_ambiguous_or_nonfinite_json_is_rejected(self):
        for raw in ('{"x":1,"x":2}', '{"x":NaN}', '{"x":1e309}'):
            with self.assertRaises(ValueError):verify.strict_json(raw)
    def test_unsupported_native_rate_cannot_be_hidden(self):
        rows = [{"role": "native_rate_software_characterization", "imu_period_ms": period, "duration_s": 10,
                 "queries": 9601, "available_queries": available, "availability": available/9601, "availability_gate": .99,
                 "availability_gate_passed": period != 40, "height_rmse_m": .001, "velocity_rmse_mps": .001,
                 "native_qualified": False, "control_authority": False} for period, available in ((10, 9601), (20, 9601), (40, 7201))]
        verify.cadence(rows)
        bad = copy.deepcopy(rows);bad[2]["availability_gate_passed"] = True
        with self.assertRaises(ValueError):verify.cadence(bad)
        bad = copy.deepcopy(rows);bad[0]["height_rmse_m"] = .011
        with self.assertRaises(ValueError):verify.cadence(bad)
    def test_runtime_failure_or_authority_cannot_pass(self):
        row = {"role": "continuous_owned_source_actual_server_profile", "duration_s": 12, "background_load_threads": 0,
               "source_events": 1922, "processed": 1922, "timed_events": 1922, "availability": 1, "after_six_second_availability": 1,
               "valid_packets": 900, "deadline_misses": 0, "lost": 0, "stale_completions": 0, "worker_terminal": 0,
               "max_queue_us": 1000, "max_compute_us": 200, "max_combined_us": 1200, "cached_read_p99_us": 10,
               "active_estimate_polluted": False, "calibrated_regions": False, "native_qualified": False, "control_authority": False, "profile_gates_passed": True}
        verify.profile(row, 0)
        for key, value in (("deadline_misses", 1), ("max_combined_us", 50001), ("timed_events", 1921), ("availability", float("nan")),
                           ("after_six_second_availability", .94), ("native_qualified", True), ("calibrated_regions", True), ("control_authority", True)):
            with self.subTest(key=key):
                bad = dict(row);bad[key] = value
                with self.assertRaises(ValueError):verify.profile(bad, 0)

    def test_functional_pass_cannot_become_continuous_coverage(self):
        rows = [{"role": "continuous_functional_profile", "profile": k, "duration_s": 600, "events": 96002, "queries": 599601,
                 "available_queries": 599601, "availability": 1, "height_rmse_m": .001, "height_max_error_m": .002,
                 "velocity_rmse_mps": .002, "velocity_max_error_mps": .003, "processor_bytes": 9864,
                 "gates_passed": True, "uncertainty_qualified": False, "control_authority": False} for k in range(3)]
        rows.append({"role": "continuous_functional_faults_and_limit", "unavailable_probes_passed": True, "recovery_us": [10000, 220000, 220000],
                     "persistent_range_bias_followed_m": .0348, "gates_passed": True, "statistical_coverage_scored": False,
                     "native_qualified": False, "control_authority": False})
        verify.long_run(rows)
        for index, key, value in ((0, "duration_s", 6), (0, "height_max_error_m", .021), (1, "uncertainty_qualified", True),
                                  (3, "statistical_coverage_scored", True), (3, "persistent_range_bias_followed_m", 0)):
            bad = copy.deepcopy(rows);bad[index][key] = value
            with self.assertRaises(ValueError):verify.long_run(bad)


if __name__ == "__main__":unittest.main()
