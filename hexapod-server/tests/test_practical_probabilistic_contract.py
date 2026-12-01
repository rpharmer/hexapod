import copy
import importlib.util
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location("probabilistic_contract", ROOT / "hexapod-server/tools/audit_practical_probabilistic_contract.py")
AUDIT = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(AUDIT)


class ContractTests(unittest.TestCase):
    def setUp(self):
        self.contract = AUDIT.read_json(ROOT / AUDIT.CONTRACT)

    def reject(self, section, key, value):
        c = copy.deepcopy(self.contract)
        c[section][key] = value
        with self.assertRaises(ValueError):
            AUDIT.validate(c)

    def test_prospective_contract_not_qualification(self):
        self.assertIs(AUDIT.validate(self.contract), self.contract)
        self.assertEqual(self.contract["qualification_state"], "not_scored")

    def test_missing_and_unknown_fields(self):
        for section in (None, "timing", "profiles", "authority", "candidate"):
            for extra in (False, True):
                c = copy.deepcopy(self.contract)
                target = c if section is None else c[section]
                if extra:
                    target["unreviewed_field"] = 1
                else:
                    del target[next(iter(target))]
                with self.subTest(section=section, extra=extra), self.assertRaises(ValueError):
                    AUDIT.validate(c)

    def test_authority_escalation_rejected(self):
        for key in self.contract["authority"]:
            with self.subTest(key=key):
                self.reject("authority", key, True)

    def test_boolean_and_numeric_types_not_interchangeable(self):
        self.reject("authority", "control_authority", 0)
        self.reject("targets", "invalid_publication_count", False)
        self.reject("timing", "imu_period_us", 5000.0)

    def test_gate_change_requires_new_contract(self):
        self.reject("targets", "height_rmse_m", .015)
        self.reject("targets", "planar_vector_rmse_mps", .08)
        self.reject("coverage", "wilson_lower_bound_minimum", .85)

    def test_old_width_gate_cannot_be_reintroduced(self):
        self.reject("useful_uncertainty", "old_native_width_gate_is_required", True)
        self.reject("fault_policy", "broad_consistent_native_interval_vetoes_statistics", True)

    def test_timestamp_and_exposure_relabelling_rejected(self):
        self.reject("timing", "receipt_time_is_acquisition_time", True)
        self.reject("timing", "delayed_observation_is_current_velocity", True)
        self.reject("candidate", "baseline_is_current_velocity", True)

    def test_startup_and_noise_miss_cannot_be_hidden(self):
        self.reject("startup", "discard_startup_records", True)
        c = copy.deepcopy(self.contract)
        c["profiles"]["software"]["twice_variance_range_noise"] = "optional"
        with self.assertRaises(ValueError):
            AUDIT.validate(c)

    def test_physical_unknown_cannot_be_admitted(self):
        c = copy.deepcopy(self.contract)
        c["profiles"]["physical"]["admitted"] = True
        with self.assertRaises(ValueError):
            AUDIT.validate(c)

    def test_duplicate_scenario_and_missing_regime(self):
        for field in ("scenarios", "regimes"):
            c = copy.deepcopy(self.contract)
            c[field][-1] = c[field][0]
            with self.assertRaises(ValueError):
                AUDIT.validate(c)

    def test_nonfinite_numeric_rejected(self):
        for value in (float("nan"), float("inf"), -float("inf")):
            self.reject("targets", "height_rmse_m", value)

    def test_strict_json_duplicates_and_nonfinite(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bad.json"
            for text in ('{"a":1,"a":2}', '{"a":NaN}', '{"a":Infinity}', '{"a":1e999}'):
                path.write_text(text)
                with self.subTest(text=text):
                    if "1e999" in text:
                        # Overflowed floats must also fail the contract, not just JSON constants.
                        c = copy.deepcopy(self.contract)
                        c["targets"]["height_rmse_m"] = AUDIT.read_json(path)["a"]
                        with self.assertRaises(ValueError):
                            AUDIT.validate(c)
                    else:
                        with self.assertRaises(ValueError):
                            AUDIT.read_json(path)

    def test_coverage_uses_independent_integer_trials(self):
        self.assertAlmostEqual(AUDIT.wilson_lower(380, 400), .9288, delta=.001)
        self.assertLess(AUDIT.wilson_lower(360, 400), .90)
        self.assertGreater(AUDIT.wilson_lower(380, 400), .90)
        for good, total in ((True, 400), (1, 0), (401, 400), (1.0, 400), (-1, 400)):
            with self.assertRaises(ValueError):
                AUDIT.wilson_lower(good, total)

    def test_source_inventory_and_tampering(self):
        record = AUDIT.inventory(ROOT, ROOT / AUDIT.CONTRACT)
        AUDIT.verify_inventory(record, ROOT, ROOT / AUDIT.CONTRACT)
        record["sources"][0]["sha256"] = "0" * 64
        with self.assertRaises(ValueError):
            AUDIT.verify_inventory(record, ROOT, ROOT / AUDIT.CONTRACT)

    def test_inventory_boolean_not_integer(self):
        record = AUDIT.inventory(ROOT, ROOT / AUDIT.CONTRACT)
        record["control_authority"] = 0
        with self.assertRaises(ValueError):
            AUDIT.verify_inventory(record, ROOT, ROOT / AUDIT.CONTRACT)


if __name__ == "__main__":
    unittest.main()
