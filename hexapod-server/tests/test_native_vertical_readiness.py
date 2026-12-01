import copy
import importlib.util
import pathlib
import unittest
import tempfile
import subprocess
import sys
import json

PATH = pathlib.Path(__file__).resolve().parents[1] / "tools/audit_native_vertical_readiness.py"
SPEC = importlib.util.spec_from_file_location("native_readiness", PATH)
MOD = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MOD)


def rows():
    return [{"scope": "native_development_not_qualification", "profile": name,
             "cycles": 600 if name.startswith("combined_reversal_") else 240, "height_ready": 600 if name.startswith("combined_reversal_") else 240,
             "vertical_ready": 600 if name.startswith("combined_reversal_") else 240, "flow_queries": 300 if name.startswith("combined_reversal_") else 120,
             "flow_ready": 300 if name.startswith("combined_reversal_") else 120, "truth_outside_flow": 120 if name == "unmodelled_flow_bias_outside_contract" else 0, "cycle_p99_ns": 1000, "cycle_max_ns": 2000,
             "raw_period_cycles": 4 if name == "combined_25hz_diagnostic" else 1, "height_error_bound_rms_m": .005, "velocity_error_bound_rms_mps": .01,
             "height_error_bound_p95_m": .01, "velocity_error_bound_p95_mps": .02,
             "maximum_full_width": [.01, .02, .02], "outside_contract_flow_bias_mps": .05 if name == "unmodelled_flow_bias_outside_contract" else 0,
             "exact_timing_software_oracle": name == "exact_timing_software_oracle",
             "native_qualified": False, "control_authority": False} for name in sorted(MOD.PROFILES)]


class TestReadiness(unittest.TestCase):
    def test_screen_does_not_grant_admission(self):
        report = MOD.audit(rows())
        self.assertTrue(report["sufficient_development_screen"])
        for key in ("continuous_software_admission", "native_qualified", "uncertainty_qualified", "control_authority", "point_accuracy_scored", "statistical_95_coverage_scored"):
            self.assertIs(report[key], False)
        self.assertEqual(report["independent_qualification_trials"], 0)

    def test_bounds_cannot_hide_broader_failure(self):
        values = rows()
        next(r for r in values if r["profile"] == "combined_wider_bounds")["height_error_bound_rms_m"] = .03
        self.assertFalse(MOD.audit(values)["sufficient_development_screen"])

    def test_invalid_scope_counts_numbers_and_missing_profiles(self):
        for key, value in (("control_authority", True), ("native_qualified", True), ("cycles", True), ("flow_ready", 1000), ("height_error_bound_rms_m", float("nan"))):
            values = copy.deepcopy(rows())
            values[0][key] = value
            with self.assertRaises(ValueError):
                MOD.audit(values)
        with self.assertRaises(ValueError):
            MOD.audit(rows()[:-1])
        values = rows()
        values[0] = values[1]
        with self.assertRaises(ValueError):
            MOD.audit(values)

    def test_cli_preserves_evidence_and_refuses_devices_and_symlinks(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            data = root / "development.jsonl"
            data.write_text("\n".join(json.dumps(row) for row in rows()) + "\nnative_development checks=1 no_confidence_claim=true control_authority=false\n", encoding="utf-8")
            output = root / "report.json"
            run = subprocess.run([sys.executable, str(PATH), str(data), "--report", str(output)], capture_output=True, timeout=5)
            self.assertEqual(run.returncode, 0, run.stderr)
            original = output.read_bytes()
            self.assertFalse(json.loads(original)["continuous_software_admission"])
            self.assertNotEqual(subprocess.run([sys.executable, str(PATH), str(data), "--report", str(output)], capture_output=True, timeout=5).returncode, 0)
            self.assertEqual(output.read_bytes(), original)
            link = root / "link"
            link.symlink_to(data)
            for invalid in (link, pathlib.Path("/dev/null")):
                with self.assertRaises(ValueError):
                    MOD.regular_bytes(str(invalid))

    def test_extra_authority_and_unknown_fields_rejected(self):
        values = rows()
        values[0]["uncertainty_qualified"] = True
        with self.assertRaises(ValueError):
            MOD.audit(values)


if __name__ == "__main__":
    unittest.main()
