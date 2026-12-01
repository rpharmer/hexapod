#!/usr/bin/env python3
"""Finite-response semantics, history retention and nonlinear transport tests."""
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
import native_acquisition_contract as ac
import audit_native_finite_acquisition as bridge
import pair_native_dynamics_packets as generator


class AcquisitionTests(unittest.TestCase):
    def setUp(self):
        self.window, self.geometry = generator.fixture(True)
        self.source = generator.Source(self.window, self.geometry)
        self.rows = [{"sequence": k+1, "earliest_end_us": 1010000+5000*k,
                      "latest_end_us": 1010000+5000*k, "arrival_us": 1012000+5000*k} for k in range(3)]

    def test_validator(self):
        self.assertEqual(ac.self_test()["malformed_rejected"], 15)

    def test_cli_checksum_binding(self):
        with tempfile.TemporaryDirectory(prefix="native-response-contract-") as directory:
            path = Path(directory)/"contract.json"
            path.write_text(json.dumps(ac.declaration("a"*64, self.rows)))
            args = [sys.executable, ac.__file__, "--contract", str(path), "--contract-sha256"]
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            result = subprocess.run(args+[digest], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertFalse(json.loads(result.stdout)["control_admission"])
            result = subprocess.run(args+["b"*64], capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("contract checksum mismatch", result.stderr)

    def test_units_and_overlapping_impulses(self):
        for output in ("sample_or_mean", "integral"):
            c = ac.declaration("a"*64, self.rows, "uniform", output)
            c["responses"][0]["duration_us"] = 10000
            result = ac.evaluate(c, self.source, 1000000)
            self.assertEqual(len(result["evaluations"]), 3)
            for row in result["evaluations"]:
                self.assertLess(max(abs(x) for x in row["alternatives"][0]["values"]), 1e-12)
            self.assertFalse(result["independent_measurement_count_claimed"])

    def test_closed_family_keeps_every_kernel(self):
        c = ac.declaration("a"*64, self.rows)
        uniform = ac.declaration("a"*64, self.rows, "uniform")["responses"][0]
        uniform["id"] = "also-uniform"
        c["responses"].append(uniform)
        result = ac.evaluate(c, self.source, 1000000)
        for row in result["evaluations"]:
            self.assertEqual(len(row["alternatives"]), 2)
            self.assertGreater(row["alternatives"][0]["values"][2], 9)
            self.assertLess(abs(row["alternatives"][1]["values"][2]), 1e-12)
        unknown = ac.declaration("a"*64, self.rows, "unknown_response")["responses"][0]
        unknown["id"] = "unbounded-tail-not-discarded"
        c["responses"].append(unknown)
        self.assertIsNone(ac.evaluate(c, self.source, 1000000)["evaluations"])

    def test_bounded_timing_does_not_become_point(self):
        c = ac.declaration("a"*64, self.rows)
        c["acquisitions"][0]["latest_end_us"] += 10
        self.assertIsNone(ac.evaluate(c, self.source, 1000000)["evaluations"])

    def test_history_is_not_padded_or_dropped(self):
        c = ac.declaration("a"*64, self.rows, "uniform")
        c["responses"][0]["duration_us"] = 20000
        with self.assertRaises(ValueError): ac.evaluate(c, self.source, 1000000)
        c = ac.declaration("a"*64, self.rows)
        with self.assertRaises(ValueError): ac.evaluate(c, self.source, 100000)

    def test_missing_one_sided_point_history(self):
        for end, side in ((0, "left"), (self.source.end_us, "right")):
            c = ac.declaration("a"*64, [{"sequence": 1, "earliest_end_us": 1000000+end,
                "latest_end_us": 1000000+end, "arrival_us": 1002000+end}])
            c["responses"][0]["boundary"] = side
            with self.assertRaises(ValueError): ac.evaluate(c, self.source, 1000000)

    def test_impulse_boundary_is_half_open(self):
        # Splitting an exposure must count the split impulse exactly once.
        a = self.source.exposure(0, 10000)
        b = self.source.exposure(10000, 20000)
        whole = self.source.exposure(0, 20000)
        self.assertFalse(set(a["net_velocity_jump_times_us"]) & set(b["net_velocity_jump_times_us"]))
        self.assertEqual(a["net_velocity_jump_times_us"]+b["net_velocity_jump_times_us"], whole["net_velocity_jump_times_us"])

    def test_changing_orientation_and_lever_transport(self):
        window, geometry = generator.fixture(spin=True)
        source = generator.Source(window, geometry)
        exposures = [source.exposure(0, 10000), source.exposure(10000, 20000)]
        result = bridge.transport(window, exposures, geometry)
        self.assertLess(result["max_nonlinear_transport_residual_mps"], 1e-10)
        self.assertGreater(result["max_rotate_mean_at_endpoint_error_mps"], 1e-9)
        self.assertGreater(result["max_lever_velocity_change_mps"], 1e-9)
        bad = copy.deepcopy(exposures);bad[0]["world_specific_force_integral_mps"][0] += .01
        # Numerical independent transport does not depend on the stored world
        # integral; the separately reported discrepancy must expose corruption.
        changed = bridge.transport(window, bad, geometry)
        self.assertGreater(changed["rows"][0]["world_integral_check_residual_mps"], .009)


if __name__ == "__main__":
    unittest.main()
