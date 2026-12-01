import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

SPEC = importlib.util.spec_from_file_location("branch_stages", Path(__file__).resolve().parents[1] / "tools/run_relative_navigation_branch_stages.py")
M = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(M)


def result(slot):
    moment = {"computed": True, "log_evidence": 0, "absolute_over_signed_evidence": 1,
              "mean": [0] * 15, "covariance": [[0] * 15 for _ in range(15)]}
    return {"case": "original_innovation_conditional_branch_stages", "frame": slot["frame"],
            "level": slot["level"], "node": slot["node"], "original_fault_mask": slot["mask"],
            "local_level": slot["local_level"],
            "rule_computed": True, "before_update": moment, "after_update": moment,
            "fixed_local_Gaussian_update": {"rule_computed": True, "posterior": moment}}


class Contracts(unittest.TestCase):
    def test_plan(self):
        slots = M.requests()
        self.assertEqual(len(slots), 48)
        self.assertEqual(len({x["id"] for x in slots}), 48)
        self.assertEqual(slots[0]["id"], "h2-missing-f4-l3")
        self.assertEqual({x["level"] for x in slots}, {3, 4, 5})
        self.assertEqual({x["node"] for x in slots}, {2})
        self.assertEqual({x["mask"] for x in slots}, {0})

    def test_complete(self):
        slot = M.requests()[0]
        self.assertTrue(M.complete(result(slot), slot))

    def test_skip_is_declared_not_silent(self):
        slot = next(x for x in M.requests() if x["local_level"] == "none")
        raw = result(slot)
        self.assertFalse(M.complete(raw, slot))
        raw["fixed_local_Gaussian_update"] = None
        self.assertTrue(M.complete(raw, slot))
        self.assertEqual(sum(x["local_level"] != "none" for x in M.requests()), 32)

    def test_no_partial_integral_score(self):
        slot = M.requests()[0]
        for key in ("rule_computed", "before_update", "after_update", "fixed_local_Gaussian_update"):
            raw = result(slot)
            raw[key] = False if key == "rule_computed" else {}
            self.assertFalse(M.complete(raw, slot))

    def test_nonfinite_and_shape(self):
        slot = M.requests()[0]
        raw = result(slot)
        raw["before_update"]["mean"][0] = float("nan")
        self.assertFalse(M.complete(raw, slot))
        raw = result(slot)
        raw["after_update"]["covariance"][0].pop()
        self.assertFalse(M.complete(raw, slot))

    def test_identity(self):
        slot = M.requests()[0]
        for key in ("frame", "level", "node", "original_fault_mask"):
            raw = result(slot)
            raw[key] += 1
            self.assertFalse(M.complete(raw, slot))

    def test_timeout_preserved(self):
        slot = M.requests()[0]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            with patch.object(M.subprocess, "run", side_effect=subprocess.TimeoutExpired("test", 120)):
                outcome = M.run_one(Path("binary"), Path("source"), slot, path)
            self.assertEqual(outcome["status"], "timeout")
            self.assertEqual(json.loads((path / (slot["id"] + ".outcome.json")).read_text())["status"], "timeout")
            self.assertTrue((path / (slot["id"] + ".stdout")).exists())

    def test_artifacts_never_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "output.json"
            M.write(path, {"first": True})
            with self.assertRaises(FileExistsError):
                M.write(path, {"second": True})
            self.assertEqual(json.loads(path.read_text()), {"first": True})


if __name__ == "__main__":
    unittest.main()
