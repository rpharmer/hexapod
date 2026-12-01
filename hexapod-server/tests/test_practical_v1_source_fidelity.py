"""Namespace-only promotion audit; never launches statistical scoring."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
PREFIX = ("// Versioned observation-only copy of the frozen block-v1 processing kernel.\n"
          "// Original files/qualification remain immutable. Only namespaces are relocated;\n"
          "// historical test-local comments below describe the preserved synthetic scope.\n")


class Fidelity(unittest.TestCase):
    def test_kernels_have_no_numerical_or_control_flow_edits(self):
        for name in ("practical_joint_geometry.hpp", "practical_multirate_height.hpp",
                     "practical_body_flow.hpp", "practical_body_flow_worker.hpp", "relative_navigation_covariance.hpp"):
            with self.subTest(file=name):
                original = (ROOT / "tests/support" / name).read_text()
                expected = PREFIX + original.replace("practical_local", "practical_observation_v1").replace(
                    "test_local::relative_navigation::detail", "practical_observation_v1::covariance_detail")
                actual = (ROOT / "include/observation/practical_v1" / name).read_text()
                self.assertEqual(expected, actual)

    def test_production_package_does_not_import_truth_or_fit(self):
        for path in (ROOT / "include/observation/practical_v1").glob("*.hpp"):
            for line in path.read_text().splitlines():
                if line.startswith("#include"):
                    self.assertNotIn("support/", line)
                    self.assertNotIn("fixture", line)
                    self.assertNotIn("tail_", line)
        factory = (ROOT / "src/observation/practical_v1.cpp").read_text()
        self.assertNotIn("tests/", factory)
        self.assertNotIn("fixture", factory)


if __name__ == "__main__":
    unittest.main()
