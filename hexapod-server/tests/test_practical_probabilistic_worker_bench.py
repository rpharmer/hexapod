import json
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"hexapod-server/tools"))
from generate_practical_probabilistic_trial import context_noise_model


class WorkerBenchTests(unittest.TestCase):
    def test_real_clock_benchmark_records_whole_query_path_without_authority(self):
        child = subprocess.run([str(self.bench), "--duration-ms", "500", "--load-threads", "0"], text=True, capture_output=True, timeout=10)
        self.assertEqual(child.returncode, 0, child.stderr)
        report = json.loads(child.stdout)
        self.assertEqual(report["scheduled_queries"], 101)
        self.assertEqual(len(report["rows"]), report["consumed_queries"])
        self.assertEqual(report["invalid_results"], 0)
        self.assertFalse(report["software_qualified"])
        self.assertFalse(report["control_authority"])
        self.assertLessEqual(report["queue_peak"], 64)
        self.assertLessEqual(report["result_peak"], 16)
        self.assertLessEqual(report["retained_peak"], 55)
        self.assertLessEqual(report["applications_peak"], 256)
        noise = context_noise_model()
        for i in range(9):
            self.assertAlmostEqual(report["model"]["persistent_sd"][i], 1.7*noise["persistent_sd"][i])
            for j in range(9):
                expected = noise["white_covariance"][i][j]+(1.7**2-1)*noise["white_loading"][i][0]*noise["white_loading"][j][0]
                self.assertAlmostEqual(report["model"]["white_covariance"][i][j], expected, delta=1e-18)

    def test_invalid_resource_arguments_are_rejected(self):
        for args in (("--load-threads", "5"), ("--duration-ms", "-1"), ("--duration-ms", "501"), ("--unknown", "1")):
            child = subprocess.run([str(self.bench), *args], capture_output=True, text=True, timeout=3)
            self.assertEqual(child.returncode, 2)

    def test_explicit_tilt_timing_includes_projection_without_qualification(self):
        child=subprocess.run([str(self.bench),"--duration-ms","500","--load-threads","0","--tilt-region-99"],capture_output=True,text=True,timeout=10)
        self.assertEqual(child.returncode,0,child.stderr)
        report=json.loads(child.stdout)
        self.assertEqual(report["tilt_region_probability"],.99)
        self.assertGreater(report["tilt_regions_observed"],20)
        self.assertEqual(report["tilt_projection_failures"],0)
        self.assertEqual(report["invalid_results"],0)
        self.assertFalse(report["software_qualified"])
        self.assertFalse(report["control_authority"])


if __name__ == "__main__":
    WorkerBenchTests.bench = Path(sys.argv[1])
    unittest.main(argv=[sys.argv[0]])
