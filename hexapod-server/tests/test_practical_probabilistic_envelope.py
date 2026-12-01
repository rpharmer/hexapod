import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"hexapod-server/tools"))
from audit_practical_probabilistic_contract import CONTRACT, read_json
from check_practical_probabilistic_trial import check_bundle
from generate_practical_probabilistic_trial import make_trial, motion_variant, MOTION_VARIANTS, rotation
from run_practical_probabilistic_envelope import CASES


class EnvelopeTests(unittest.TestCase):
    def test_derivatives_are_consistent_in_all_edge_families(self):
        dt = 1e-5
        for variant, scenario in CASES:
            for t in (.21, 1.7, 6.2):
                a, s, b = [motion_variant(scenario, x, .3, variant) for x in (t-dt, t, t+dt)]
                for i in range(3):
                    self.assertAlmostEqual((b["position"][i]-a["position"][i])/(2*dt), s["velocity"][i], delta=1e-8)
                    self.assertAlmostEqual((b["velocity"][i]-a["velocity"][i])/(2*dt), s["acceleration"][i], delta=1e-8)
                r, ra, rb = rotation(s["rpy"]), rotation(a["rpy"]), rotation(b["rpy"])
                skew = [[sum(r[k][i]*(rb[k][j]-ra[k][j])/(2*dt) for k in range(3)) for j in range(3)] for i in range(3)]
                for actual, expected in zip((skew[2][1], skew[0][2], skew[1][0]), s["gyro"]):
                    self.assertAlmostEqual(actual, expected, delta=1e-8)

    def test_edges_stay_in_frozen_envelope_but_exercise_more_than_nominal(self):
        speed_peak = yaw_peak = tilt_peak = 0.
        heights = []
        for variant, scenario in CASES:
            for k in range(1201):
                s = motion_variant(scenario, k*.01, .3, variant)
                r, p = s["rpy"][:2]
                speed = math.hypot(*s["velocity"][:2])
                yaw = abs((math.sin(r)*s["gyro"][1]+math.cos(r)*s["gyro"][2])/math.cos(p))
                tilt = math.degrees(math.acos(max(-1., min(1., math.cos(r)*math.cos(p)))))
                self.assertLessEqual(speed, .20)
                self.assertLessEqual(yaw, 1.)
                self.assertLessEqual(tilt, 15.)
                self.assertTrue(.10 <= s["position"][2] <= .20)
                speed_peak, yaw_peak, tilt_peak = max(speed_peak, speed), max(yaw_peak, yaw), max(tilt_peak, tilt)
                heights.append(s["position"][2])
        self.assertGreater(speed_peak, .19)
        self.assertGreater(yaw_peak, .89)
        self.assertGreater(tilt_peak, 13.)
        self.assertLess(min(heights), .103)
        self.assertGreater(max(heights), .197)

    def test_variant_is_private_and_checker_accepts_complete_bundle(self):
        contract = read_json(ROOT/CONTRACT)
        for variant, scenario in CASES:
            b = make_trial(scenario, "nominal", 73, variant=variant)
            check_bundle(*b, contract)
            self.assertEqual(b[3]["motion_variant"], variant)
            self.assertNotIn("motion_variant", b[0])
            self.assertEqual(b[0]["context_noise_model"], make_trial("stationary", "nominal", 73)[0]["context_noise_model"])

    def test_invalid_variant_or_scenario_cannot_be_silently_substituted(self):
        for variant, scenario in (("unknown", "forward"), ("rapid_changes", "forward")):
            with self.assertRaises(ValueError):
                make_trial(scenario, "nominal", 73, variant=variant)
        self.assertEqual(len(MOTION_VARIANTS), 5)


if __name__ == "__main__":
    unittest.main()
