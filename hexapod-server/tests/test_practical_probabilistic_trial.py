import copy
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"hexapod-server/tools"))
import generate_practical_probabilistic_trial as generator
import check_practical_probabilistic_trial as checker
from audit_practical_probabilistic_contract import read_json, CONTRACT


def rehash(bundle):
    for name, value in zip(("inputs.json", "references.json", "auxiliary-references.json"), bundle[:3]):
        bundle[3]["artifact_sha256"][name] = checker.canonical_hash(value)


class TrialTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.contract = read_json(ROOT/CONTRACT)
        cls.bundle = generator.make_trial("changing_velocity", "nominal", 31)

    def check(self, bundle):
        return checker.check_bundle(*bundle, self.contract)

    def test_complete_schedules_and_moving_coverage(self):
        result = self.check(self.bundle)
        self.assertEqual(result["queries"], 2401)
        self.assertEqual(result["events"], 3122)
        self.assertGreater(result["events_after_final_query"], 0)
        self.assertEqual(sum(r["coverage_query"] for r in self.bundle[1]), 1)

    def test_no_seed_truth_regime_scenario_in_candidate_payload(self):
        forbidden = {"scenario", "regime", "seed", "position", "velocity", "acceleration", "references", "coverage_query"}
        def scan(value):
            if isinstance(value, dict):
                self.assertFalse(set(value) & forbidden)
                for item in value.values():
                    scan(item)
            elif isinstance(value, list):
                for item in value:
                    scan(item)
        scan(self.bundle[0])

    def test_forward_motion_derivatives(self):
        dt = 1e-5
        for scenario in self.contract["scenarios"]:
            for t in (.21, 1.7, 6.2):
                s = generator.motion(scenario, t, .3)
                a, b = generator.motion(scenario, t-dt, .3), generator.motion(scenario, t+dt, .3)
                for i in range(3):
                    self.assertAlmostEqual((b["position"][i]-a["position"][i])/(2*dt), s["velocity"][i], delta=1e-8)
                    self.assertAlmostEqual((b["velocity"][i]-a["velocity"][i])/(2*dt), s["acceleration"][i], delta=1e-8)

    def test_body_gyro_matches_rotation_derivative(self):
        dt = 1e-5
        for scenario in ("heave_tilt", "turn_in_place"):
            for t in (.3, 3.2):
                s = generator.motion(scenario, t)
                r = generator.rotation(s["rpy"])
                ra = generator.rotation(generator.motion(scenario, t-dt)["rpy"])
                rb = generator.rotation(generator.motion(scenario, t+dt)["rpy"])
                dr = [[(rb[i][j]-ra[i][j])/(2*dt) for j in range(3)] for i in range(3)]
                skew = [[sum(r[k][i]*dr[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
                for observed, expected in zip((skew[2][1], skew[0][2], skew[1][0]), s["gyro"]):
                    self.assertAlmostEqual(observed, expected, delta=1e-8)

    def test_simple_sensor_geometry_independent_limits(self):
        state = {"rpy": [0., 0., 0.], "position": [0., 0., .14], "velocity": [.12, -.04, 0.],
                 "acceleration": [0., 0., 0.], "gyro": [0., 0., 0.]}
        force, distance, flow = generator.sensor_values(state)
        self.assertEqual(force, [0., 0., generator.G])
        self.assertAlmostEqual(distance, .155)
        self.assertAlmostEqual(flow[0], .12/.18)
        self.assertAlmostEqual(flow[1], .04/.18)

    def test_quadrature_exact_polynomial_and_exposure_difference(self):
        integral = generator.integrate(lambda t: [t**3], .1, .3)[0]
        self.assertAlmostEqual(integral, (.3**4-.1**4)/4, delta=1e-16)
        m = self.bundle[3]
        differences = [abs(c["exposure_mean_velocity_xy_mps"][0]-self.bundle[1][(c["end_us"]-generator.START_US)//5000]["velocity_xy_mps"][0]) for c in m["private_flow_diagnostics"]]
        self.assertGreater(max(differences), .002)

    def test_all_scenarios_have_valid_noiseless_forward_inputs(self):
        for scenario in self.contract["scenarios"]:
            with self.subTest(scenario=scenario):
                b = generator.make_trial(scenario, "nominal", 7, noiseless=True)
                self.check(b)

    def test_delivery_changes_do_not_change_acquisition_values(self):
        ordered = generator.make_trial("changing_velocity", "nominal", 31, delivery="ordered")
        def acquisitions(b):
            return sorted((e["kind"], e["sequence"], e["acquired_end_us"], e["values"]) for e in b[0]["events"])
        self.assertEqual(acquisitions(self.bundle), acquisitions(ordered))
        self.assertEqual(self.bundle[1], ordered[1])

    def test_causal_stream_has_no_future_observation_or_truth(self):
        messages = list(checker.causal_messages(self.bundle[0]))
        self.assertEqual(messages[0]["type"], "configure")
        self.assertNotIn("events", messages[0]["profile"])
        pending = []
        queries = 0
        for message in messages[1:]:
            if message["type"] == "event":
                pending.append(message["event"])
            elif message["type"] == "query":
                queries += 1
                self.assertTrue(all(e["delivered_us"] <= message["query_us"] for e in pending))
                pending = []
        self.assertEqual(queries, 2401)
        self.assertEqual(messages[-1]["type"], "stop")

    def test_missing_query_both_sides_cannot_hide_from_full_schedule(self):
        b = copy.deepcopy(self.bundle)
        b[0]["queries_us"].pop(401)
        b[1].pop(401)
        b[2].pop(401)
        rehash(b)
        with self.assertRaises(ValueError):
            self.check(b)

    def test_missing_sensor_and_duplicate_identity_rejected_after_rehash(self):
        for duplicate in (False, True):
            b = copy.deepcopy(self.bundle)
            if duplicate:
                b[0]["events"].insert(0, copy.deepcopy(b[0]["events"][0]))
            else:
                b[0]["events"].pop(0)
            rehash(b)
            with self.assertRaises(ValueError):
                self.check(b)

    def test_operator_and_source_time_cannot_be_relabelled(self):
        b = copy.deepcopy(self.bundle)
        event = next(e for e in b[0]["events"] if e["kind"] == "flow")
        event["acquired_start_us"] = event["acquired_end_us"]
        rehash(b)
        with self.assertRaises(ValueError):
            self.check(b)

    def test_checksum_unknown_field_and_authority_rejected(self):
        for variant in ("checksum", "truth", "authority", "noise"):
            b = copy.deepcopy(self.bundle)
            if variant == "checksum":
                b[1][0]["height_m"] = .15
            elif variant == "truth":
                b[0]["truth"] = b[1]
                rehash(b)
            elif variant == "authority":
                b[3]["control_authority"] = True
            else:
                b[0]["context_noise_model"]["white_covariance"][0][0] *= 2
                rehash(b)
            with self.subTest(variant=variant), self.assertRaises(ValueError):
                self.check(b)

    def test_exclusive_artifact_generation_and_round_trip(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)/"trial"
            generator.write_trial(output, self.bundle)
            checker.load_bundle(output, self.contract)
            with self.assertRaises(FileExistsError):
                generator.write_trial(output, self.bundle)

    def test_private_exposure_reference_cannot_hide_missing_or_nonfinite_rows(self):
        for variant in ("missing", "identity", "nonfinite", "dimension", "extra"):
            b = copy.deepcopy(self.bundle)
            rows = b[3]["private_flow_diagnostics"]
            if variant == "missing":
                rows.pop()
            elif variant == "identity":
                rows[1]["end_us"] = rows[0]["end_us"]
            elif variant == "nonfinite":
                rows[0]["exposure_mean_velocity_xy_mps"][0] = float("nan")
            elif variant == "dimension":
                rows[0]["exposure_mean_velocity_xy_mps"].append(0.)
            else:
                rows[0]["unscored_truth"] = 0
            with self.subTest(variant=variant), self.assertRaises(ValueError):
                self.check(b)

    def test_noise_regimes_preserve_nominal_candidate_model(self):
        for regime in ("twice_variance_range", "persistent_shared_errors"):
            b = generator.make_trial("stationary", regime, 31)
            self.check(b)
            self.assertEqual(b[0]["context_noise_model"], self.bundle[0]["context_noise_model"])

    def test_screen_uses_independent_noise_seeds_not_common_random_numbers(self):
        from run_practical_probabilistic_screen import trial_seed
        values = [trial_seed(master, scenario, regime) for master in (1, 2, 3)
                  for scenario in self.contract["scenarios"] for regime in self.contract["regimes"]]
        self.assertEqual(len(set(values)), 90)
        self.assertEqual(values[0], trial_seed(1, self.contract["scenarios"][0], self.contract["regimes"][0]))
        for bad in (-1, True, 2**63):
            with self.assertRaises(ValueError):
                trial_seed(bad, "stationary", "nominal")


if __name__ == "__main__":
    unittest.main()
