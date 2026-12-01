#!/usr/bin/env python3
"""Independent algebra and scope controls for the bounded error-family study."""
from fractions import Fraction as F
import math
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
import check_native_preacquisition_errors as independent
import search_native_preacquisition_errors as search
from support import native_preacquisition_contract as contract

CONFIG = {"kind": "configure", "start_us": 1000000, "end_us": 1040000,
          "query_us": 1042000, "world_axis": 1, "step_us": 250}


class ErrorFamilyTests(unittest.TestCase):
    def test_exact_polynomial_integral_and_endpoints(self):
        randomizer = random.Random(1102)
        for _ in range(100):
            a,b,pulse = (F(randomizer.randint(-1000,1000), 1024) for _ in range(3))
            c = independent.force_coefficients(a,b,pulse)
            self.assertEqual(sum((v/F(j+1) for j,v in enumerate(c)),F(0)), 0)
            self.assertEqual(c[0], a)
            self.assertEqual(sum(c), b)
            self.assertEqual(c[1], 0)
            self.assertEqual(sum(j*v for j,v in enumerate(c)), 0)

    def test_nonzero_point_force_and_between_sample_force(self):
        x = [0.]*54; x[22] = 2.; x[38] = .004
        self.assertEqual(independent.force_error(CONFIG["start_us"], CONFIG, x, 1), [0.,0.,0.])
        self.assertAlmostEqual(independent.force_error(1005000, CONFIG, x, 1)[0], .004)
        self.assertGreater(abs(independent.force_error(1001250, CONFIG, x, 1)[0]), .1)
        self.assertEqual(independent.exact_integral_identity(x), 16)

    def test_force_continuity_with_shared_original_endpoints(self):
        x = [0.]*54
        for k in range(8): x[38+k] = .001*(k+1); x[22+k] = (-1)**k
        for k in range(1,9):
            t = CONFIG["start_us"]+5000*k
            left = independent.force_error(t-.0001, CONFIG, x, 1)[0]
            right = independent.force_error(t+.0001, CONFIG, x, 1)[0]
            self.assertAlmostEqual(left,right,places=10)
            self.assertAlmostEqual(left,x[38+k-1],places=10)

    def test_nonzero_rate_at_acquisition_and_C2_endpoints(self):
        x = [0.]*54
        for k in range(8): x[k] = .0001*(k+1); x[14+k] = .0001*(k+1)
        x = search.no_new_tail(x)
        for k in range(1,9):
            _,rate,accel = independent.scalar_angle(CONFIG["start_us"]+k*5000, CONFIG, x, 1)
            self.assertAlmostEqual(rate,x[14+k-1],places=12)
            self.assertAlmostEqual(accel,0.,places=10)

    def test_no_new_tail_is_linear_extension_not_retiming(self):
        x = [0.]*54; x[7] = .001; x[21] = .0007; x = search.no_new_tail(x)
        contract.parameter_domain(x)
        for t in (1040000,1040500,1041000,1041500,1042000):
            angle,rate,accel = independent.scalar_angle(t,CONFIG,x,1)
            self.assertAlmostEqual(angle,x[7]+(t-1040000)*1e-6*x[21],places=14)
            self.assertAlmostEqual(rate,x[21],places=12)
            self.assertAlmostEqual(accel,0.,places=9)

    def test_wrong_size_nonfinite_and_extra_tail_refused(self):
        for mode in range(5):
            x = [0.]*54
            if mode == 0: x.pop()
            elif mode == 1: x[14] = math.nan
            elif mode == 2: x[38] = .010001
            elif mode == 3: x[8] = .0001
            else: x[10] = .1
            with self.assertRaises(ValueError): contract.parameter_domain(x)

    def test_both_signs_must_survive(self):
        valid = {"branches": [{"sign":-1,"numerical_screen_pass":True}, {"sign":1,"numerical_screen_pass":True}]}
        self.assertTrue(search.feasible(valid))
        for branches in ([],valid["branches"][:1],list(reversed(valid["branches"])),
                         [valid["branches"][0],{"sign":1,"numerical_screen_pass":False}]):
            self.assertFalse(search.feasible({"branches":branches}))

    def test_search_budget_objective_and_domain_are_explicit(self):
        class Worker:
            def request(self,value):
                if value["kind"] == "configure": return {}
                x = value["parameters"]; contract.parameter_domain(x)
                score = abs(x[14])+abs(x[22])*.0001
                return {"branches":[{"sign":s,"numerical_screen_pass":True} for s in (-1,1)],
                        "latest_acquisition_pair_component_separation_mps":[score,0,0],
                        "pair_component_separation_mps":[100.,0,0]}
        report = search.search(Worker(),CONFIG,96,0)
        self.assertEqual(len(report["attempts"]),96)
        self.assertLess(report["best_numerical"]["score_mps"],1.)
        self.assertEqual(len(report["fixed_candidate_ablations_50us"]),2)

    def test_scaled_least_squares_proposal_and_singular_refusal(self):
        columns = [[1.,0.,0.,0.,1.,0.,0.,0.], [0.,1.,0.,0.,0.,1.,0.,0.],
                   [0.,0.,1.,0.,0.,0.,1.,0.], [0.,0.,0.,1.,0.,0.,0.,1.]]
        columns = [[v*10**(-3*k) for v in column] for k,column in enumerate(columns)]
        expected = [1.,-2.,3.,-4.]
        target = [sum(c[k]*v for c,v in zip(columns,expected)) for k in range(8)]
        result = search.least_squares(columns,target)
        for a,b in zip(result,expected): self.assertAlmostEqual(a,b,places=12)
        self.assertIsNone(search.least_squares([[0.,0.],[1.,0.]],[1.,0.]))
        self.assertIsNone(search.least_squares([[1.,0.],[1.,0.]],[1.,0.]))

    def test_coupled_trials_count_all_worker_calls(self):
        class Worker:
            def request(self,value):
                if value["kind"] == "configure": return {}
                x = value["parameters"]; contract.parameter_domain(x)
                force = [sum(x[22+8*a+4*e:26+8*a+4*e]) for a in range(2) for e in range(2)]
                residual = [x[0]+.01*force[0],x[1]+.01*force[2],x[2]+.01*force[1],x[3]+.01*force[3]]
                branches = []
                for sign in (-1,1):
                    rows = [{"sequence":k+1,"acquired_us":1020000+20000*k,
                             "residual_rad":[sign*v for v in residual[2*k:2*k+2]]} for k in range(2)]
                    branches.append({"sign":sign,"numerical_screen_pass":True,"signed_original_flow_residuals":rows})
                return {"branches":branches,"latest_acquisition_pair_component_separation_mps":[abs(x[0]),0,0]}
        report = search.search(Worker(),CONFIG,96,0,coupled=True)
        self.assertEqual(len(report["attempts"]),96)
        self.assertEqual(report["proposal_method"],"coupled_signed_flow_fit")
        self.assertTrue(any(row["origin"] == "coupled-flow-jacobian" for row in report["attempts"]))
        self.assertTrue(any(row["origin"] == "coupled-flow-correction" for row in report["attempts"]))
        self.assertTrue(report["all_search_evaluations_including_jacobians_counted_in_budget"])
        self.assertEqual(report["total_candidate_evaluations"],99)

    def test_signed_fit_cannot_drop_sign_or_duplicate_exposures(self):
        rows = [{"sequence":1,"acquired_us":1020000,"residual_rad":[0.,0.]},
                {"sequence":2,"acquired_us":1040000,"residual_rad":[0.,0.]}]
        result = {"branches":[{"sign":s,"signed_original_flow_residuals":rows} for s in (-1,1)]}
        self.assertEqual(len(search.flow_residual_vector(result)),8)
        result["branches"].pop()
        with self.assertRaises(ValueError): search.flow_residual_vector(result)
        result = {"branches":[{"sign":s,"signed_original_flow_residuals":[rows[0],rows[0]]} for s in (-1,1)]}
        with self.assertRaises(ValueError): search.flow_residual_vector(result)

    def test_independent_stationary_force_cell_solution(self):
        class Reference:
            origin = 1000000
            geometry = {"imu_origin_body_m":[.04,-.025,.04],"sonar_origin_body_m":[.02,-.01,.015],
                        "camera_origin_body_m":[.035,.01,.04],"gravity_mps2":9.80665,"range_bias_m":.005}
            def state(self,time):
                return {"p":[0.,0.,.14],"v":[0.]*3,"a":[0.]*3,"r":[[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]],
                        "w":[0.]*3,"alpha":[0.]*3}
        x = [0.]*54; x[38:46] = [.004]*8; x[22] = 2.
        config = dict(CONFIG,limits={key:1e6 for key in ("point_force","point_gyro","point_angle","point_range",
            "flow","earlier_flow","body_acceleration","angular_speed","angular_acceleration","angular_jerk",
            "force_rate","range_rate","force_norm")})
        config["limits"]["source_height_lo"] = .14
        result = independent.replay(Reference(),config,x,[],25)
        for row in result:
            self.assertAlmostEqual(row["latest_acquisition_velocity_world_mps"][0],0.,places=12)
            self.assertAlmostEqual(row["query_velocity_world_mps"][0],row["sign"]*.004*.002,places=12)


if __name__ == "__main__": unittest.main()
