#!/usr/bin/env python3
"""Independent rational controls for whole-window necessary enclosures."""
import ast
from fractions import Fraction as F
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_whole_window as w


class WholeWindowTests(unittest.TestCase):
    def contains(self,interval,exact):
        self.assertLessEqual(interval.lo,exact);self.assertGreaterEqual(interval.hi,exact)

    def test_constant_nonzero_matrix_times_true_integral(self):
        K = [[w.I(F(1,4)),w.I(F(-1,8))],[w.I(F(1,8)),w.I(F(1,4))]]
        integral = [w.I(F(1,32)),w.I(F(-1,64))]
        result,radius = w.weighted_integral(K,integral,[w.I(-1,1),w.I(-1,1)],F(1,10))
        self.assertEqual(radius,[0,0]);self.contains(result[0],F(5,512));self.contains(result[1],0)

    def test_zero_mean_does_not_remove_hidden_covariance(self):
        # First half: K=0,f=-1; second half: K=1,f=+1.
        # The true integral is h/2 despite integral(f)=0. No products of means.
        result,radius = w.weighted_integral([[w.I(0,1)]],[w.I(0)],[w.I(-1,1)],F(1,5))
        self.assertEqual(radius,[F(1,10)]);self.contains(result[0],F(1,10))
        self.assertGreater(result[0].hi,0)

    def test_nonzero_within_cell_covariance_analytic_linear_control(self):
        # h=1, K=t+2, f=2t-1: integral(K f)=1/6.
        result,_ = w.weighted_integral([[w.I(2,3)]],[w.I(0)],[w.I(-1,1)],1)
        self.contains(result[0],F(1,6))

    def test_lipschitz_covariance_proof_keeps_unobserved_excursions(self):
        # K=t+2, f is -1 then +1; integral K f=1/4. An
        # unchanging calibration offset added to K does not alter covariance.
        result,radius = w.weighted_integral([[w.I(-98,103)]],[w.I(0)],[w.I(-1,1)],1,[[F(1)]])
        self.assertEqual(radius,[F(1,3)]);self.contains(result[0],F(1,4))

    def test_two_endpoint_force_nonzero_heading(self):
        R = [[w.I(-1),w.I(0),w.I(0)],[w.I(0),w.I(-1),w.I(0)],[w.I(0),w.I(0),w.I(1)]]
        result,radius = w.force_increment(R,R,[w.I(F(1,20)),w.I(F(-1,10)),w.I(1)],F(1,10),0,0,20,0)
        self.assertEqual(radius,0)
        for actual,expected in zip(result,[F(-1,20),F(1,10),1]):self.contains(actual,expected)

    def test_force_uncertainty_and_subcell_rotation_remain(self):
        R = [[w.I(int(a == b)) for b in range(3)] for a in range(3)]
        result,radius = w.force_increment(R,R,[w.I(0)]*3,F(1,200),1,100,45,F(1,10000000))
        self.assertGreater(radius,0)
        for v in result:self.assertLess(v.lo,0);self.assertGreater(v.hi,0)

    def test_velocity_trapezoid_sharp_tent(self):
        # v(t)=A min(t,h-t) has zero endpoints but displacement A h^2/4.
        # C2 curves can approach the tent, so A h^2/12 would be unsound.
        h,A = F(1,200),F(10)
        self.assertEqual(w.trapezoid_velocity_remainder(A,[h]),A*h*h/4)

    def test_full_closure_with_force_lever_and_query_tail(self):
        h = F(1,100);durations = [h,h];span = 2*h
        initial = [F(1,10),F(-1,20)];acc = [F(3,5),F(-1,4)]
        displacement = [w.I(initial[a]*span+acc[a]*span**2/2) for a in range(2)]
        # A changing IMU lever must cancel out of the BODY increment.
        lever = [[w.I(t*F(1,5)),w.I(-t*F(1,7))] for t in (F(0),h,span)]
        force = [[w.I(acc[a]*h)+lever[k+1][a]-lever[k][a] for a in range(2)] for k in range(2)]
        tail = [w.I(F(1,1000)),w.I(F(-1,2000))]
        result,_ = w.close_window(displacement,[[w.I(0)]*2]*2,force,lever,durations,1,tail)
        for a in range(2):self.contains(result[a],initial[a]+acc[a]*span+tail[a].lo)

    def test_past_velocity_conditioning_retains_tail_and_lever(self):
        # Body v at the three endpoints is [1,2], [2,4], [3,6].
        # IMU lever changes; the integral measures IMU rather than body dv.
        levers = [[w.I(0),w.I(0)],[w.I(1),w.I(-1)],[w.I(0),w.I(2)]]
        forces = [[w.I(2),w.I(1)],[w.I(0),w.I(5)]]
        states = w.velocity_conditioning([[4,4],[5,5]],[w.I(1),w.I(-1)],forces,levers,[0,5000,10000])
        for t,expected in zip([0,5000,10000],[[1,2],[2,4],[3,6]]):
            for value,actual in zip(states[t],expected):self.contains(value,F(actual))

    def test_domains_fail_closed(self):
        with self.assertRaises(ValueError):w.weighted_integral([[w.I(1)]],[w.I(2)],[w.I(-1,1)],1)
        with self.assertRaises(ValueError):w.weighted_integral([[w.I(1)]],[w.I(0)],[w.I(-1,1)],0)
        with self.assertRaises(ValueError):w.trapezoid_velocity_remainder(1,[-1])
        with self.assertRaises(ValueError):w.intersect(w.I(0,1),w.I(2,3))
        with self.assertRaises(ValueError):w.rate_matrix([[w.I(int(i == j)) for j in range(3)] for i in range(3)],w.I(1))

    def test_interval_matrix_matches_exact_nonzero_projection(self):
        matrix = w.l.rotation([F(3,5),F(4,5),0,0])
        self.assertLess(matrix[2][2],0)
        exact = w.g.rate_matrix(matrix,F(1,5))
        enclosed = w.rate_matrix([[w.I(x) for x in row] for row in matrix],w.I(F(1,5)))
        for a in range(2):
            for b in range(2):self.contains(enclosed[a][b],exact[a][b])

    def geometry(self):
        policy = {"mount_angle_error_rad":.001,"origin_error_m":.0005,"range_base_error_m":.001,
                  "range_bias_error_m":.0005,"gyro_base_error_radps":.001}
        geom = {"body_from_imu_wxyz":[1,0,0,0],"body_from_sonar_wxyz":[1,0,0,0],"body_from_camera_wxyz":[0,1,0,0],
                "imu_origin_body_m":[.04,-.025,.04],"camera_origin_body_m":[.035,.01,.04],
                "sonar_origin_body_m":[.02,-.01,.015],"range_bias_m":.005}
        supports = []
        for t,q in ((0,[1,0,0,0]),(10000,[F(9999,10001),0,0,F(200,10001)])):
            supports += [{"role":"imu_quaternion","acquired_us":t,"values":q},
                         {"role":"imu_raw","acquired_us":t,"values":[0,0,10,0,0,1]}]
        supports += [{"role":"sonar","acquired_us":0,"values":[.16]}]
        c = {"model":{"attitude_base_error_rad":.004,"reference_angle_error_rad":.001},"policy":policy,"geometry":geom,
             "attitude_error_factor":"1","supports":supports}
        return w.Geometry(c,{"angular_speed":4,"angular_acceleration":100,"range_rate":.1})

    def test_endpoint_identity_at_nonzero_heading_and_shared_origins(self):
        geo = self.geometry();difference = geo.offset_difference(0,10000)
        rc = list(map(F,geo.geometry["camera_origin_body_m"]))
        # Pure yaw keeps depth*ray horizontal offset zero, so true Delta H
        # is simply (R1-R0)rc. Nominal origins are only one valid calibration.
        R0 = w.l.rotation(geo.q[0]["values"]);R1 = w.l.rotation(geo.q[10000]["values"])
        expected = [b-a for a,b in zip(w.g.mv(R0,rc),w.g.mv(R1,rc))]
        for a in range(2):self.contains(difference[a],expected[a])
        self.assertTrue(any(v.lo < v.hi for v in difference))

    def test_endpoint_identity_retains_vertical_and_tilt_terms(self):
        for axis in (1,2):
            geo = self.geometry();q = [F(9999,10001),F(0),F(0),F(0)];q[axis] = F(200,10001)
            geo.q[10000]["values"] = q
            rc = list(map(F,geo.geometry["camera_origin_body_m"]));rs = list(map(F,geo.geometry["sonar_origin_body_m"]))
            camera = [[1,0,0],[0,-1,0],[0,0,-1]];values = []
            for t,radius in ((0,F(.16)-F(.005)),(10000,F(.16)-F(.005)+F(1,2000))):
                R = w.l.rotation(geo.q[t]["values"])
                z = radius*R[2][2]-w.g.mv(R,rs)[2]
                G,_,_ = w.g.footprint([0,0,z],R,rc,camera);values.append(G)
            difference = geo.offset_difference(0,10000)
            for j in range(2):self.contains(difference[j],values[1][j]-values[0][j])

    def test_geometry_does_not_use_candidate_specific_caps(self):
        geo = self.geometry();states = [geo.state(2500,2500),geo.state(7500,2500)]
        rates = geo.coefficient_rates(states)
        self.assertTrue(all(v > 0 for row in rates for v in row))
        # A rate allowance stays nonzero even when two measured quaternions
        # happen to match: they do not specify the curve between readings.
        geo.q[10000]["values"] = [1,0,0,0]
        rates = geo.coefficient_rates([geo.state(5000,5000)])
        self.assertTrue(all(v > 0 for row in rates for v in row))

    def test_no_constructor_or_source_trajectory_dependency(self):
        path = Path(w.__file__)
        imports = [n.module or "" for n in ast.walk(ast.parse(path.read_text())) if isinstance(n,ast.ImportFrom)]
        for forbidden in ("native_constructed_history","native_source_quadrature","audit_native_source_closure"):
            self.assertFalse(any(forbidden in n for n in imports))

    def test_failed_new_bound_preserves_prior_without_authority(self):
        from unittest.mock import patch
        import audit_native_whole_window as driver
        context = {"sequence":1,"source_trace_sha256":"a"*64,"attitude_error_factor":"1","query_us":123}
        prior = {"combined_enclosure":[[-1,1],[-2,2]]}
        paths = {name:Path("/not-read-when-guard-is-mocked") for name in driver.PATHS}
        with patch.object(driver,"prepare",return_value=(context,{},prior,{})),patch.object(driver,"source_guards",return_value={}),patch.object(w,"audit",side_effect=ValueError("unresolved domain")):
            result = driver.calculate(paths,"a","b")
        self.assertEqual(result["status"],"unresolved_retain_prior")
        self.assertEqual(result["combined_enclosure_mps"],prior["combined_enclosure"])
        self.assertIsNone(result["analysis"]);self.assertFalse(result["control_admission"])
        self.assertFalse(result["uncertainty_qualified"])


if __name__ == "__main__":unittest.main()
