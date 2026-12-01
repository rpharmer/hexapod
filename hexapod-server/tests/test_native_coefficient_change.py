#!/usr/bin/env python3
"""Exact shared-calibration / independent-point-error controls, stdlib only."""
from fractions import Fraction as F
from pathlib import Path
import itertools
import sys
import unittest
from unittest import mock

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_coefficient_change as c
import audit_native_coefficient_change as driver


def nominal_quaternion(t,stationary=False):
    z = F(0) if stationary else F(t,2000000)
    base = [F(1),0,0,0] if stationary else [F(1),F(1,25),F(-3,100),F(2,5)]
    return [base[0]-base[3]*z,base[1]+base[2]*z,base[2]-base[1]*z,base[3]+base[0]*z]


def geometry(stationary=False):
    geometry = {"body_from_imu_wxyz":[1,0,0,0],"body_from_sonar_wxyz":[1,0,0,0],
        "body_from_camera_wxyz":[0,1,0,0],"imu_origin_body_m":[.04,-.025,.04],
        "camera_origin_body_m":[.035,.01,.04],"sonar_origin_body_m":[.02,-.01,.015],"range_bias_m":.005}
    policy = {"mount_angle_error_rad":.001,"origin_error_m":.0005,"gyro_base_error_radps":.001,
              "range_base_error_m":.001,"range_bias_error_m":.0005}
    supports = []
    for t in range(0,20001,5000):
        q = nominal_quaternion(t,stationary)
        supports.extend([{"role":"imu_quaternion","acquired_us":t,"values":q},
                         {"role":"imu_raw","acquired_us":t,"values":[0,0,9.80665,0,0,1]}])
    supports.append({"role":"sonar","acquired_us":10000,"values":[.18]})
    context = {"geometry":geometry,"policy":policy,"model":{"attitude_base_error_rad":.004,
        "reference_angle_error_rad":.001},"attitude_error_factor":"1/4","supports":supports}
    limits = {"angular_speed":2,"angular_acceleration":356,"range_rate":.08}
    return c.w.Geometry(context,limits)


class CoefficientChangeTests(unittest.TestCase):
    def assertContains(self,interval,point):
        self.assertLessEqual(interval.lo,point);self.assertLessEqual(point,interval.hi)

    def test_symmetric_product_and_quotient_exact(self):
        for a,b in itertools.product(([F(1,5),F(2,7)],[-F(1,5),F(1,8)]),
                                     ([F(2),F(3)],[-F(2),-F(3)])):
            da,db = a[1]-a[0],b[1]-b[0]
            self.assertEqual(c.product_change(a,b,da,db),a[1]*b[1]-a[0]*b[0])
            self.assertEqual(c.quotient_change(a,b,da,db),a[1]/b[1]-a[0]/b[0])

    def test_clipped_lipschitz_integral_exact_splits(self):
        self.assertEqual(c.clipped_lipschitz_integral(10,1,-1,1,0),1)
        self.assertEqual(c.clipped_lipschitz_integral(F(1,2),1,-1,1,0),F(3,4))
        self.assertEqual(c.clipped_lipschitz_integral(F(1,2),1,0,1,0),F(3,8))
        self.assertEqual(c.clipped_lipschitz_integral(F(1,2),1,-1,0,0),F(3,8))
        self.assertEqual(c.clipped_lipschitz_integral(1,0,-1,1,0),0)
        self.assertEqual(c.clipped_lipschitz_integral(0,1,-1,1,0),0)
        with self.assertRaises(ValueError):c.clipped_lipschitz_integral(-1,1,0,1,0)
        with self.assertRaises(ValueError):c.clipped_lipschitz_integral(1,1,1,0,0)

    def test_arbitrary_image_covariance_not_integral_as_sample(self):
        # K=t, f=sign(t), [-1,1]: integral f=0 but integral K*f=1.
        self.assertEqual(c.clipped_lipschitz_integral(1,1,-1,1,0),1)

    def test_zero_elapsed_change_is_zero_despite_unknown_calibration(self):
        geo = geometry()
        value = c.coefficient_change(geo,10000,10000)
        self.assertTrue(all(v.lo == v.hi == 0 for row in value for v in row))

    def test_nonzero_heading_tilt_mount_origins_and_independent_point_errors(self):
        geo = geometry()
        nominal = c.l.rotation([0,1,0,0])
        for sign,t in itertools.product((-1,0,1),(0,14500,20000)):
            mount = c.l.cayley([F(sign,10000),F(1,10000),F(-1,10000)])
            camera_mount = c.component.shared.mm(nominal,c.l.cayley([F(-sign,10000),F(1,10000),0]))
            sonar_mount = c.l.cayley([F(1,10000),F(sign,10000),0])
            rc = [F(x)+F(sign*(-1)**k,10000) for k,x in enumerate(geo.geometry["camera_origin_body_m"])]
            rs = [F(x)-F(sign*(-1)**k,10000) for k,x in enumerate(geo.geometry["sonar_origin_body_m"])]
            points = []
            for index,stamp in enumerate((10000,t)):
                # Independent opposite-signed errors, not a shared reading.
                Ri = c.component.shared.mm(c.l.rotation(nominal_quaternion(stamp)),
                    c.l.cayley([F(sign*(-1)**index,10000),F(-1,10000),F(sign*(-1)**index,5000)]))
                R = c.component.shared.mm(Ri,c.component.shared.transpose(mount))
                r = F(175,1000)+F(sign,10000)+F(stamp-10000,100000000)
                z = r*c.component.shared.mm(R,sonar_mount)[2][2]-c.g.mv(R,rs)[2]
                _,L,A = c.g.footprint([0,0,z],R,rc,camera_mount)
                points.append(c.g.rate_matrix(A,L))
            bounded = c.coefficient_change(geo,10000,t)
            for i,j in itertools.product(range(2),repeat=2):self.assertContains(bounded[i][j],points[1][i][j]-points[0][i][j])

    def test_equal_nominal_readings_do_not_cancel_independent_errors(self):
        geo = geometry(stationary=True)
        value = c.coefficient_change(geo,10000,20000)
        self.assertTrue(any(v.lo < 0 < v.hi for row in value for v in row))
        # Two actual opposite yaw errors can differ despite identical readings.
        matrices = [c.g.rate_matrix(c.component.shared.mm(c.l.cayley([0,0,e]),c.l.rotation([0,1,0,0])),F(1,5))
                    for e in (F(-1,1000),F(1,1000))]
        self.assertContains(value[0][1],matrices[1][0][1]-matrices[0][0][1])

    def test_all_time_gap_is_not_a_point_difference(self):
        geo = geometry()
        point = c.coefficient_change(geo,10000,10000,0)
        cell = c.coefficient_change(geo,10000,10000,500)
        self.assertTrue(any(x.abs_max() > y.abs_max() for a,b in zip(cell,point) for x,y in zip(a,b)))

    def test_strengthened_scope_restores_on_failure_and_does_not_widen(self):
        audit = driver.previous.audit
        context = {"sequence":314,"query_us":7302000,"attitude_error_factor":"1/4","source_trace_sha256":"s"}
        old = {"combined_enclosure_mps":[[-1,1],[-1,1]]}
        report = {"sequence":314,"query_us_unchanged":7302000,"attitude_error_factor":"1/4",
                  "source_trace_sha256":"s","combined_enclosure_mps":[[-.1,.1],[-.2,.2]]}
        artifact = {"prior_report":"/tmp/test-whole","prior_sha256":"h"}
        fake = lambda *args:(old,{},context,{},[])
        with mock.patch.object(audit,"prepare",fake):
            with self.assertRaisesRegex(RuntimeError,"injected"):
                with driver.strengthened_scope(report,artifact,{"test":True}):
                    actual,*_ = audit.prepare(Path("/tmp/test-whole"),"h")
                    self.assertEqual(actual["combined_enclosure_mps"],report["combined_enclosure_mps"])
                    raise RuntimeError("injected")
            self.assertIs(audit.prepare,fake)
            report["combined_enclosure_mps"][0] = [-2,2]
            with driver.strengthened_scope(report,artifact,{}):
                with self.assertRaises(ValueError):audit.prepare(Path("/tmp/test-whole"),"h")
            self.assertIs(audit.prepare,fake)


if __name__ == "__main__":unittest.main()
