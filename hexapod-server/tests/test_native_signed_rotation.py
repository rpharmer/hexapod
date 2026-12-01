#!/usr/bin/env python3
"""Signed sensor-frame transport controls; no optional numeric solver needed."""
from fractions import Fraction as F
from pathlib import Path
import sys
import unittest
from unittest import mock

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_signed_rotation as s
import audit_native_signed_rotation as driver
from test_native_coefficient_change import geometry,nominal_quaternion


class SignedRotationTests(unittest.TestCase):
    def assertContains(self,interval,value):
        self.assertLessEqual(interval.lo,value);self.assertLessEqual(value,interval.hi)

    def actual(self,t):return s.l.rotation(nominal_quaternion(t))

    def test_sensor_frame_right_derivative_noncommuting_heading_tilt(self):
        geo = geometry();transport = s.Transport(geo)
        for t in (0,5000,12500,20000):
            # q(t)=qbase*(1,0,0,t/2e6); true omega_z=1/(1+(t/2e6)^2).
            rate = 1/(1+F(t,2000000)**2)
            actual = s.previous.component.shared.mm(self.actual(t),s.skew([s.I(),s.I(),s.I(rate)]))
            bounded = transport.derivative(t,0)
            for i in range(3):
                for j in range(3):
                    self.assertContains(bounded[i][j],actual[i][j].lo)
                    self.assertContains(bounded[i][j],actual[i][j].hi)

    def test_exact_rational_rotation_differences_and_reverse_time(self):
        transport = s.Transport(geometry())
        for anchor,t in ((10000,0),(10000,20000),(5000,14500),(14500,5000)):
            a,b = self.actual(anchor),self.actual(t);bounded = transport.difference(anchor,t)
            for i in range(3):
                for j in range(3):self.assertContains(bounded[i][j],b[i][j]-a[i][j])
        forward,reverse = transport.integral(5000,14500),transport.integral(14500,5000)
        for i in range(3):
            for j in range(3):self.assertEqual((forward[i][j].lo,forward[i][j].hi),(-reverse[i][j].hi,-reverse[i][j].lo))

    def test_uncertain_target_tail_not_collapsed_to_centre(self):
        transport = s.Transport(geometry());bounded = transport.difference(10000,10000,500)
        for t in (9500,9750,10000,10250,10500):
            a,b = self.actual(10000),self.actual(t)
            for i in range(3):
                for j in range(3):self.assertContains(bounded[i][j],b[i][j]-a[i][j])
        self.assertTrue(any(v.abs_max() for row in bounded for v in row))
        self.assertTrue(all(v.lo == v.hi == 0 for row in transport.difference(10000,10000) for v in row))

    def test_all_time_gyro_expansion_and_sensor_mount_not_double_applied(self):
        geo = geometry();transport = s.Transport(geo)
        point,cell = transport.gyro(10000,0),transport.gyro(10000,500)
        self.assertGreater(cell[0].hi,point[0].hi)
        old = [(v.lo,v.hi) for v in cell];geo.mount = F(1,5)
        self.assertEqual(old,[(v.lo,v.hi) for v in transport.gyro(10000,500)])

    def test_stationary_signed_history_is_sharper_than_whole_speed_norm(self):
        geo = geometry(stationary=True);geo.A = F(0)
        for row in geo.raw.values():row["values"][3:] = [0,0,0]
        transport = s.Transport(geo);value = transport.difference(5000,15000)
        self.assertLess(max(v.abs_max() for row in value for v in row),F(1,10000))
        self.assertTrue(all(v.lo <= 0 <= v.hi for row in value for v in row))

    def test_direct_integrals_do_not_subtract_independent_prefixes(self):
        transport = s.Transport(geometry());calls = []
        def derivative(t,gap):
            calls.append((t,gap))
            return [[s.I(1) if i == j else s.I() for j in range(3)] for i in range(3)]
        with mock.patch.object(transport,"derivative",derivative):value = transport.integral(1000,2000)
        self.assertTrue(all(t-gap >= 1000 for t,gap in calls))
        for i in range(3):self.assertContains(value[i][i],F(1,1000))

    def test_domains_do_not_read_outside_retained_window(self):
        transport = s.Transport(geometry())
        for args in ((-1,1000,0),(1000,0,500),(10000,20000,1),(1000,2000,-1)):
            with self.assertRaises(ValueError):transport.difference(*args)
        with self.assertRaises(ValueError):transport.integral(0,20001)

    def test_paired_coefficient_bound_is_subset_of_previous_geometry(self):
        geo = geometry();transport = s.Transport(geo)
        for t in (500,9500,10500,19500):
            old = s.BASE_CHANGE(geo,10000,t,500)
            new = s.coefficient_change(geo,transport,10000,t,500)
            for i in range(2):
                for j in range(2):self.assertLessEqual(old[i][j].lo,new[i][j].lo);self.assertLessEqual(new[i][j].hi,old[i][j].hi)

    def test_true_coefficients_with_unknown_fixed_mounts_origins_and_bias(self):
        geo = geometry();transport = s.Transport(geo);math = s.previous.component.shared
        for sign in (-1,0,1):
            imu_mount = s.l.cayley([F(sign,10000),F(1,10000),F(-1,10000)])
            camera_mount = math.mm(s.l.rotation([0,1,0,0]),s.l.cayley([F(-sign,10000),F(1,10000),0]))
            sonar_mount = s.l.cayley([F(1,10000),F(sign,10000),0])
            rc = [F(x)+F(sign*(-1)**k,10000) for k,x in enumerate(geo.geometry["camera_origin_body_m"])]
            rs = [F(x)-F(sign*(-1)**k,10000) for k,x in enumerate(geo.geometry["sonar_origin_body_m"])]
            constant_sensor_error = s.l.cayley([F(sign,10000),F(-1,10000),F(sign,5000)])
            def exact(t):
                Ri = math.mm(self.actual(t),constant_sensor_error)
                R = math.mm(Ri,math.transpose(imu_mount))
                ray = F(175,1000)+F(sign,10000)+F(t-10000,100000000)
                z = ray*math.mm(R,sonar_mount)[2][2]-s.g.mv(R,rs)[2]
                _,depth,A = s.g.footprint([0,0,z],R,rc,camera_mount)
                return s.g.rate_matrix(A,depth)
            first = exact(10000)
            for t in (0,14500,20000):
                point = exact(t);bound = s.coefficient_change(geo,transport,10000,t)
                for i in range(2):
                    for j in range(2):self.assertContains(bound[i][j],point[i][j]-first[i][j])

    def test_scoped_coefficient_hook_restored_on_failure(self):
        original = s.previous.coefficient_change
        with mock.patch.object(s,"BASE_APPEND",side_effect=RuntimeError("injected")):
            with self.assertRaisesRegex(RuntimeError,"injected"):s.append_closure(None,None,None,None,None)
        self.assertIs(s.previous.coefficient_change,original)

    def test_strongest_prior_scope_restores_and_rejects_widening(self):
        audit = driver.previous.previous.audit
        context = {"sequence":314,"query_us":7302000,"attitude_error_factor":"1/4","source_trace_sha256":"s"}
        old = {"combined_enclosure_mps":[[-1,1],[-1,1]]}
        report = {"sequence":314,"query_us_unchanged":7302000,"attitude_error_factor":"1/4",
                  "source_trace_sha256":"s","combined_enclosure_mps":[[-.1,.1],[-.2,.2]]}
        artifact = {"prior_report":"/tmp/test-whole","prior_sha256":"h"}
        fake = lambda *args:(old,{},context,{},[])
        with mock.patch.object(audit,"prepare",fake):
            with self.assertRaisesRegex(RuntimeError,"injected"):
                with driver.strongest_scope(report,artifact,{"test":True}):
                    actual,*_ = audit.prepare(Path("/tmp/test-whole"),"h")
                    self.assertEqual(actual["combined_enclosure_mps"],report["combined_enclosure_mps"])
                    raise RuntimeError("injected")
            self.assertIs(audit.prepare,fake)
            report["combined_enclosure_mps"][0] = [-2,2]
            with driver.strongest_scope(report,artifact,{}):
                with self.assertRaises(ValueError):audit.prepare(Path("/tmp/test-whole"),"h")


if __name__ == "__main__":unittest.main()
