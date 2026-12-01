#!/usr/bin/env python3
"""Exact identity and whole-time interval controls; no optional solver needed."""
from fractions import Fraction as F
from pathlib import Path
from types import SimpleNamespace
import itertools
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_component_image_rate as c
import audit_native_component_image_rate as driver


class ComponentImageTests(unittest.TestCase):
    def assertContained(self,interval,value):
        self.assertLessEqual(interval.lo,value);self.assertLessEqual(value,interval.hi)

    def test_combined_identity_heading_tilt_vertical_and_mount(self):
        for rotation_error,mount_error in itertools.product(([0,0,0],[F(1,10),F(-1,20),F(2,5)]),
                                                          ([0,0,0],[F(1,100),0,F(-1,100)])):
            R = c.l.cayley(rotation_error)
            B = c.shared.mm([[1,0,0],[0,-1,0],[0,0,-1]],c.l.cayley(mount_error))
            v,omega,r = [F(1,4),F(-1,5),F(1,7)],[F(1,3),F(-1,4),F(1,2)],[F(3,100),F(1,100),F(4,100)]
            camera_velocity = c.g.add(v,c.g.mv(R,c.g.cross(omega,r)))
            expected = c.g.image_rate(camera_velocity,omega,B,c.shared.mm(R,B),F(1,5))
            self.assertEqual(c.image_rate(v,omega,R,B,r,F(1,5)),expected)

    def test_known_lever_spin_cancellation_is_not_sum_of_norms(self):
        R = c.l.rotation([1,0,0,0]);B = c.l.rotation([0,1,0,0])
        rate = c.image_rate([0,0,0],[0,1,0],R,B,[0,0,F(1,25)],F(1,5))
        self.assertEqual(rate,[F(-4,5),0])
        self.assertLess(abs(rate[0]),1+F(1,5))

    def test_interval_identity_contains_jointly_perturbed_points(self):
        I,radius = c.I,F(1,1000)
        nominalR = c.l.cayley([F(1,10),F(-1,20),F(2,5)])
        nominalB = c.l.rotation([0,1,0,0])
        R = [[I(x)+c.w.symmetric(radius) for x in row] for row in nominalR]
        B = [[I(x)+c.w.symmetric(radius) for x in row] for row in nominalB]
        v = [I(F(1,5))+c.w.symmetric(radius),I(F(-1,10)),I(F(1,20))]
        omega = [I(F(1,4)),I(F(-1,3))+c.w.symmetric(radius),I(F(1,2))]
        origin = [I(F(3,100)),I(F(1,100)),I(F(4,100))+c.w.symmetric(radius)]
        bounded = c.image_rate(v,omega,R,B,origin,I(F(19,100),F(21,100)))
        for sign in (-1,0,1):
            actual = c.image_rate([F(1,5)+sign*radius,F(-1,10),F(1,20)],
                [F(1,4),F(-1,3)+sign*radius,F(1,2)],nominalR,nominalB,
                [F(3,100),F(1,100),F(4,100)+sign*radius],F(1,5)+sign*F(1,100))
            for interval,value in zip(bounded,actual):self.assertContained(interval,value)

    def test_unit_component_derivative_preserves_vertical_geometry(self):
        self.assertEqual(c.component_rate(c.I(1),2),0)
        self.assertEqual(c.component_rate(c.I(-1),2),0)
        self.assertEqual(c.component_rate(c.I(-1,1),2),2)
        cap = c.component_rate(c.I(F(3,5)),F(2))
        self.assertGreaterEqual(cap,F(8,5));self.assertLess(cap,F(16001,10000))
        with self.assertRaises(ValueError):c.component_rate(c.I(2),1)

    def test_point_gyro_is_expanded_over_entire_cell(self):
        e = c.Envelope.__new__(c.Envelope)
        e.geo = SimpleNamespace(W=F(2),A=F(100),policy={"gyro_base_error_radps":F(1,1000)},
                                raw={0:{"values":[0,0,0,F(1,2),0,0]}})
        e.Bi = [[c.I(x) for x in row] for row in c.l.rotation([1,0,0,0])]
        point,cell = e.gyro(0,0),e.gyro(0,1000)
        self.assertContained(cell[0],F(3,5))
        self.assertGreater(cell[0].hi,point[0].hi)
        self.assertLess(cell[0].lo,point[0].lo)
        self.assertLessEqual(max(x.abs_max() for x in cell),2)

    def test_all_real_gyro_acquisitions_intersect_and_mount_retained(self):
        e = c.Envelope.__new__(c.Envelope)
        e.geo = SimpleNamespace(W=F(2),A=F(100),policy={"gyro_base_error_radps":F(1,1000)},
            raw={0:{"values":[0,0,0,F(1,2),0,0]},1000:{"values":[0,0,0,F(3,5),0,0]}})
        e.Bi = c.w.rotation_box([1,0,0,0],F(1,1000))
        bounds = e.gyro(500,500)
        self.assertContained(bounds[0],F(1,2));self.assertContained(bounds[0],F(3,5))
        self.assertGreater(bounds[1].hi,F(1,10))

    def test_axiswise_midpoint_covariance_never_dropped(self):
        self.assertEqual(c.weighted_radius([2,3],[4,5],F(1,10)),F(23,400))
        self.assertEqual(c.weighted_radius([1,0],[1,100],1),F(1,4))
        for args in (([1],[1],1),([1,1],[-1,1],1),([1,1],[1,1],0)):
            with self.assertRaises(ValueError):c.weighted_radius(*args)

    def test_inherited_guard_cannot_hide_a_live_source_change(self):
        need = c.l.require
        self.assertEqual(driver.merge_guarded_sources({"a":"x"},{"a":"x","b":"y"},
            lambda name:{"a":"x","b":"y"}[name],need),{"a":"x","b":"y"})
        with self.assertRaises(ValueError):
            driver.merge_guarded_sources({"a":"new"},{"a":"old"},lambda name:"new",need)
        with self.assertRaises(ValueError):
            driver.merge_guarded_sources({}, {"a":"old"},lambda name:"new",need)
        with self.assertRaises(ValueError):
            driver.merge_guarded_sources({"a":"other"},{"a":"old"},lambda name:"old",need)

    def test_stationary_complete_envelope_retains_nonzero_allowances(self):
        geometry = {"body_from_imu_wxyz":[1,0,0,0],"body_from_sonar_wxyz":[1,0,0,0],
            "body_from_camera_wxyz":[0,1,0,0],"imu_origin_body_m":[.04,-.025,.04],
            "camera_origin_body_m":[.035,.01,.04],"sonar_origin_body_m":[.02,-.01,.015],
            "range_bias_m":.005}
        policy = {"mount_angle_error_rad":.001,"origin_error_m":.0005,"gyro_base_error_radps":.001,
                  "range_base_error_m":.001,"range_bias_error_m":.0005}
        supports = []
        for t in range(0,20001,5000):
            supports.extend([{"role":"imu_quaternion","acquired_us":t,"values":[1,0,0,0]},
                             {"role":"imu_raw","acquired_us":t,"values":[0,0,9.80665,0,0,0]}])
        supports.append({"role":"sonar","acquired_us":0,"values":[.18]})
        frame = {"nodes":[{"time_us":0}],"latest_end_us":20000,"after":[[-.02,.02]]*2,
                 "body_endpoint":[[-.2,.2]]*2}
        context = {"geometry":geometry,"policy":policy,"model":{"attitude_base_error_rad":.004,
            "reference_angle_error_rad":.001,"accelerometer_bias_sensor":[0,0,0],"bias_norm_error_mps2":.002},
            "attitude_error_factor":1,"supports":supports,"frames":[frame],"flow_start_us":0,"end_us":20000,
            "force_integrals":{t:[0,0,9.80665*.005] for t in range(0,20000,5000)}}
        limits = {"angular_speed":1.3,"angular_acceleration":356,"force_norm":45,
                  "range_rate":.08,"body_acceleration":9.7}
        envelope = c.Envelope(context,limits,{"combined_enclosure_mps":[[-.05,.05]]*2})
        caps,detail = envelope.exposure(frame,5)
        self.assertEqual(detail["cell_count"],20)
        self.assertTrue(all(0 < x < 5 for x in caps))
        self.assertLess(c.w.box(detail["all_time_body_velocity_mps"][2]).abs_max(),F(1,5))
        for bounds in detail["component_image_rate_radps"]:self.assertContained(c.w.box(bounds),0)


if __name__ == "__main__":unittest.main()
