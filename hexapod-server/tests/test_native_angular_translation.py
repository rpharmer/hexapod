#!/usr/bin/env python3
"""Independent controls for the restricted numerical search and tail proof."""
from fractions import Fraction as F
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import check_native_angular_translation as independent
import certify_native_angular_tail as proof
import search_native_angular_translation as search
from support import native_angular_witness_contract as contract


class AngularTranslationTests(unittest.TestCase):
    def test_every_sign_is_required(self):
        self.assertTrue(search.self_test()["all_signs_required"])

    def test_report_cannot_loosen_unchanged_limit(self):
        expected={"limits":{"body_acceleration":9.9},"query_us":1042000}
        contract.require_same_configuration(dict(expected),expected)
        for changed in ({"limits":{"body_acceleration":10.},"query_us":1042000},
                        {"limits":{"body_acceleration":9.9},"query_us":1041000}):
            with self.assertRaisesRegex(ValueError,"unchanged original"):
                contract.require_same_configuration(changed,expected)

    def test_independent_normalized_derivatives(self):
        reference=independent.Reference.__new__(independent.Reference)
        reference.times=[1000000,2000000]
        position=[[0.,0.,.174],[.1,-.03,0.]]+[[0.]*3 for _ in range(4)]
        quaternion=[[1.,0.,0.,0.],[0.,0.,0.,.1]]+[[0.]*4 for _ in range(4)]
        reference.coefficients={0:(position,quaternion,1.)}
        for t in (.0,.2,.5,.9):
            state=reference.state(1000000+t*1e6)
            self.assertAlmostEqual(state["w"][2],.2/(1+(.1*t)**2),places=13)
            self.assertAlmostEqual(state["alpha"][2],-.004*t/(1+(.1*t)**2)**2,places=13)
            self.assertLess(max(abs(v) for v in state["w"][:2]),1e-14)

    def test_C2_angle_and_tail_rate(self):
        config={"start_us":1000000,"end_us":1040000}
        x=[0.]*14;x[0]=.001;x[8]=.0002;x[9]=.2
        for t in range(1000000,1040001,5000):
            angle,rate,accel=independent.scalar_angle(t,config,x,1)
            self.assertAlmostEqual(rate,0.,places=10)
            self.assertAlmostEqual(accel,0.,places=8)
            self.assertLessEqual(abs(angle),.001000000001)
        _,rate,accel=independent.scalar_angle(1042000,config,x,1)
        self.assertAlmostEqual(rate,.2,places=12)
        self.assertAlmostEqual(accel,0.,places=8)

    def test_trig_enclosures_and_symmetry(self):
        zero_sine,zero_cosine=proof.trig(proof.I())
        self.assertEqual((zero_sine.lo,zero_sine.hi),(0,0))
        self.assertEqual((zero_cosine.lo,zero_cosine.hi),(1,1))
        positive=proof.I(F(1,1000),F(1,500))
        s,c=proof.trig(positive);ns,nc=proof.trig(-positive)
        self.assertEqual((ns.lo,ns.hi),(-s.hi,-s.lo))
        self.assertEqual((c.lo,c.hi),(nc.lo,nc.hi))
        for t in (.001,.0015,.002):
            self.assertLessEqual(float(s.lo)-1e-18,math.sin(t))
            self.assertGreaterEqual(float(s.hi)+1e-18,math.sin(t))
        with self.assertRaises(ValueError):proof.trig(proof.I(F(1,10)))

    def test_directed_rounding_never_shrinks(self):
        for value in (proof.I(F(1,3),F(2,3)),proof.I(F(-2,3),F(-1,3)),proof.I(F(-1,7),F(1,7))):
            rounded=proof.outward_dyadic(value)
            self.assertLessEqual(rounded.lo,value.lo)
            self.assertGreaterEqual(rounded.hi,value.hi)
            self.assertEqual((rounded.lo*2**80).denominator,1)
            self.assertEqual((rounded.hi*2**80).denominator,1)

    def test_interval_integration_contains_closed_form_tail(self):
        position=[[F(0),F(0),F(14,100)]]+[[F(0)]*3 for _ in range(5)]
        orientation=[[F(1),F(0),F(0),F(0)]]+[[F(0)]*4 for _ in range(5)]
        geometry={"imu_origin_body_m":[.04,-.025,.04],"sonar_origin_body_m":[.02,-.01,.015],"gravity_mps2":9.80665}
        x=[F(0)]*14;x[10]=F(4)
        dp,dv=[proof.I() for _ in range(3)],[proof.I() for _ in range(3)]
        for k in range(20):
            u=proof.I(F(k,50),F(k+1,50))
            tail=proof.I(F(k,20),F(k+1,20))
            bounds,dp,dv,_=proof.candidate_panel(position,orientation,F(1,200),u,tail,x,1,1,dp,dv,F(1,10000),geometry)
            self.assertGreaterEqual(bounds["body_acceleration"],0)
        self.assertLessEqual(dv[0].lo,F(4,1000))
        self.assertGreaterEqual(dv[0].hi,F(4,1000))
        self.assertLessEqual(dp[0].lo,F(24,10**7))
        self.assertGreaterEqual(dp[0].hi,F(24,10**7))
        self.assertEqual((dv[1].lo,dv[1].hi),(0,0))

    def test_general_candidate_not_mislabelled_as_tail(self):
        x=[0.]*14;x[0]=.001
        with self.assertRaisesRegex(ValueError,"identical-observation"):
            proof.certify(b"",b"",{},x)


if __name__=="__main__":unittest.main()
