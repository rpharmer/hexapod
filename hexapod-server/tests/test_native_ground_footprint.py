#!/usr/bin/env python3
"""Exact rational kinematic identity tests, not sampled motion proofs."""
from fractions import Fraction as F
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_ground_footprint as g


def rotation(q):
    w,x,y,z = q
    return [[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
            [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
            [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]


class FootprintTests(unittest.TestCase):
    def test_exact_rate_identity_with_translation_roll_pitch_and_yaw(self):
        camera = [[1,0,0],[0,-1,0],[0,0,-1]]
        for axis in range(3):
            for t in (F(0),F(1,20),F(1,10)):
                q = [(1-t*t)/(1+t*t),0,0,0];q[axis+1] = 2*t/(1+t*t)
                r = rotation(q);p = [F(1,5),F(-1,10),F(14,100)];rc = [F(35,1000),F(1,100),F(4,100)]
                v = [F(13,100),F(-4,100),F(1,100)];w = [F(3,10),F(-2,10),F(15,100)]
                ground,depth,a = g.footprint(p,r,rc,camera)
                cdot = g.add(v,g.mv(r,g.cross(w,rc)))
                d = [row[2] for row in a];ddot = g.mv(r,g.cross(w,g.mv(camera,[0,0,1])))
                centre = g.add(p,g.mv(r,rc))
                depthdot = -cdot[2]/d[2]+centre[2]*ddot[2]/d[2]**2
                direct = g.add(cdot,g.add(g.scale(d,depthdot),g.scale(ddot,depth)))
                projected = g.mv(g.rate_matrix(a,depth),g.image_rate(cdot,w,camera,a,depth))
                self.assertEqual(ground[2],0);self.assertEqual(direct[2],0)
                self.assertEqual(projected,direct[:2])

    def test_nonzero_heading_does_not_confuse_body_and_local_axes(self):
        r = rotation(list(map(F,[0,0,0,1])));camera = [[1,0,0],[0,-1,0],[0,0,-1]]
        _,depth,a = g.footprint([0,0,F(1,5)],r,[0,0,0],camera)
        flow = g.image_rate([F(1,10),0,0],[0,0,0],camera,a,depth)
        self.assertLess(flow[0],0)
        self.assertEqual(g.mv(g.rate_matrix(a,depth),flow),[F(1,10),0])

    def test_weighted_force_current_velocity_closure_on_polynomial_translation(self):
        span = F(4,25);v0 = [F(1,10),F(-1,20)];acc = [F(3,5),F(-1,4)]
        displacement = [v0[a]*span+acc[a]*span**2/2 for a in range(2)]
        weighted = [acc[a]*span**2/2 for a in range(2)]
        actual = g.current_velocity_closure(displacement,[0,0],weighted,[0,0,0],span,[0,0])
        self.assertEqual(actual,[v0[a]+acc[a]*span for a in range(2)])

    def test_depth_and_span_domains_are_explicit(self):
        identity = [[1,0,0],[0,1,0],[0,0,1]]
        with self.assertRaises(ValueError):g.footprint([0,0,1],identity,[0,0,0],identity)
        with self.assertRaises(ValueError):g.current_velocity_closure([0,0],[0,0],[0,0],[0,0,0],0,[0,0])


if __name__ == "__main__":unittest.main()
