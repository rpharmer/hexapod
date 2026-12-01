#!/usr/bin/env python3
"""Rational controls for named-variable Taylor enclosures and graph binding."""
from fractions import Fraction as F
from pathlib import Path
from types import SimpleNamespace
import itertools
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_shared_footprint as s


class Program:
    def __init__(self):self.bounds=[];self.rows=[]
    def variable(self,bounds):
        self.bounds.append(tuple(bounds));return len(self.bounds)-1
    def row(self,entries,bounds):self.rows.append((dict(entries),tuple(bounds)))


class SharedFootprintTests(unittest.TestCase):
    def contains(self,affine,values,exact):
        row,constant,remainder = affine.equation()
        error = F(exact)-constant-sum((F(values[k])*v for k,v in row.items()),F(0))
        self.assertLessEqual(remainder.lo,error);self.assertLessEqual(error,remainder.hi)

    def test_shared_named_variable_cancels_before_roundoff(self):
        p=Program();x=s.Affine.variable(p,p.variable((-1,1)))
        out=3*x-2*x-x
        self.assertEqual(out.a,{})
        self.assertEqual(out.interval().lo,0);self.assertEqual(out.interval().hi,0)

    def test_product_and_reciprocal_on_nonzero_midpoints(self):
        p=Program();x=s.Affine.variable(p,p.variable((2,3)));y=s.Affine.variable(p,p.variable((-1,1)))
        result=(x+y)/(x-y)
        for a,b in itertools.product((F(2),F(5,2),F(3)),(F(-1),F(0),F(1))):self.contains(result,[a,b],(a+b)/(a-b))

    def test_second_order_terms_not_discarded(self):
        p=Program();x=s.Affine.variable(p,p.variable((F(-1,10),F(1,10))))
        square=x*x
        self.assertEqual(square.a,{})
        self.contains(square,[F(1,10)],F(1,100));self.assertGreater(square.r.hi,0)

    def test_normalized_cayley_rotation_not_linear_skew_only(self):
        p=Program();bound=F(1,100)
        c=[s.Affine.variable(p,p.variable((-bound,bound))) for _ in range(3)]
        matrix=s.affine_rotation(c)
        for values in itertools.product((-bound,F(0),bound),repeat=3):
            exact=s.l.cayley(values)
            for i,j in itertools.product(range(3),repeat=2):self.contains(matrix[i][j],values,exact[i][j])

    def test_noncommuting_mount_products_enclose_exact_rotations(self):
        p=Program();bound=F(1,1000)
        x=[s.Affine.variable(p,p.variable((-bound,bound))) for _ in range(6)]
        actual=s.mm(s.affine_rotation(x[:3]),s.transpose(s.affine_rotation(x[3:])))
        values=[bound,-bound,bound,-bound,bound,bound]
        expected=s.mm(s.l.cayley(values[:3]),s.transpose(s.l.cayley(values[3:])))
        for i,j in itertools.product(range(3),repeat=2):self.contains(actual[i][j],values,expected[i][j])

    def test_full_geometry_encloses_independent_ground_ray_at_nonzero_heading(self):
        p=Program();radius=F(1,1000)
        v=[s.Affine.variable(p,p.variable((-radius,radius))) for _ in range(18)]
        r=s.Affine.variable(p,p.variable((F(14,100),F(17,100))))
        nominal=s.l.rotation([F(3,5),0,0,F(4,5)]);camera=[[1,0,0],[0,-1,0],[0,0,-1]]
        R=s.mm(s.mm(nominal,s.affine_rotation(v[:3])),s.transpose(s.affine_rotation(v[3:6])))
        Bc=s.mm(camera,s.affine_rotation(v[6:9]));Bs=s.affine_rotation(v[9:12]);A=s.mm(R,Bc)
        rc=[x+y for x,y in zip([F(35,1000),F(1,100),F(4,100)],v[12:15])]
        rs=[x+y for x,y in zip([F(2,100),F(-1,100),F(15,1000)],v[15:18])]
        cz=r*s.mm(R,Bs)[2][2]+s.mv(R,[x-y for x,y in zip(rc,rs)])[2]
        depth=-cz/A[2][2];H=[x+depth*row[2] for x,row in zip(s.mv(R,rc),A)]
        K=[[depth*(A[i][j]-A[i][2]*A[2][j]/A[2][2]) for j in range(2)] for i in range(2)]
        for sign,height in ((-1,F(14,100)),(0,F(31,200)),(1,F(17,100))):
            values=[F(sign*(-1)**k,4000) for k in range(18)]+[height]
            actual_R=s.mm(s.mm(nominal,s.l.cayley(values[:3])),s.transpose(s.l.cayley(values[3:6])))
            actual_Bc=s.mm(camera,s.l.cayley(values[6:9]));actual_Bs=s.l.cayley(values[9:12])
            actual_rc=[x+y for x,y in zip([F(35,1000),F(1,100),F(4,100)],values[12:15])]
            actual_rs=[x+y for x,y in zip([F(2,100),F(-1,100),F(15,1000)],values[15:18])]
            z=height*s.mm(actual_R,actual_Bs)[2][2]-s.mv(actual_R,actual_rs)[2]
            G,L,actual_A=s.w.g.footprint([0,0,z],actual_R,actual_rc,actual_Bc)
            actual_K=s.w.g.rate_matrix(actual_A,L)
            for i in range(2):
                self.contains(H[i],values,G[i])
                for j in range(2):self.contains(K[i][j],values,actual_K[i][j])

    def test_midpoint_coefficient_does_not_make_integral_a_sample(self):
        # K=t, f=-1 on [0,1/2), +1 on (1/2,1]: integral f=0,
        # but integral Kf=1/4. The independent variation allowance is sharp.
        self.assertEqual(s.midpoint_variation_radius([1],1,1),F(1,4))
        self.assertEqual(s.midpoint_variation_radius([2,3],4,F(1,10)),F(1,20))

    def test_domains_and_foreign_graphs_refused(self):
        p,q=Program(),Program();a=s.Affine.variable(p,p.variable((-1,1)))
        with self.assertRaises(ValueError):a.reciprocal()
        with self.assertRaises(ValueError):a+s.Affine(q,1)
        with self.assertRaises(ValueError):s.Affine.variable(p,50)
        with self.assertRaises(ValueError):s.midpoint_variation_radius([1],1,0)

    def test_depth_link_keeps_arbitrary_within_cell_variation(self):
        # L(t)=L0/(1+k*t); inverse depth is affine, so its integral
        # and the endpoint-depth product can be evaluated exactly.
        L0,k,h=F(1,5),F(2),F(1,1000)
        integral=(h+k*h*h/2)/L0
        rate=k*L0;minimum=L0/(1+k*h)
        self.assertLessEqual(abs(L0*integral-h),s.depth_product_radius(rate,h,minimum))
        self.assertEqual(s.depth_product_radius(0,h,L0),0)
        with self.assertRaises(ValueError):s.depth_product_radius(1,h,0)

    def test_absolute_state_binding_retains_relative_endpoint_origin(self):
        p=Program();p.bounds=[(-1,1)]*40
        frame={"sequence":1,"latest_end_us":20000,"nodes":[{"time_us":0,"attitude_source":{"role":4}},{"time_us":20000,"attitude_source":{"role":4}}]}
        state={"body":[[0,1],[2,3]],"IMU":[[4,5],[6,7]],"lever":[[8,9],[10,11]],
               "gyro":[[12,13,14],[15,16,17]],"endpoint":[18,19],"current":[20,21],"body_integral":[[22,23]]}
        hook=SimpleNamespace(frame=frame,recorded_state=state)
        result=s.binding_manifest(p,[20,21],{"hooks":[hook]}, {"source_trace_sha256":"a"*64,"sequence":1,"query_us":22000,"frames":[frame]})
        self.assertEqual(result["nodes"][0]["body"][0],[(0,F(1)),(18,F(1))])
        self.assertEqual(result["nodes"][0]["IMU"][0],[(4,F(1)),(10,F(1)),(18,F(1))])
        self.assertEqual(result["current_variables"],[20,21]);self.assertFalse(result["control_admission"])


if __name__ == "__main__":unittest.main()
