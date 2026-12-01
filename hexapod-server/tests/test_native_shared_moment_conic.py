#!/usr/bin/env python3
"""Exact Gram-bound tests require no numerical packages by default."""
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from support import native_shared_moment_conic as conic
import check_native_shared_moment_conic as checker
import audit_native_shared_moments_conic as driver


class GramTests(unittest.TestCase):
    def test_linear_row_sign_and_finite_box_residual(self):
        rows = [({0:1},(-1.,1.))]
        lo,exact = conic.certificate([(-2,2)],rows,[],{0:1},1,[1.],[])
        hi,_ = conic.certificate([(-2,2)],rows,[],{0:1},-1,[-1.],[])
        self.assertEqual((lo,hi,exact),(-1.,1.,-1))
        # Any multiplier is safe; no numerical dual-feasibility assumption.
        self.assertLessEqual(conic.certificate([(-2,2)],rows,[],{0:1},1,[-12.],[])[0],-1)

    def test_exact_gram_certificate_is_tight_on_known_one_dimensional_psd_ball(self):
        blocks = [{"variables":[0],"products":{(0,0):1}}]
        for sign in (1,-1):
            g = [[.5,.5*sign],[.5,.5*sign]]
            value,exact = conic.certificate([(-2,2),(0,1)],[],blocks,{0:1},sign,[],[g])
            self.assertEqual(exact,-1);self.assertEqual(value,-sign)

    def test_arbitrary_rational_gram_proposals_never_cut_physical_curve(self):
        blocks = [{"variables":[0],"products":{(0,0):1}}]
        for g in ([[1.,-2.]],[[.125,.25],[.5,-.75]],[]):
            for sign in (1,-1):
                bound,_ = conic.certificate([(-1,1),(0,1)],[],blocks,{0:1},sign,[],[g])
                for x in (F(-1),F(-1,2),F(0),F(1,2),F(1)):
                    self.assertTrue(F(bound) <= x if sign == 1 else F(bound) >= x)

    def test_dimension_mismatch_rejected(self):
        with self.assertRaises(ValueError):conic.certificate([(-1,1)],[],[],{0:1},1,[1.],[])
        with self.assertRaises(ValueError):conic.certificate([(-1,1),(0,1)],[],[{"variables":[0],"products":{(0,0):1}}],{0:1},1,[],[[[1.]]])

    def test_independent_polynomial_replay_matches_and_detects_changed_gram(self):
        block = {"variables":[0],"products":[[0,0,1]]}
        for sign in (1,-1):
            cert = {"objective":[[0,1]],"sign":sign,"row_multipliers":[],
                    "rational_gram_vector_binary64_values":[[[.5,.5*sign],[.5,.5*sign]]]}
            self.assertEqual(checker.lower_bound([(-2,2),(0,1)],[],[block],cert),-1)
            cert["rational_gram_vector_binary64_values"] = [[]]
            self.assertEqual(checker.lower_bound([(-2,2),(0,1)],[],[block],cert),-2)

    def test_oracle_workflow_restores_driver_and_arguments_on_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory)/"input.json";source.write_text("{}")
            frozen = Path(directory)/"frozen.json"
            frozen.write_text(json.dumps({"kind":"guarded_relaxed_extrema_and_shared_moments_not_physical_witness",
                "control_admission":False,"source_and_input_sha256":{str(source):hashlib.sha256(source.read_bytes()).hexdigest()},
                "sequence":1,"attitude_error_factor":"1"}))
            args = ["oracle","--frozen-moment-bundle",str(frozen),"--frozen-moment-bundle-sha256",hashlib.sha256(frozen.read_bytes()).hexdigest(),"--sequence","1"]
            for flag in ("--history","--parent","--graph","--packets","--force-report","--motion-report","--force-norm-report","--source-closure"):
                args.extend((flag,str(source)))
            old,argv = driver.driver.Kernel,sys.argv
            with patch.object(sys,"argv",args),patch.object(driver.driver,"main",side_effect=RuntimeError("deliberate")):
                with self.assertRaises(RuntimeError):driver.main()
            self.assertIs(driver.driver.Kernel,old);self.assertIs(sys.argv,argv)


def solver_challenge():
    class Toy:
        bounds = [(-2.,2.),(0.,1.)];rows = []
    blocks = [{"variables":[0],"products":{(0,0):1}}]
    oracle = conic.Oracle(Toy(),blocks);results = []
    for sign in (1,-1):
        bound,info,point,cert = oracle.solve({0:1},sign)
        if info["numerical_status"] != "Solved":raise ValueError("analytic full-cone oracle did not solve")
        if not (bound <= -1 and bound > -1.001 if sign == 1 else bound >= 1 and bound < 1.001):
            raise ValueError("exact certificate misses analytic PSD optimum")
        repeated,_ = conic.certificate(Toy.bounds,Toy.rows,blocks,dict(cert["objective"]),cert["sign"],
                                      cert["row_multipliers"],cert["rational_gram_vector_binary64_values"])
        if repeated != bound:raise ValueError("Gram certificate not replayable")
        results.append(info)
    import clarabel,numpy,scipy,highspy
    import test_native_shared_moments as source
    continuous = source.solver_challenge(kernel_factory=lambda:conic.Kernel(2,0))
    return {"kind":"full_psd_analytic_Gram_controls_not_qualification","results":results,
        "zero_and_nonzero_continuous_sources":continuous,
        "versions":{"clarabel":clarabel.__version__,"numpy":numpy.__version__,"scipy":scipy.__version__,"highspy":highspy.Highs().version()},
        "control_admission":False,"physical_operations":False}


if __name__ == "__main__":
    if "--solver-challenge" in sys.argv:print(json.dumps(solver_challenge(),allow_nan=False))
    else:unittest.main()
