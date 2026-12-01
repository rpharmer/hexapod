"""Optional offline full-PSD oracle, with exact rational Gram certificates.

Clarabel only proposes primal/dual values. Every accepted bound is rebuilt
from the unchanged stored rows, finite boxes and explicitly rational PSD
Gram multipliers. No numerical feasibility or dual-cone assertion is trusted.
"""
from fractions import Fraction as F
import math
import time

from support import native_shared_moment_psd as base

l = base.l


def certificate(bounds,rows,blocks,objective,sign,multipliers,grams):
    l.require(sign in (1,-1) and len(multipliers) == len(rows) and len(grams) == len(blocks),"certificate dimensions")
    residual = [F(objective.get(k,0))*sign for k in range(len(bounds))];lower = F(0)
    for y,(entries,box) in zip(multipliers,rows):
        y = F(y);lower += min(y*F(box[0]),y*F(box[1]))
        for k,value in entries.items():residual[k] -= y*F(value)
    for block,vectors in zip(blocks,grams):
        n = len(block["variables"])+1
        l.require(all(len(v) == n for v in vectors),"PSD Gram dimension")
        # Each rational vector outer product is PSD by construction. No
        # floating-point eigensolver test is part of certificate validity.
        for vector in vectors:
            g = list(map(F,vector));lower -= g[0]*g[0]
            for i,k in enumerate(block["variables"]):residual[k] -= 2*g[0]*g[i+1]
            for (i,j),k in block["products"].items():residual[k] -= g[i+1]*g[j+1]*(1 if i == j else 2)
    for value,(lo,hi) in zip(residual,bounds):lower += min(value*F(lo),value*F(hi))
    bound = l.h.rounded(lower) if sign == 1 else l.h.rounded(-lower,True)
    return bound,lower


def gram_proposal(matrix):
    import numpy as np
    l.require(np.isfinite(matrix).all(),"nonfinite numerical cone dual")
    values,vectors = np.linalg.eigh((matrix+matrix.T)*.5)
    return [[float(x) for x in vectors[:,k]*math.sqrt(max(0.,float(value)))]
            for k,value in enumerate(values) if value > 0]


class Oracle:
    def __init__(self,program,blocks):
        import clarabel
        import numpy as np
        from scipy import sparse
        self.clarabel,self.np,self.sparse = clarabel,np,sparse
        self.p,self.blocks = program,blocks
        equalities,inequalities = [],[]
        for k,(entries,(lo,hi)) in enumerate(program.rows):
            if lo == hi:equalities.append((entries,hi,(k,-1)))
            else:
                inequalities.append((entries,hi,(k,-1)))
                inequalities.append(({i:-v for i,v in entries.items()},-lo,(k,1)))
        for k,(lo,hi) in enumerate(program.bounds):
            if lo == hi:equalities.append(({k:1},hi,None))
            else:inequalities.extend((({k:1},hi,None),({k:-1},-lo,None)))
        data,rr,cc,bb,self.row_map = [],[],[],[],[]
        for entries,right,mapping in [*equalities,*inequalities]:
            row = len(bb)
            for k,value in entries.items():rr.append(row);cc.append(k);data.append(float(value))
            bb.append(float(right));self.row_map.append(mapping)
        cones = [clarabel.ZeroConeT(len(equalities)),clarabel.NonnegativeConeT(len(inequalities))]
        self.offsets = []
        for block in blocks:
            self.offsets.append(len(bb));n = len(block["variables"])+1
            for j in range(n):
                for i in range(j+1):
                    scale = 1. if i == j else math.sqrt(2.)
                    if i == j == 0:bb.append(1.);continue
                    var = block["variables"][j-1] if i == 0 else block["products"][i-1,j-1]
                    rr.append(len(bb));cc.append(var);data.append(-scale);bb.append(0.)
            cones.append(clarabel.PSDTriangleConeT(n))
        self.A = sparse.csc_matrix((data,(rr,cc)),shape=(len(bb),len(program.bounds)))
        self.b = np.asarray(bb);self.cones = cones
        self.settings = clarabel.DefaultSettings()
        self.settings.verbose = False;self.settings.max_iter = 100;self.settings.time_limit = 30.
        self.settings.max_threads = 1
        self.settings.chordal_decomposition_enable = False
        self.settings.tol_gap_abs = self.settings.tol_gap_rel = self.settings.tol_feas = 1e-8

    def solve(self,objective,sign):
        np,clarabel = self.np,self.clarabel;p = self.p
        q = np.asarray([float(objective.get(k,0))*sign for k in range(len(p.bounds))])
        solver = clarabel.DefaultSolver(self.sparse.csc_matrix((len(q),len(q))),q,self.A,self.b,self.cones,self.settings)
        start = time.perf_counter();solution = solver.solve()
        l.require(len(solution.x) == len(p.bounds) and len(solution.z) == len(self.b) and
                  all(math.isfinite(x) for x in [*solution.x,*solution.z]),"missing/nonfinite conic proposal")
        linear = [0.]*len(p.rows)
        for mapping,value in zip(self.row_map,solution.z):
            if mapping is not None:
                k,weight = mapping;linear[k] += weight*value
        l.require(all(math.isfinite(x) for x in linear),"nonfinite aggregated row multiplier")
        grams = []
        for block,offset in zip(self.blocks,self.offsets):
            n = len(block["variables"])+1;m = np.zeros((n,n));at = offset
            for j in range(n):
                for i in range(j+1):
                    m[i,j] = m[j,i] = solution.z[at]/(1. if i == j else math.sqrt(2.));at += 1
            grams.append(gram_proposal(m))
        value,exact = certificate(p.bounds,p.rows,self.blocks,objective,sign,linear,grams)
        cert = {"objective":sorted(objective.items()),"sign":sign,"row_multipliers":linear,
                "rational_gram_vector_binary64_values":grams,"certified_bound":value,
                "exact_lower_bound":base.rational(exact)}
        info = {"numerical_status":str(solution.status),"numerical_primal_objective":float(np.dot(q,solution.x))*sign,
                "iterations":solution.iterations,"solver_elapsed_s":time.perf_counter()-start,
                "exact_rational_Gram_Lagrangian_bound":value,"certificate_gap_from_numerical_primal":abs(value-float(np.dot(q,solution.x))*sign),
                "numerical_success_not_used_as_certificate":True,"full_psd_constraints_requested":True,
                "nonlinear_feasibility_proved":False}
        return value,info,list(solution.x),cert


class Kernel(base.Kernel):
    def __init__(self,block_limit=8,round_limit=0,frozen=None):
        l.require(round_limit == 0,"full-cone oracle does not use finite separation rounds")
        super().__init__(block_limit,0);self.frozen = frozen;self.certificates = [];self.steps = []

    def apply(self,program,cuts):
        added = super().apply(program,cuts)
        expected = self.frozen["blocks"] if self.frozen is not None else None
        if expected is not None:
            signature = lambda rows:[(list(s["angle"]),list(s["scalars"]),base.rational(s["radius"])) for s in rows]
            old = [{**b["selection"],"radius":F(*map(int,b["selection"]["radius"]))} for b in expected]
            l.require(signature(self.selections) == signature(old),"changed frozen moment block selection")
        oracle = Oracle(program,self.blocks)
        def solve(objective,sign=1):
            value,info,point,cert = oracle.solve(objective,sign)
            self.certificates.append(cert);self.steps.append(info)
            self.final_primals.append({"objective":sorted(objective.items()),"sign":sign,"values":point})
            return value,info
        program.solve = solve
        added.update(full_psd_oracle=True,conic_max_iterations=100,conic_time_limit_s=30,
                     conic_threads=1,default_or_runtime_selection_changed=False)
        return added

    def bundle(self):
        result = super().bundle()
        result["complete_stored_rows"] = [[[k,float(v)] for k,v in sorted(entries.items())]+[["box",list(box)]]
                                           for entries,box in self.program.rows]
        result["exact_Gram_certificates"] = self.certificates
        result["conic_solver_steps"] = self.steps
        result["numerical_sqrt2_only_proposes_duals_not_used_in_exact_certificate"] = True
        return result
