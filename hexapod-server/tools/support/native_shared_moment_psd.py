"""Bounded, test-local necessary PSD planes on genuine finite-scalar products.

For z=(c/b, (y1-mid1)/r1, (y2-mid2)/r2), a physical assignment has
M=[1;z][1;z]^T >= 0 and trace(M_cc)<=1. We retain a finite outer
relaxation: square/product envelopes, the SAME angle-ball trace, and a
bounded number of rational a^T M a >= 0 planes. This is NOT an SDP solve,
rank-one feasibility, a product-of-integrals identity, or qualification.
"""
from fractions import Fraction as F
import hashlib
import json
import math
import sys

from support import native_combined_dependency_cuts as combined

l = combined.l


def rational(value):
    return [str(F(value).numerator),str(F(value).denominator)]


def row_digest(rows):
    data = [[[k,rational(v)] for k,v in sorted(entries.items())]+[["box",rational(box[0]),rational(box[1])]]
            for entries,box in rows]
    return hashlib.sha256(json.dumps(data,separators=(",",":")).encode()).hexdigest()


def choose_blocks(program,records,primals,limit):
    """Deterministic numerical-candidate ranking, never truth-based selection."""
    grouped = {}
    for family in combined.products.families(program,records):
        lo,hi = map(F,program.bounds[family["scalar"]]);r = (hi-lo)/2
        if r <= 0 or family["radius"] <= 0:continue
        mid = (lo+hi)/2;b = family["radius"]
        scores = []
        for point in primals:
            c = [F(point[k])/b for k in family["angle"]];y = (F(point[family["scalar"]])-mid)/r
            z = [(F(point[k])-mid*F(point[a]))/(b*r) for a,k in zip(family["angle"],family["products"])]
            scores.append(sum((zi-ci*y)**2 for ci,zi in zip(c,z)))
        grouped.setdefault(tuple(family["angle"]),[]).append((max(scores),family))
    candidates = []
    for angle,items in sorted(grouped.items()):
        items.sort(key=lambda row:(-row[0],row[1]["scalar"]))
        if len(items) < 2:continue
        selected = [row[1] for row in items[:2]]
        candidates.append((sum(row[0] for row in items[:2]),angle,selected))
    candidates.sort(key=lambda row:(-row[0],row[1]))
    return [{"angle":angle,"radius":items[0]["radius"],"scalars":[item["scalar"] for item in items],
             "selection_score":float(score)} for score,angle,items in candidates[:limit]]


class Moments:
    def __init__(self,program,point_products):
        self.p = program;self.raw = point_products
        self.normalized = {};self.sources = {};self.products = {}

    def normalize(self,raw,mid,radius):
        mid,radius = F(mid),F(radius)
        l.require(radius > 0,"zero normalization radius")
        key = raw,mid,radius
        if key not in self.normalized:
            var = self.p.variable((-1.,1.));self.normalized[key] = var
            self.sources[var] = key
            self.p.row({var:radius,raw:-1},l.rounded_box(-mid,-mid))
        return self.normalized[key]

    def product(self,left,right):
        key = tuple(sorted((left,right)))
        if key in self.products:return self.products[key]
        p = self.p
        var = p.variable((0.,1.) if left == right else (-1.,1.))
        self.products[key] = var
        l.product(p,left,right,result=var)
        x,mx,rx = self.sources[left];y,my,ry = self.sources[right]
        original = self.raw.get(tuple(sorted((x,y))))
        if original is not None:
            entries = {var:rx*ry,original:-1}
            l.add_term(entries,y,mx);l.add_term(entries,x,my)
            p.row(entries,l.rounded_box(mx*my,mx*my))
        return var

    def block(self,selection):
        p = self.p
        normalized = [self.normalize(v,0,selection["radius"]) for v in selection["angle"]]
        for v in selection["scalars"]:
            lo,hi = map(F,p.bounds[v]);normalized.append(self.normalize(v,(lo+hi)/2,(hi-lo)/2))
        products = {(i,j):self.product(x,y) for i,x in enumerate(normalized)
                    for j,y in enumerate(normalized) if i <= j}
        p.row({products[i,i]:1 for i in range(3)},(0.,1.))
        return {"selection":selection,"variables":normalized,"products":products}


def matrix(block,primal):
    import numpy as np
    n = len(block["variables"]);out = np.ones((n+1,n+1))
    for i,var in enumerate(block["variables"]):out[0,i+1] = out[i+1,0] = primal[var]
    for (i,j),var in block["products"].items():out[i+1,j+1] = out[j+1,i+1] = primal[var]
    l.require(np.isfinite(out).all(),"nonfinite numerical moment candidate")
    return out


def psd_plane(block,direction,bounds):
    """Every rational direction is valid, regardless of eigensolver accuracy."""
    a = [F(v) for v in direction]
    l.require(len(a) == len(block["variables"])+1 and any(a),"invalid PSD plane direction")
    entries = {}
    for i,var in enumerate(block["variables"]):l.add_term(entries,var,2*a[0]*a[i+1])
    for (i,j),var in block["products"].items():l.add_term(entries,var,a[i+1]*a[j+1]*(1 if i == j else 2))
    entries = {k:v for k,v in entries.items() if v}
    lower = -a[0]*a[0]
    upper = max(lower,sum(max(v*F(b) for b in bounds[k]) for k,v in entries.items()))
    return entries,l.rounded_box(lower,upper)


def separators(blocks,primal,bounds,seen):
    import numpy as np
    rows = [];diagnostics = []
    for index,block in enumerate(blocks):
        values,vectors = np.linalg.eigh(matrix(block,primal))
        direction = tuple(F(float(x)).limit_denominator(65536) for x in vectors[:,0])
        entries,box = psd_plane(block,direction,bounds)
        exact = sum(v*F(primal[k]) for k,v in entries.items())-F(box[0])
        key = index,tuple(sorted(entries.items())),F(box[0])
        diagnostics.append({"block":index,"minimum_numerical_eigenvalue":float(values[0]),
                            "rational_stored_plane_margin":float(exact)})
        if exact < 0 and key not in seen:
            seen.add(key);rows.append((entries,box))
    return rows,diagnostics


class Kernel:
    """Single-process scoped workflow adapter; fixed block/round budgets."""
    def __init__(self,block_limit=8,round_limit=2):
        l.require(type(block_limit) is int and 1 <= block_limit <= 8,"block budget must be 1..8")
        l.require(type(round_limit) is int and 0 <= round_limit <= 2,"round budget must be 0..2")
        self.block_limit = block_limit;self.round_limit = round_limit
        self.primals = [];self.rounds = [];self.final_primals = [];self.blocks = [];self.seen = set()

    def build_recorded(self,build):
        result,self.records = combined.build_recorded(build)
        self.program = result[0]
        return result,self.records

    def families(self,program,records):return combined.families(program,records)
    def rows(self,program,records,mode):return combined.rows(program,records,mode)

    def census(self,cuts,primal):
        l.require(all(math.isfinite(v) for v in primal),"nonfinite baseline candidate")
        self.primals.append(list(primal))
        return combined.census(cuts,primal)

    def apply(self,program,cuts):
        l.require(program is self.program,"foreign moment program")
        old_bounds,old_rows = list(program.bounds),list(program.rows)
        self.baseline_bounds = old_bounds;self.baseline_rows_sha256 = row_digest(old_rows)
        self.selections = choose_blocks(program,self.records["products"],self.primals,self.block_limit)
        l.require(self.selections,"no complete two-scalar shared-angle block")
        result = combined.apply(program,cuts)
        self.moments = Moments(program,self.records["products"])
        self.blocks = [self.moments.block(row) for row in self.selections]
        l.require(program.bounds[:len(old_bounds)] == old_bounds and program.rows[:len(old_rows)] == old_rows,
                  "moment lift changed original equations or bounds")
        base_solve = program.solve
        def solve(objective,sign=1):
            best = None;best_info = None
            for iteration in range(self.round_limit+1):
                value,info = base_solve(objective,sign)
                if best is None or (value > best if sign == 1 else value < best):best,best_info = value,dict(info)
                primal = list(program.h.getSolution().col_value)
                candidate_seen = set(self.seen)
                proposed,diagnostics = separators(self.blocks,primal,program.bounds,candidate_seen)
                entry = {"objective":sorted(objective.items()),"sign":sign,"round":iteration,
                         "certified_bound":value,"block_diagnostics":diagnostics,
                         "added_psd_planes":len(proposed) if iteration < self.round_limit else 0}
                self.rounds.append(entry)
                print(json.dumps({"stage":"shared_moment_psd_round",**entry}),file=sys.stderr,flush=True)
                if iteration == self.round_limit or not proposed:
                    self.final_primals.append({"objective":sorted(objective.items()),"sign":sign,"values":primal})
                    break
                self.seen = candidate_seen
                for entries,box in proposed:program.row(entries,box)
            best_info["shared_moment_separation_rounds"] = iteration
            best_info["partial_psd_outer_relaxation_not_SDP_or_rank_one"] = True
            return best,best_info
        program.solve = solve
        result.update(new_variables=len(program.bounds)-len(old_bounds),
                      moment_initial_rows=len(program.rows)-len(old_rows)-result["added_rows"],
                      shared_moment_blocks=len(self.blocks),maximum_block_dimension=6,
                      block_limit=self.block_limit,separation_round_limit=self.round_limit,
                      original_point_product_semantics_retained=True,
                      integrated_product_not_equated_to_product_of_integrals=True)
        return result

    def bundle(self):
        p = self.program
        return {"schema_version":1,"kind":"guarded_relaxed_extrema_and_shared_moments_not_physical_witness",
            "baseline_objective_order":["x_min","x_max","y_min","y_max"],
            "baseline_variable_bounds":self.baseline_bounds,"baseline_rows_sha256":self.baseline_rows_sha256,
            "baseline_numerical_primals":self.primals,"final_numerical_primals":self.final_primals,
            "point_product_bindings":[[x,y,z] for (x,y),z in sorted(self.records["products"].items())],
            "angle_acquisitions":[{"identity":str(key[1]),"variables":row["variables"],"radius_exact":rational(row["radius"])}
                                  for key,row in sorted(p.angle_groups.items(),key=lambda item:tuple(item[1]["variables"]))],
            "blocks":[{"selection":{**b["selection"],"radius":rational(b["selection"]["radius"])},
                       "variables":b["variables"],"products":[[i,j,k] for (i,j),k in b["products"].items()]} for b in self.blocks],
            "normalization_bindings":[[var,raw,rational(mid),rational(radius)] for var,(raw,mid,radius) in self.moments.sources.items()],
            "final_bounds":p.bounds,"final_rows_sha256":row_digest(p.rows),"separation_rounds":self.rounds,
            "semantics":"Only recorded finite-scalar point products are reused; time-integrated covariance is never replaced by a product of means.",
            "nonlinear_feasibility_proved":False,"control_admission":False,"physical_operations":False}
