"""Necessary projected McCormick hulls for SAME-error-ball point products.

If ||c|| <= b, y in [ly,uy], and zi=ci*y, then for any direction u,
sum(ui*zi)=(sum(ui*ci))*y and |sum(ui*ci)|<=b*||u||. Apply the scalar
McCormick inequalities to these projections, retaining every old variable,
bound and row. c can be an acquisition-error vector and y an integral: no
within-cell covariance is replaced by a product of means.
"""
from fractions import Fraction as F

from support import native_moment_registry as original
from support import native_small_angle_lift as l
import audit_native_attitude_norm as norm


class RecordedMoments(original.MomentRegistry):
    def __init__(self):
        super().__init__()
        self.recorded_products = {}

    def product(self, left, right):
        result = super().product(left,right)
        key = tuple(sorted((left,right)))
        l.require(key not in self.recorded_products or self.recorded_products[key] == result,
                  "point-product identity changed during recording")
        self.recorded_products[key] = result
        return result


def build_recorded(build):
    """Scoped analysis instrumentation; registry is restored even on failure."""
    previous = original.MomentRegistry
    instances = []
    class Recorder(RecordedMoments):
        def __init__(self):
            super().__init__();instances.append(self)
    l.require(previous is RecordedMoments.__mro__[1],"nested/foreign moment instrumentation")
    try:
        original.MomentRegistry = Recorder
        result = build()
    finally:
        original.MomentRegistry = previous
    l.require(len(instances) == 1 and instances[0].program is result[0],"missing/foreign recorded moment registry")
    return result,instances[0].recorded_products


def directions(mode="pairs"):
    l.require(mode in ("pairs","mixed"),"unknown projected-product direction set")
    rows = [(1,1,0),(1,-1,0),(1,0,1),(1,0,-1),(0,1,1),(0,1,-1)]
    return rows+([(1,1,1),(1,1,-1),(1,-1,1),(1,-1,-1)] if mode == "mixed" else [])


def families(program, records):
    result = []
    for group in sorted(program.angle_groups.values(),key=lambda x:tuple(x["variables"])):
        angle = tuple(group["variables"])
        l.require(len(angle) == 3 and len(set(angle)) == 3,"malformed acquisition angle family")
        by_scalar = {}
        for (left,right),product in records.items():
            for component,variable in enumerate(angle):
                if variable not in (left,right):continue
                scalar = right if variable == left else left
                if scalar in angle:continue  # No invented interpretation of quadratic moments.
                slots = by_scalar.setdefault(scalar,{})
                l.require(component not in slots or slots[component] == product,"conflicting projection product")
                slots[component] = product
        for scalar,slots in sorted(by_scalar.items()):
            if set(slots) != {0,1,2}:continue  # Missing products stay in the old graph; never fabricated.
            result.append({"angle":angle,"radius":group["radius"],"scalar":scalar,
                           "products":tuple(slots[k] for k in range(3))})
    return result


def projected_rows(bounds,family,direction):
    angle,products,y = family["angle"],family["products"],family["scalar"]
    l.require(len(angle) == len(products) == len(direction) == 3 and any(direction),"projection dimension")
    # Outward rational square-root enclosure, SAME Cayley ball radius.
    radius = F(norm.radius_in_direction(family["radius"],direction))
    lx,ux = -radius,radius
    ly,uy = map(F,bounds[y])
    l.require(ly <= uy,"invalid scalar domain")
    rows = []
    for ax,ay,constant,lower in ((ly,lx,-lx*ly,True),(uy,ux,-ux*uy,True),
                                (uy,lx,-lx*uy,False),(ly,ux,-ux*ly,False)):
        entries = {}
        for u,c,z in zip(direction,angle,products):
            l.add_term(entries,z,F(u));l.add_term(entries,c,-ax*u)
        l.add_term(entries,y,-ay)
        entries = {k:v for k,v in entries.items() if v}
        lo = sum(min(v*F(b) for b in bounds[k]) for k,v in entries.items())
        hi = sum(max(v*F(b) for b in bounds[k]) for k,v in entries.items())
        rows.append((entries,(constant if lower else lo,hi if lower else constant)))
    return rows


def rows(program,records,mode="pairs"):
    result = []
    for number,family in enumerate(families(program,records)):
        for direction in directions(mode):
            for entries,bounds in projected_rows(program.bounds,family,direction):
                result.append((entries,bounds,{"family":number,"angle_variables":family["angle"],
                    "scalar":family["scalar"],"products":family["products"],"direction":direction}))
    return result


def census(cuts,primal):
    worst = F(0);violated = 0;by_family = {}
    for entries,(lo,hi),identity in cuts:
        value = sum(coefficient*F(primal[k]) for k,coefficient in entries.items())
        gap = max(F(0),lo-value,value-hi)
        if gap > 0:
            violated += 1;worst = max(worst,gap)
            family = identity["family"]
            by_family[family] = max(by_family.get(family,F(0)),gap)
    return {"violated_projected_rows":violated,"maximum_raw_row_violation":float(worst),
            "violated_families":len(by_family),
            "scope":"numerical LP-point diagnostic; mixed product units, not velocity attribution or physical witness"}


def apply(program,cuts):
    old_bounds,old_rows = list(program.bounds),list(program.rows)
    for entries,(lo,hi),_ in cuts:program.row(entries,l.rounded_box(lo,hi))
    l.require(program.bounds == old_bounds and program.rows[:len(old_rows)] == old_rows,
              "projected cuts changed old variables, boxes or inequalities")
    return {"added_rows":len(program.rows)-len(old_rows),"new_variables":0,
            "old_rows_and_boxes_retained":True,"angle_ball_radius_changed":False,
            "integral_mean_replaced_by_point_value":False,"control_admission":False}
