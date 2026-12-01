"""E35 analysis-only identities for repeated representations of physical moments.

Pointwise envelopes may contract; acquisition/context/model identity may not.
Adding a new hull to an EXISTING variable preserves the old inequalities and
the physical quantity. No integral mean is promoted to a pointwise value.
"""
from fractions import Fraction as F

from support import native_small_angle_lift as l


def freeze(value):
    if isinstance(value, dict):
        return tuple((key, freeze(item)) for key, item in sorted(value.items()))
    if isinstance(value, (list, tuple)):
        return tuple(freeze(item) for item in value)
    if value is None or isinstance(value, (str, bool)):
        return value
    return l.number(value)


class MomentRegistry:
    def __init__(self):
        self.program, self.context = None, None
        self.frames, self.endpoints, self.cells = {}, {}, set()
        self.variables, self.identities, self.seen = {}, {}, set()
        self.passes, self.reuses, self.tightenings = 0, 0, 0

    def begin(self, program, context, frame, model):
        l.require(all(frame[name] == context[name] for name in
                      ("epoch", "profile_revision", "clock_domain", "geometry_sha256", "temporal_sha256", "inertial_sha256")),
                  "moment exposure disagrees with its source context")
        identity = freeze((context, model))
        l.require(self.program is None or self.program is program, "moment registry belongs to another program")
        l.require(self.context is None or self.context == identity, "moment context/calibration/model changed")
        sequence, end = frame["sequence"], frame["latest_end_us"]
        datum = freeze(frame)
        l.require(sequence not in self.frames or self.frames[sequence] == datum, "conflicting/retimed moment exposure ID")
        l.require(end not in self.endpoints or self.endpoints[end] == sequence, "relabelled moment exposure endpoint")
        intervals = {(a["time_us"], b["time_us"]) for a, b in zip(frame["nodes"], frame["nodes"][1:])}
        l.require(all(start < finish for start, finish in intervals), "invalid moment partition")
        for start, finish in intervals:
            l.require(all((start, finish) == old or finish <= old[0] or start >= old[1] for old in self.cells),
                      "partial moment partition overlap; no interpolation")
        self.program, self.context = program, identity
        self.frames[sequence], self.endpoints[end] = datum, sequence
        self.cells.update(intervals)
        self.seen.clear()
        self.passes += 1

    def _entry(self, key, identity, create, refine):
        l.require(self.program is not None, "unbound physical moment registry")
        signature = freeze(identity)
        l.require(key not in self.identities or self.identities[key] == signature, "conflicting physical moment binding")
        self.identities[key] = signature
        if key not in self.variables:
            self.variables[key] = create()
        elif key not in self.seen:
            refine(self.variables[key])
            self.reuses += 1
        self.seen.add(key)
        return self.variables[key]

    def scalar(self, key, bounds):
        p = self.program
        return self._entry(("scalar", key), key, lambda: p.variable(bounds), lambda value: self._restrict(value, bounds))

    def _restrict(self, variable, bounds):
        p = self.program
        lo, hi = max(p.bounds[variable][0], bounds[0]), min(p.bounds[variable][1], bounds[1])
        l.require(lo <= hi, "empty common physical moment domain")
        if (lo, hi) != tuple(p.bounds[variable]):
            l.require(p.h.changeColBounds(variable, lo, hi) == p.hs.HighsStatus.kOk, "optimizer rejected common moment bounds")
            p.bounds[variable] = (lo, hi)
            self.tightenings += 1

    def product(self, left, right):
        p = self.program
        identity = tuple(sorted((left, right)))
        def refine(value):
            l.product(p, left, right, result=value)
            ends = [F(x)*F(y) for x in p.bounds[left] for y in p.bounds[right]]
            self._restrict(value, l.rounded_box(min(ends), max(ends)))
        return self._entry(("product", identity), identity, lambda: l.product(p, left, right),
                           refine)

    def integrated_product(self, key, integral_x, integral_y, x_bounds, y_bounds, duration):
        p = self.program
        identity = (integral_x, integral_y, F(duration))
        def refine(value):
            l.integrated_product(p, integral_x, integral_y, x_bounds, y_bounds, duration, result=value)
            ends = [F(x)*F(y)*F(duration) for x in x_bounds for y in y_bounds]
            self._restrict(value, l.rounded_box(min(ends), max(ends)))
        return self._entry(("integrated_product", key), identity,
                          lambda: l.integrated_product(p, integral_x, integral_y, x_bounds, y_bounds, duration),
                          refine)

    def scale(self, variable, factor):
        p, factor = self.program, F(factor)
        key = ("scale", variable, factor)

        def create():
            ends = [factor*F(v) for v in p.bounds[variable]]
            value = p.variable(l.rounded_box(min(ends), max(ends)))
            p.row({value: 1, variable: -factor}, (0, 0))
            return value
        def refine(value):
            ends = [factor*F(v) for v in p.bounds[variable]]
            self._restrict(value, l.rounded_box(min(ends), max(ends)))
        return self._entry(key, key, create, refine)

    def sum(self, variables):
        p, identity = self.program, tuple(sorted(variables))
        key = ("sum", identity)

        def create():
            lo = sum((F(p.bounds[k][0]) for k in identity), F(0))
            hi = sum((F(p.bounds[k][1]) for k in identity), F(0))
            value = p.variable(l.rounded_box(lo, hi))
            row = {value: F(1)}
            for k in identity:
                l.add_term(row, k, -1)
            p.row(row, (0, 0))
            return value
        def refine(value):
            lo = sum((F(p.bounds[k][0]) for k in identity), F(0))
            hi = sum((F(p.bounds[k][1]) for k in identity), F(0))
            self._restrict(value, l.rounded_box(lo, hi))
        return self._entry(key, key, create, refine)

    def statistics(self):
        return {"passes": self.passes, "physical_variables": len(self.variables),
                "reused_hulls_or_identities": self.reuses, "original_rows_replaced": False,
                "derived_variable_boxes_contracted": self.tightenings,
                "means_substituted_for_pointwise_bounds": False}
