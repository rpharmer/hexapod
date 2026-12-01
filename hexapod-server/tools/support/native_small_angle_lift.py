"""E30 analysis-only exact-rational Cayley rotation lift and moment hulls.

For a right rotation error of angle <= e, c=2*tan(angle/2)*axis satisfies
||c|| <= b=e/(1-e^2/8), since sin(x)<=x and cos(x)>=1-x^2/2.
R(c)=I+([c]x+[c]x^2/2)/(1+||c||^2/4). Therefore
||R(c)-I-[c]x|| = ||c||^2/(2*sqrt(1+||c||^2/4)) <= b^2/2.
The linear variables are an outer lift; their box is not a feasibility proof.
No sensor, estimator or production module imports this file.
"""
from fractions import Fraction as F
import math

import audit_native_horizon_lp as h
import audit_native_motion_enclosure as m


def require(value, reason):
    if not value:
        raise ValueError(reason)


def number(value):
    require(type(value) in (int, float, F) and (not isinstance(value, float) or math.isfinite(value)), "nonfinite/non-real lift datum")
    return F(value)


def vector(value, size=3):
    require(len(value) == size, "lift vector dimension")
    return tuple(number(x) for x in value)


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def dot(a, b):
    return sum((x*y for x, y in zip(a, b)), F(0))


def matvec(matrix, value):
    return tuple(dot(row, value) for row in matrix)


def rotation(quaternion):
    w, x, y, z = vector(quaternion, 4)
    norm2 = w*w+x*x+y*y+z*z
    require(F(1, 4) <= norm2 <= 4, "unsupported/singular nominal quaternion")
    # Exact normalized rotation, even for non-unit binary64 input. No
    # floating normalization, trigonometry or hand-selected rounding guard.
    return tuple(tuple(v/norm2 for v in row) for row in (
        (w*w+x*x-y*y-z*z, 2*(x*y-w*z), 2*(x*z+w*y)),
        (2*(x*y+w*z), w*w-x*x+y*y-z*z, 2*(y*z-w*x)),
        (2*(x*z-w*y), 2*(y*z+w*x), w*w-x*x-y*y+z*z)))


def cayley(value):
    value = vector(value)
    return rotation((F(1), *(x/2 for x in value)))


def radius(angle):
    angle = number(angle)
    require(0 <= angle <= F(1, 4), "small-angle lift domain exceeded")
    return angle/(1-angle*angle/8)


def norm_upper(bounds):
    values = [tuple(number(v) for v in row) for row in bounds]
    require(all(len(row) == 2 and row[0] <= row[1] for row in values), "invalid norm boxes")
    return m.sqrt_endpoint(sum((max(abs(lo), abs(hi))**2 for lo, hi in values), F(0)), True)


def rotated_vector(matrix, value):
    """constant[axis] + sum_j coefficient[axis][j]*c[j], plus b^2/2*||v||."""
    value = vector(value)
    basis = [tuple(F(k == j) for k in range(3)) for j in range(3)]
    columns = [matvec(matrix, cross(tuple(axis), value)) for axis in basis]
    return matvec(matrix, value), tuple(tuple(column[k] for column in columns) for k in range(3))


def rounded_box(lo, hi):
    return h.rounded(lo), h.rounded(hi, True)


def add_term(row, key, coefficient):
    row[key] = row.get(key, F(0))+coefficient


def product(program, left, right, cache=None, result=None):
    """Full McCormick hull; all coefficients rational before LP storage."""
    key = tuple(sorted((left, right)))
    if result is None and cache is not None and key in cache:
        return cache[key]
    lx, ux = map(F, program.bounds[left])
    ly, uy = map(F, program.bounds[right])
    values = [a*b for a in (lx, ux) for b in (ly, uy)]
    if result is None:
        result = program.variable(rounded_box(min(values), max(values)))
    else:
        require(type(result) is int and 0 <= result < len(program.bounds) and result not in (left, right), "invalid shared product variable")
        program.row({result: 1}, rounded_box(min(values), max(values)))
    for ax, ay, constant, lower in ((ly, lx, -lx*ly, True), (uy, ux, -ux*uy, True),
                                    (uy, lx, -lx*uy, False), (ly, ux, -ux*ly, False)):
        row = {result: F(1)}
        add_term(row, left, -ax)
        add_term(row, right, -ay)
        # A finite redundant opposite side avoids infinity in the rational
        # certificate. It follows directly from the variable boxes.
        possible = [F(0), F(0)]
        for k, coefficient in row.items():
            ends = [coefficient*F(v) for v in program.bounds[k]]
            possible[0] += min(ends)
            possible[1] += max(ends)
        program.row(row, rounded_box(constant if lower else possible[0], possible[1] if lower else constant))
    if cache is not None:
        cache[key] = result
    return result


def integrated_product(program, integral_x, integral_y, x_bounds, y_bounds, duration, result=None):
    """Hull of integral x(t)y(t), retaining arbitrary within-cell covariance.

    Integrate each pointwise McCormick inequality. In general this is NOT
    integral(x)*integral(y)/duration, even when both means are known exactly.
    """
    lx, ux = map(number, x_bounds)
    ly, uy = map(number, y_bounds)
    duration = number(duration)
    require(lx <= ux and ly <= uy and duration > 0, "invalid integrated-product domain")
    ends = [a*b*duration for a in (lx, ux) for b in (ly, uy)]
    if result is None:
        result = program.variable(rounded_box(min(ends), max(ends)))
    else:
        require(type(result) is int and 0 <= result < len(program.bounds) and result not in (integral_x, integral_y), "invalid shared integral product variable")
        program.row({result: 1}, rounded_box(min(ends), max(ends)))
    for ax, ay, constant, lower in ((ly, lx, -lx*ly*duration, True), (uy, ux, -ux*uy*duration, True),
                                    (uy, lx, -lx*uy*duration, False), (ly, ux, -ux*ly*duration, False)):
        row = {result: F(1)}
        add_term(row, integral_x, -ax)
        add_term(row, integral_y, -ay)
        possible = [F(0), F(0)]
        for k, coefficient in row.items():
            vals = [coefficient*F(v) for v in program.bounds[k]]
            possible[0] += min(vals)
            possible[1] += max(vals)
        program.row(row, rounded_box(constant if lower else possible[0], possible[1] if lower else constant))
    return result


class AttitudeVariables:
    """One context-pinned variable family per actual acquisition, per graph."""
    def __init__(self, program, angle, clone_terms=False):
        self.program, self.bound, self.clone_terms = program, radius(angle), clone_terms
        self.identities, self.variables, self.context = {}, {}, None

    def get(self, source, context, quaternion, term):
        require(source["role"] == 4 and source["earliest_end_us"] == source["latest_end_us"] and source["sequence"] > 0,
                "unsupported attitude acquisition identity/time")
        require(source["clock_domain"] == context["clock_domain"] and source["stream"] == context["streams"][2], "attitude context mismatch")
        fingerprint = (context["epoch"], context["profile_revision"], tuple(context["clock_domain"]),
                       tuple(tuple(row) for row in context["streams"]),
                       *(tuple(context[name]) for name in ("geometry_sha256", "temporal_sha256", "inertial_sha256")))
        require(self.context is None or self.context == fingerprint, "graph context changed; no variable reuse")
        self.context = fingerprint
        rotation(quaternion)
        key = (tuple(source["clock_domain"]), tuple(source["stream"]), context["epoch"], context["profile_revision"], source["sequence"])
        identity = (source["earliest_end_us"], vector(quaternion, 4))
        require(key not in self.identities or self.identities[key] == identity, "conflicting attitude datum/retimed acquisition")
        self.identities[key] = identity
        family = (key, term if self.clone_terms else "shared")
        if family not in self.variables:
            self.variables[family] = tuple(self.program.variable(rounded_box(-self.bound, self.bound)) for _ in range(3))
        return self.variables[family]
