"""Interval Taylor jets for a source-only optical-flow quadrature proof.

No estimator or input rewriting. Coefficients are time derivatives / factorial.
The Gauss remainder is the two-node specialization of DLMF 3.5.19:
https://dlmf.nist.gov/3.5.E19 ; on a panel of width h, |E|<=h^5 sup|f''''|/4320.
"""
from fractions import Fraction as F
import math

import audit_native_motion_enclosure as m
import audit_native_position_enclosure as p


class J:
    def __init__(self, c):
        self.c = [x if isinstance(x, m.I) else m.I(x) for x in c]

    def promote(self, other):
        if isinstance(other, J):
            p.require(len(self.c) == len(other.c), "jet order mismatch")
            return other
        return J([other]+[0]*(len(self.c)-1))

    def __add__(self, other):
        return J([a+b for a, b in zip(self.c, self.promote(other).c)])

    __radd__ = __add__

    def __neg__(self):
        return J([-x for x in self.c])

    def __sub__(self, other):
        return self + -self.promote(other)

    def __rsub__(self, other):
        return self.promote(other) + -self

    def __mul__(self, other):
        other = self.promote(other)
        return J([sum((self.c[j]*other.c[k-j] for j in range(k+1)), m.I()) for k in range(len(self.c))])

    __rmul__ = __mul__

    def square(self):
        value = self*self
        value.c[0] = self.c[0].square()
        return value

    def __truediv__(self, other):
        other = self.promote(other)
        out = []
        for k in range(len(self.c)):
            out.append((self.c[k]-sum((out[j]*other.c[k-j] for j in range(k)), m.I()))/other.c[0])
        return J(out)

    def __rtruediv__(self, other):
        return self.promote(other)/self

    def sqrt(self):
        out = [m.root(self.c[0])]
        p.require(out[0].lo > 0, "jet square root not proved positive")
        for k in range(1, len(self.c)):
            out.append((self.c[k]-sum((out[j]*out[k-j] for j in range(1, k)), m.I()))/(2*out[0]))
        return J(out)

    def truncate(self, order):
        p.require(0 <= order < len(self.c), "invalid jet truncation")
        return J(self.c[:order+1])

    def derivative(self):
        return J([(k+1)*self.c[k+1] for k in range(len(self.c)-1)])


def rotate(r, v, transpose=False):
    zero = J([0]*len(v[0].c))
    return [sum(((r[j][i] if transpose else r[i][j])*v[j] for j in range(3)), zero) for i in range(3)]


def image_jets(position, orientation, geometry):
    p.require(len(position) == len(orientation) == 6, "flow proof requires derivatives through fifth order")
    raw = [J([orientation[k][a]/math.factorial(k) for k in range(6)]) for a in range(4)]
    norm = sum((x.square() for x in raw), J([0]*6)).sqrt()
    p.require(norm.c[0].lo > F(1, 2), "flow normalization not proved positive")
    normal = [q/norm for q in raw]
    q = [x.truncate(4) for x in normal]
    q1 = [x.derivative() for x in normal]
    w = [2*x for x in m.product(m.conjugate(q), q1)[1:]]
    r = m.matrix(q)
    velocity = [J([position[k+1][a]/math.factorial(k) for k in range(5)]) for a in range(3)]
    zero = J([0]*5)
    rc = [J([x, 0, 0, 0, 0]) for x in geometry["camera_origin_body_m"]]
    body_velocity = [x+y for x, y in zip(rotate(r, velocity, True), m.cross(w, rc))]
    height = J([position[k][2]/math.factorial(k) for k in range(5)])+rotate(r, rc)[2]
    beam = rotate(r, [zero, zero, J([-1, 0, 0, 0, 0])])
    p.require(-beam[2].c[0].hi > F(1, 10) and height.c[0].lo > 0, "flow depth not proved positive/downward")
    depth = height/(-beam[2])
    # Pinned body-from-camera (0,1,0,0): camera Y,Z reverse, X unchanged.
    return [body_velocity[0]/depth-w[1], -body_velocity[1]/depth-w[0]]


def derivative_bounds(position, orientation, geometry):
    rates = image_jets(position, orientation, geometry)
    return {"rate_abs": [x.c[0].abs_max() for x in rates],
            "first_derivative_abs": [x.c[1].abs_max() for x in rates],
            "fourth_derivative_abs": [24*x.c[4].abs_max() for x in rates]}


def gauss_error(fourth_derivative, exposure, panel_width):
    p.require(fourth_derivative >= 0 and exposure > 0 and panel_width > 0, "invalid quadrature remainder inputs")
    return fourth_derivative*exposure*panel_width**4/4320


def self_test():
    # f=t^4 on [-h/2,h/2] attains the two-node error constant exactly.
    h = F(1, 100)
    exact = h**5/80
    gauss = h**5/144
    p.require(exact-gauss == gauss_error(F(24), h, h), "Gauss fourth-derivative constant")
    p.require(gauss_error(F(24), h, h/2)*16 == gauss_error(F(24), h, h), "composite fourth-order scaling")
    pos = [[m.I(0), m.I(0), m.I(F(14, 100))]]+[[m.I(0)]*3 for _ in range(5)]
    ori = [[m.I(1), m.I(0), m.I(0), m.I(0)]]+[[m.I(0)]*4 for _ in range(5)]
    geometry = {"camera_origin_body_m": [.035, .01, .04]}
    pos[1][0] = m.I(1)
    pos[1][2] = m.I(F(1, 10))
    rates = image_jets(pos, ori, geometry)
    height = F(14, 100)+p.fraction(.04)
    for k in range(5):
        expected = (-F(1, 10))**k/height**(k+1)
        p.require(rates[0].c[k].lo <= expected <= rates[0].c[k].hi, "changing-height flow jet")
    pos[1][2] = m.I(0)
    pos[2][0] = m.I(2)
    rates = image_jets(pos, ori, geometry)
    p.require(rates[0].c[1].lo <= 2/height <= rates[0].c[1].hi and rates[0].c[4].lo == rates[0].c[4].hi == 0,
              "linear accelerating flow jet")
