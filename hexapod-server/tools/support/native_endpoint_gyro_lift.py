"""E32 endpoint attitude-error / integrated body-gyro outer relation.

Quaternion kinematics gives qrel'=qrel*(0,w)/2. For ||w||<=W,
||integral w - 2*vec(qrel(T))|| <= W^2*T^2/4 + W^3*T^3/24.
It follows by integrating |1-qw(t)|<=W^2*t^2/8 and
||qv(t)||<=W*t/2. This retains changing, noncommuting axes.

Expand qrel=E(c0)^* * d_nominal * E(c1), where the endpoints have
independent original errors. The two first-order Cayley terms share those
same endpoint variables; the quaternion product remainder contributes <=b^2
after taking twice its vector part. No endpoint is an exact measurement.
"""
from fractions import Fraction as F

from support import native_small_angle_lift as l


def add(a, b):
    return a[0]+b[0], a[1]+b[1]


def scale(a, factor):
    return tuple(sorted((a[0]*factor, a[1]*factor)))


def multiply(a, b):
    values = [x*y for x in a for y in b]
    return min(values), max(values)


def divide(a, b):
    l.require(not b[0] <= 0 <= b[1], "quaternion interval denominator crosses zero")
    return multiply(a, tuple(sorted((1/b[0], 1/b[1]))))


def conjugate(q):
    return [q[0], *(scale(x, -1) for x in q[1:])]


def quaternion_product(a, b):
    w = add(add(multiply(a[0], b[0]), scale(multiply(a[1], b[1]), -1)),
            scale(add(multiply(a[2], b[2]), multiply(a[3], b[3])), -1))
    x = add(add(multiply(a[0], b[1]), multiply(a[1], b[0])),
            add(multiply(a[2], b[3]), scale(multiply(a[3], b[2]), -1)))
    y = add(add(multiply(a[0], b[2]), multiply(a[2], b[0])),
            add(multiply(a[3], b[1]), scale(multiply(a[1], b[3]), -1)))
    z = add(add(multiply(a[0], b[3]), multiply(a[3], b[0])),
            add(multiply(a[1], b[2]), scale(multiply(a[2], b[1]), -1)))
    return [w, x, y, z]


def normalized(quaternion):
    value = l.vector(quaternion, 4)
    norm2 = l.dot(value, value)
    l.require(F(1, 4) <= norm2 <= 4, "endpoint quaternion outside supported domain")
    lo, hi = l.m.sqrt_endpoint(norm2, False), l.m.sqrt_endpoint(norm2, True)
    return [divide((v, v), (lo, hi)) for v in value]


def relation(start, end, rate, duration, beta, mount_angle):
    rate, duration, beta, mount_angle = map(l.number, (rate, duration, beta, mount_angle))
    l.require(rate >= 0 and duration > 0 and rate*duration <= F(1, 4) and beta >= 0 and mount_angle >= 0,
              "unsupported gyro endpoint-lift domain")
    delta = quaternion_product(conjugate(normalized(start)), normalized(end))
    if delta[0][1] < 0:
        delta = [scale(x, -1) for x in delta]
    l.require(delta[0][0] > 0, "ambiguous quaternion hemisphere; no midpoint branch")
    base = [scale(value, 2) for value in delta[1:]]
    left, right = [], []
    for axis in range(3):
        pure = [(F(0), F(0))]+[(F(k == axis), F(k == axis)) for k in range(3)]
        left.append([scale(x, -1) for x in quaternion_product(pure, delta)[1:]])
        right.append(quaternion_product(delta, pure)[1:])
    common = beta*beta+rate*rate*duration*duration/4+rate**3*duration**3/24+mount_angle*rate*duration
    rows = []
    for axis in range(3):
        constant = sum(base[axis], F(0))/2
        start_coefficient, end_coefficient = [], []
        error = (base[axis][1]-base[axis][0])/2+common
        for coefficient, output in ((left, start_coefficient), (right, end_coefficient)):
            for j in range(3):
                lo, hi = coefficient[j][axis]
                output.append((lo+hi)/2)
                error += beta*(hi-lo)/2
        rows.append({"constant": constant, "start": start_coefficient, "end": end_coefficient, "radius": error})
    return rows
