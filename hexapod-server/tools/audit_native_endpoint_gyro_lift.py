#!/usr/bin/env python3
"""E32 independent changing-axis endpoint-gyro relation challenges only."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path

from support import native_endpoint_gyro_lift as e
from support import native_small_angle_lift as l


def trig(x, cosine=False):
    # Taylor/Lagrange bound, exact rationals, |x|<=1/4. This is independent
    # of the estimator and of the quaternion endpoint-lift derivation.
    l.require(abs(x) <= F(1, 4), "analytic trig domain")
    total = sum(((-1)**k*x**(2*k+int(not cosine))/math.factorial(2*k+int(not cosine)) for k in range(12)), F(0))
    degree = 24 if cosine else 25
    error = abs(x)**degree/math.factorial(degree)
    return total-error, total+error


def point(value):
    return [(x, x) for x in value]


def error_c(nominal, truth):
    # Normalization cancels from twice-vector/scalar, so this ratio uses
    # unnormalized input quaternion components without floating sqrt.
    delta = e.quaternion_product(e.conjugate(point(nominal)), truth)
    return [e.divide(e.scale(x, 2), delta[0]) for x in delta[1:]]


def run():
    beta = l.radius(F(1, 200))
    cases, flips = 0, 0
    maximum_ratio = F(0)
    q0 = (F(4, 5), F(1, 10), F(-1, 5), F(1, 4))
    q0unit = e.normalized(q0)
    for a in (F(3, 10), F(-3, 5), F(4, 5)):
        for b in (F(1, 5), F(-1, 2), F(9, 10)):
            for duration in (F(1, 200), F(1, 50), F(1, 25)):
                # R(t)=R0*Rx(a*t)*Ry(b*t), genuinely changing body gyro:
                # w=(a*cos(b*t), b, a*sin(b*t)).
                qx = [trig(a*duration/2, True), trig(a*duration/2), (F(0), F(0)), (F(0), F(0))]
                qy = [trig(b*duration/2, True), (F(0), F(0)), trig(b*duration/2), (F(0), F(0))]
                actual_end = e.quaternion_product(q0unit, e.quaternion_product(qx, qy))
                for c0, c1 in (((F(1, 1000), F(-1, 500), F(1, 1000)), (F(-1, 1000), F(1, 1000), F(1, 500))),
                               ((F(0),)*3, (F(0),)*3)):
                    inv0 = point((F(1), *(-v/2 for v in c0)))
                    inv1 = point((F(1), *(-v/2 for v in c1)))
                    nominal0 = tuple(float(sum(v, F(0))/2) for v in e.quaternion_product(q0unit, inv0))
                    nominal1 = tuple(float(sum(v, F(0))/2) for v in e.quaternion_product(actual_end, inv1))
                    errors = [error_c(nominal0, q0unit), error_c(nominal1, actual_end)]
                    l.require(all(l.norm_upper(error) < F(1, 200) for error in errors), "actual endpoint error outside original angle ball")
                    integral = [e.scale(trig(b*duration), a/b), (b*duration,)*2,
                                e.scale(e.add((F(1), F(1)), e.scale(trig(b*duration, True), -1)), a/b)]
                    rate = abs(a)+abs(b)
                    rows = e.relation(nominal0, nominal1, rate, duration, beta, 0)
                    for axis, row in enumerate(rows):
                        residual = e.add(integral[axis], (-row["constant"],)*2)
                        for coefficient, error in ((row["start"], errors[0]), (row["end"], errors[1])):
                            for c, v in zip(coefficient, error):
                                residual = e.add(residual, e.scale(v, -c))
                        l.require(-row["radius"] <= residual[0] <= residual[1] <= row["radius"], "changing-axis integrated gyro excluded")
                        maximum_ratio = max(maximum_ratio, max(abs(v) for v in residual)/row["radius"])
                    flipped = e.relation(tuple(-x for x in nominal0), nominal1, rate, duration, beta, 0)
                    l.require(flipped == rows, "quaternion sign changes endpoint-gyro constraints")
                    flips += 1
                    cases += 1
    # Four piecewise body-axis rotations form a commutator. Integral(body
    # gyro)=0 exactly, but endpoint orientation is NOT identity. Omitting the
    # noncommuting remainder would exclude this valid motion even though its
    # rate and endpoint errors stay within the declared domains.
    amplitude = F(1, 100)
    identity = point((F(1), F(0), F(0), F(0)))
    total = identity
    for c in ((amplitude, 0, 0), (0, amplitude, 0), (-amplitude, 0, 0), (0, -amplitude, 0)):
        total = e.quaternion_product(total, point((F(1), *(F(x)/2 for x in c))))
    l.require(all(lo == hi for lo, hi in total), "rational commutator construction lost exactness")
    end = tuple(lo for lo, hi in total)
    commutator_rows = e.relation((1, 0, 0, 0), end, 1, F(1, 25), beta, 0)
    peak = max(abs(row["constant"]) for row in commutator_rows)
    l.require(peak > beta*beta and all(abs(row["constant"]) <= row["radius"] for row in commutator_rows),
              "noncommuting loop either vacuous or discarded")
    rejected = 0
    for bad_start, bad_rate, bad_dt in (((0, 0, 0, 0), 1, .02), ((1, 0, 0, 0), -1, .02),
                                      ((1, 0, 0, 0), 20, .02), ((1, 0, 0, 0), 1, 0)):
        try:
            e.relation(bad_start, (1, 0, 0, 0), bad_rate, bad_dt, beta, 0)
        except ValueError:
            rejected += 1
    try:
        e.relation((1, 0, 0, 0), (0, 1, 0, 0), 1, F(1, 50), beta, 0)
    except ValueError:
        rejected += 1
    l.require(rejected == 5, "unsupported gyro relation domain/hemisphere accepted")
    paths = [Path(__file__), Path(e.__file__), Path(l.__file__), Path(l.m.__file__)]
    return {"kind": "E32_endpoint_gyro_lift_challenges_not_qualification", "schema_version": 1,
            "source_sha256": {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths},
            "independent_changing_axis_cases": cases, "quaternion_sign_invariance_cases": flips,
            "invalid_domain_cases_rejected": rejected, "maximum_residual_over_proved_radius": float(maximum_ratio),
            "zero_integral_noncommuting_loop_retained": True,
            "both_original_endpoint_errors_retained": True, "noncommuting_remainder_retained": True,
            "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    l.require(args.self_test, "select explicit challenge mode")
    print(json.dumps(run(), allow_nan=False))
