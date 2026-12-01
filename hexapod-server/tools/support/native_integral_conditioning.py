"""Exact necessary weighted-integral enclosure given a measured integral.

For every constant lambda, integral k*f = lambda*integral f + integral
(k-lambda)*f. Whole-cell intervals enclose both continuous functions, not
samples. A chosen lambda gives a globally valid bound regardless of numerical
optimality. Breakpoints of this one-dimensional piecewise-linear dual suffice
to sharpen the independent interval enclosure without a numerical solver.
No cell integral is asserted to be measured; no covariance is omitted.
"""
from fractions import Fraction as F

from support import native_whole_window as w

l, I = w.l, w.I


def evaluate(cells, observed, multiplier):
    """Exact rational endpoints for one explicit dual multiplier."""
    lam = F(multiplier);lower = min(lam*observed.lo, lam*observed.hi)
    upper = max(lam*observed.lo, lam*observed.hi)
    for duration, coefficient, value in cells:
        h = F(duration)
        l.require(h > 0 and coefficient.lo <= coefficient.hi and value.lo <= value.hi,
                  "integral-conditioning cell domain")
        products = [(x-lam)*y for x in (coefficient.lo, coefficient.hi) for y in (value.lo, value.hi)]
        lower += h*min(products);upper += h*max(products)
    return lower, upper


def enclose(cells, observed):
    l.require(cells and observed.lo <= observed.hi, "integral-conditioning domain")
    low = sum((F(h)*v.lo for h, _, v in cells), F(0))
    high = sum((F(h)*v.hi for h, _, v in cells), F(0))
    l.require(max(low, observed.lo) <= min(high, observed.hi), "measured integral incompatible with cell ranges")
    candidates = sorted({F(0), *(v for _, k, _ in cells for v in (k.lo, k.hi))})
    intervals = [(evaluate(cells, observed, value), value) for value in candidates]
    lower, lower_multiplier = max(((box[0], lam) for box, lam in intervals), key=lambda x: (x[0], -x[1]))
    upper, upper_multiplier = min(((box[1], lam) for box, lam in intervals), key=lambda x: (x[0], x[1]))
    l.require(lower <= upper, "empty necessary integral enclosure")
    baseline = evaluate(cells, observed, 0)
    return I(lower, upper), {"lower_multiplier_exact": [str(lower_multiplier.numerator), str(lower_multiplier.denominator)],
        "upper_multiplier_exact": [str(upper_multiplier.numerator), str(upper_multiplier.denominator)],
        "lower_bound_exact": [str(lower.numerator), str(lower.denominator)],
        "upper_bound_exact": [str(upper.numerator), str(upper.denominator)],
        "zero_multiplier_independent_bound": [float(baseline[0]), float(baseline[1])],
        "breakpoint_candidates": len(candidates), "cells_are_not_extra_observations": True,
        "numeric_solver_used": False}


def verify(cells, observed, result, proof):
    """Replay ONLY the supplied multipliers; optimizer success is irrelevant."""
    a = F(*map(int, proof["lower_multiplier_exact"]));b = F(*map(int, proof["upper_multiplier_exact"]))
    low, high = evaluate(cells, observed, a)[0], evaluate(cells, observed, b)[1]
    l.require(low == F(*map(int, proof["lower_bound_exact"])) and
              high == F(*map(int, proof["upper_bound_exact"])) and
              result.lo <= low <= high <= result.hi, "integral-conditioning certificate mismatch")
    return True
