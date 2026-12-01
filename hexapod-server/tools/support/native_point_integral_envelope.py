"""Exact scalar necessary integral bounds from two points, not a span sensor.

Only the caller-declared |f|<=F, Lipschitz rate L, endpoint measurements and
endpoint errors are used. No constant-acceleration, jerk, independence or
Gaussian assumption is made. This is not a full three-axis trajectory proof.
"""
from fractions import Fraction as Q


def rational(x):
    if isinstance(x, bool):
        raise ValueError("boolean is not a physical parameter")
    try:
        return Q(x)
    except (ValueError, TypeError, OverflowError, ZeroDivisionError) as exc:
        raise ValueError("finite rational parameter required") from exc


def cuts(lines, duration):
    result = {Q(0), duration}
    for a, b in lines:
        for c, d in lines:
            if a != c:
                t = (d-b)/(a-c)
                if 0 < t < duration:
                    result.add(t)
    return sorted(result)


def area(lines, duration, choose):
    points = cuts(lines, duration)
    total = Q(0)
    for left, right in zip(points, points[1:]):
        mid = (left+right)/2
        a, b = choose(lines, key=lambda line: line[0]*mid+line[1])
        total += a*(right*right-left*left)/2+b*(right-left)
    return total


def enclose(start, end, duration_s, point_error, force_norm, force_rate):
    start, end, dt, error, norm, rate = map(rational,
        (start, end, duration_s, point_error, force_norm, force_rate))
    if dt <= 0 or error < 0 or norm <= 0 or rate < 0:
        raise ValueError("invalid duration/error/norm/rate")
    # At each time, intersect both original endpoint cones and the norm cap.
    upper = [(Q(0), norm), (rate, start+error), (-rate, end+error+rate*dt)]
    lower = [(Q(0), -norm), (-rate, start-error), (rate, end-error-rate*dt)]
    # The difference is piecewise affine, so its minima occur at breakpoints.
    for t in sorted(set(cuts(upper, dt)+cuts(lower, dt))):
        if max(a*t+b for a, b in lower) > min(a*t+b for a, b in upper):
            raise ValueError("incompatible endpoint observations or motion caps")
    return area(lower, dt, max), area(upper, dt, min)
