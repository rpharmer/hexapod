"""E34 exact-rational bounded propagation of existing finite linear rows.

This never tightens a declared sensor/motion error. It contracts VARIABLE
boxes by necessary consequences of rows already present in an outer graph.
An integral mean must NEVER be substituted for a whole-cell pointwise bound.
"""
from fractions import Fraction as F
import math


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def outward(value, upper=False):
    result = float(value)
    require(math.isfinite(result), "nonfinite propagated bound")
    if (upper and F(result) < value) or (not upper and F(result) > value):
        result = math.nextafter(result, math.inf if upper else -math.inf)
    return result


def interval(values):
    require(len(values) == 2, "propagation box dimensions")
    lo, hi = map(F, values)
    require(lo <= hi, "reversed propagation interval")
    return lo, hi


def propagate(bounds, rows, passes=8):
    require(type(passes) is int and 1 <= passes <= 32, "unbounded propagation work request")
    current = [(outward(lo), outward(hi, True)) for lo, hi in map(interval, bounds)]
    data = []
    for entries, values in rows:
        entries = {k: F(v) for k, v in entries.items() if v}
        require(all(type(k) is int and 0 <= k < len(current) for k in entries), "unknown propagation variable")
        data.append((entries, interval(values)))
    changes, executed = 0, 0
    for _ in range(passes):
        before = changes
        for entries, (lower, upper) in data:
            contribution = {k: tuple(sorted((v*F(current[k][0]), v*F(current[k][1])))) for k, v in entries.items()}
            minimum = sum((row[0] for row in contribution.values()), F(0))
            maximum = sum((row[1] for row in contribution.values()), F(0))
            require(minimum <= upper and maximum >= lower, "existing graph proved infeasible by exact propagation")
            for k, coefficient in entries.items():
                other_min = minimum-contribution[k][0]
                other_max = maximum-contribution[k][1]
                candidate = sorted(((lower-other_max)/coefficient, (upper-other_min)/coefficient))
                lo = max(current[k][0], outward(candidate[0]))
                hi = min(current[k][1], outward(candidate[1], True))
                require(lo <= hi, "empty propagated variable domain")
                if (lo, hi) != current[k]:
                    current[k] = (lo, hi)
                    changes += 1
        executed += 1
        if changes == before:
            break
    return current, {"passes": executed, "maximum_passes": passes, "bound_updates": changes,
                     "variables_narrowed": sum(a != b for a, b in zip(current, map(tuple, bounds))),
                     "rows_replaced": False, "sensor_or_motion_errors_changed": False}


def apply(program, passes=8):
    before = list(program.bounds)
    bounds, report = propagate(before, program.rows, passes)
    for k, (old, new) in enumerate(zip(before, bounds)):
        if old == new:
            continue
        require(program.h.changeColBounds(k, *new) == program.hs.HighsStatus.kOk, "optimizer rejected certified variable bounds")
        program.bounds[k] = new
    return report


def point_velocity_bounds(left, right, acceleration, duration):
    """Whole-cell enclosure from nodal values AND an unchanged derivative box."""
    left, right, acceleration = map(interval, (left, right, acceleration))
    dt = F(duration)
    require(dt > 0, "invalid pointwise propagation duration")
    products = [a*t for a in acceleration for t in (F(0), dt)]
    lo, hi = max(left[0]+min(products), right[0]-max(products)), min(left[1]+max(products), right[1]-min(products))
    require(lo <= hi, "inconsistent pointwise velocity bounds")
    return outward(lo), outward(hi, True)
