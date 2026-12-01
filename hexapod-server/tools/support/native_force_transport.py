"""Shared two-endpoint force dynamics, offline necessary constraints only.

For true sensor rotation R and sensor force f on [a,b], write R as its
endpoint interpolant plus an interpolation defect.  With h=b-a:

 integral R f = (Ra+Rb)/2 integral f + covariance + defect.

The covariance in row i is bounded by ||row_i(Rb-Ra)|| B h/4.
The defect is bounded by (alpha+W^2) B h^3/12.  These bounds retain
arbitrary within-cell force/rotation covariance; no force integral is a
point observation.  Original named attitude and IMU velocity variables
are reused.  No new state, sensor, calibration assumption, or cone.
"""
from fractions import Fraction as F

from support import native_signed_rotation as signed

shared = signed.previous.component.shared
w, l, I = shared.w, shared.l, shared.I


def radii(duration, speed, acceleration, force_cap, row_changes, observation_error):
    h, W, A, B, error = map(F, (duration, speed, acceleration, force_cap, observation_error))
    l.require(h > 0 and min(W, A, B, error) >= 0 and len(row_changes) == 2 and
              all(0 <= F(x) <= W*h for x in row_changes), "two-endpoint force domain")
    defect = (A+W*W)*B*h**3/12
    return [F(x)*B*h/4+defect+error for x in row_changes], defect


def append(p, context, limits, records):
    before, variables = len(p.rows), len(p.bounds)
    geo = w.Geometry(context, limits); transport = signed.Transport(geo)
    seen, details = set(), []
    for hook in records["hooks"]:
        frame, state = hook.frame, hook.recorded_state
        nodes = {n["time_us"]: (k, n) for k, n in enumerate(frame["nodes"])}
        for observed in hook.force:
            a, b = observed["start_us"], observed["end_us"]
            l.require((a, b) not in seen and a in geo.q and b in geo.q,
                      "duplicate force interval or non-acquisition endpoint")
            seen.add((a, b)); h = F(b-a, 1000000)
            rotations = []
            indices = []
            for t in (a, b):
                k, node = nodes[t]; source = node["attitude_source"]
                l.require(source["earliest_end_us"] == source["latest_end_us"] == t,
                          "force endpoint retimed")
                q = geo.q[t]["values"][:4]
                ids = hook.registry.get(source, hook.context, q, "two_endpoint_force")
                l.require(len(p.bounds) == variables, "new/cloned force attitude variables")
                rotations.append(shared.mm(l.rotation(q), shared.affine_rotation(
                    [shared.Affine.variable(p, k) for k in ids])))
                indices.append(k)
            average = [[(x+y)/2 for x, y in zip(ra, rb)]
                       for ra, rb in zip(*rotations)]
            corrected = [F(x)-F(bias)*h for x, bias in zip(
                observed["sensor_axis_integral_mps"], context["model"]["accelerometer_bias_sensor"])]
            predicted = shared.mv(average, corrected)
            delta = transport.difference(a, b)
            changes = [min(F(limits["angular_speed"])*h, w.norm(row)) for row in delta[:2]]
            error = F(1, 10000000)+F(context["model"]["bias_norm_error_mps2"])*h
            bounds, defect = radii(h, limits["angular_speed"], limits["angular_acceleration"],
                                  limits["force_norm"], changes, error)
            row_ids = []
            for axis in range(2):
                row = shared.history.temporal.expression(state, "IMU", indices[1], axis)
                for var, coefficient in shared.history.temporal.expression(state, "IMU", indices[0], axis).items():
                    l.add_term(row, var, -coefficient)
                constant, remainder = shared.add_affine(p, row, predicted[axis], -1)
                rhs = -I(constant)-remainder+w.symmetric(bounds[axis])
                row_ids.append(len(p.rows));p.row(row, (float(rhs.lo), float(rhs.hi)))
            details.append({"start_us": a, "end_us": b, "rows": row_ids,
                "rotation_row_change_norm_upper": [w.m.p.up(v) for v in changes],
                "covariance_interpolation_and_observation_radius_mps": [w.m.p.up(v) for v in bounds],
                "interpolation_radius_mps": w.m.p.up(defect),
                "old_one_endpoint_radius_mps": float(error + hook.registry.bound**2*w.norm(corrected)/2 +
                    F(limits["force_norm"])*F(limits["angular_speed"])*h*h/2)})
    expected = {(a, a+5000) for a in range(context["flow_start_us"], context["end_us"], 5000)}
    l.require(seen == expected and len(p.bounds) == variables, "missing/extra force interval or new variable")
    return {"added_rows": len(p.rows)-before, "cells": details,
        "same_named_attitude_and_IMU_variables": True, "within_cell_covariance_retained": True,
        "point_force_promoted_to_integral": False, "new_graph_variables": 0,
        "new_observations": 0, "unchanged_query_tail": True, "control_admission": False}


def proposal_violations(p, first_row, values):
    """Exact arithmetic on supplied numeric point, NOT trajectory exclusion."""
    l.require(len(values) == len(p.bounds), "proposal/model dimensions")
    out = []
    for index in range(first_row, len(p.rows)):
        row, (low, high) = p.rows[index]
        value = sum((F(c)*F(values[k]) for k, c in row.items()), F(0))
        excess = max(F(low)-value, value-F(high), F(0))
        if excess:out.append({"row": index, "outside_by": float(excess)})
    return sorted(out, key=lambda row: (-row["outside_by"], row["row"]))
