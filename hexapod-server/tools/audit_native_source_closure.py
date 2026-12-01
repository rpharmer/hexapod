#!/usr/bin/env python3
"""E12c offline continuous reference + numerical producer residual enclosure.

The reference is exact rational Hermite construction at integer-microsecond
knots, using the existing binary64 endpoint DATUMS, then exact quaternion
normalization. It is not recovered physical truth. A range/error pair follows
the actual no-contraction binary64 operation order. All-u residuals include
coefficient formation, evaluation, normalization, fixed sensor transforms and
integer-time conversion/clamping. Existing measurement budgets are not widened.
Integrated optical-flow quadrature is a separate, explicitly OPEN obligation.
"""
import argparse
import bisect
from fractions import Fraction as F
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import time

import audit_native_position_enclosure as p
import audit_native_motion_enclosure as m
from support import native_source_quadrature as quadrature

_SOURCE_PATHS = [Path(__file__), Path(m.__file__), Path(p.__file__), Path(quadrature.__file__),
                 p.HERE/"generate_native_gait_packets.cpp", p.HERE/"support/native_gait_forward.hpp"]
_SOURCE_HASHES = {str(path): p.digest(path.read_bytes()) for path in _SOURCE_PATHS}


def verify_sources_unchanged():
    p.require(all(p.digest(Path(path).read_bytes()) == expected for path, expected in _SOURCE_HASHES.items()),
              "audit source changed during execution; rerun from a stable tree")


class A:
    """Enclosed exact-reference range and absolute binary64 evaluation error.

    The reference range is NOT subtracted from an unrelated runtime interval:
    input dependencies are retained in a separate forward error recurrence.
    Error radii are rounded outward at each operation to avoid unbounded
    rational denominator growth. No small coefficient/error is discarded.
    """
    def __init__(self, value=0, error=0):
        self.v = value if isinstance(value, m.I) else m.I(value)
        error = error if isinstance(error, F) else p.fraction(error)
        p.require(error >= 0, "negative error radius")
        self.e = p.fraction(p.up(error))

    def __add__(self, other):
        other = as_a(other)
        v = self.v+other.v
        inherited = self.e+other.e
        return A(v, inherited+p.round_error(v.abs_max()+inherited))

    __radd__ = __add__

    def __neg__(self):
        return A(-self.v, self.e)  # IEEE sign change is exact

    def __sub__(self, other):
        return self + -as_a(other)

    def __rsub__(self, other):
        return as_a(other) + -self

    def __mul__(self, other):
        other = as_a(other)
        v = self.v*other.v
        inherited = self.v.abs_max()*other.e+other.v.abs_max()*self.e+self.e*other.e
        return A(v, inherited+p.round_error(v.abs_max()+inherited))

    __rmul__ = __mul__

    def square(self):
        v = self.v.square()
        inherited = 2*self.v.abs_max()*self.e+self.e*self.e
        return A(v, inherited+p.round_error(v.abs_max()+inherited))

    def __truediv__(self, other):
        other = as_a(other)
        p.require(other.v.lo > 0 or other.v.hi < 0, "reference division through zero")
        minimum = min(abs(other.v.lo), abs(other.v.hi))
        p.require(minimum > other.e, "rounded denominator not proved nonzero")
        inherited = self.e/(minimum-other.e)+self.v.abs_max()*other.e/(minimum*(minimum-other.e))
        actual_mag = (self.v.abs_max()+self.e)/(minimum-other.e)
        return A(self.v/other.v, inherited+p.round_error(actual_mag))

    def __rtruediv__(self, other):
        return as_a(other)/self

    def sqrt(self):
        p.require(self.v.lo >= self.e, "rounded square root domain not proved")
        v = m.root(self.v)
        actual = m.root(m.I(self.v.lo-self.e, self.v.hi+self.e))
        denom = v.lo+actual.lo
        p.require(denom > 0 or self.e == 0, "singular square-root sensitivity")
        inherited = self.e/denom if denom else F(0)
        return A(v, inherited+p.round_error(actual.hi))


def as_a(x):
    if isinstance(x, A):
        return x
    if isinstance(x, F):
        return A(m.I(x), abs(p.fraction(p.rn(x))-x))
    return A(x)


def add(a, b):
    return [x+y for x, y in zip(a, b)]


def scale(a, k):
    return [x*k for x in a]


def dot(a, b):
    value = A(0)
    for x, y in zip(a, b):
        value = value+x*y
    return value


def rotate(r, v, transpose=False):
    return [sum(((r[j][i] if transpose else r[i][j])*v[j] for j in range(3)), A(0)) for i in range(3)]


def evaluate(c, u, dt):
    out = [[], [], []]
    for k in range(len(c[0])):
        out[0].append(c[0][k]+u*(c[1][k]+u*(c[2][k]+u*(c[3][k]+u*(c[4][k]+u*c[5][k])))))
        out[1].append((c[1][k]+u*(2*c[2][k]+u*(3*c[3][k]+u*(4*c[4][k]+u*5*c[5][k]))))/dt)
        out[2].append((2*c[2][k]+u*(6*c[3][k]+u*(12*c[4][k]+u*20*c[5][k])))/(dt*dt))
    return out


def numeric_state(pc, qc, u, dt, geometry):
    """Same scalar expression/loop ordering as forward.hpp at/force/range."""
    pos, vel, acc = evaluate(pc, u, dt)
    q, qd, qdd = evaluate(qc, u, dt)
    n = dot(q, q).sqrt()
    p.require(n.v.lo-n.e > F(1, 2), "runtime normalization guard not proved")
    nd = dot(q, qd)/n
    ndd = (dot(qd, qd)+dot(q, qdd)-nd*nd)/n
    d = add(scale(qd, 1/n), scale(q, -nd/(n*n)))
    dd = add(add(scale(qdd, 1/n), scale(qd, -2*nd/(n*n))), scale(q, 2*nd*nd/(n*n*n)-ndd/(n*n)))
    normal = scale(q, 1/n)
    w = scale(m.product(m.conjugate(normal), d), 2)[1:]
    alpha = scale(add(m.product(m.conjugate(d), d), m.product(m.conjugate(normal), dd)), 2)[1:]
    r = m.matrix(normal)
    ri = [A(x) for x in geometry["imu_origin_body_m"]]
    rs = [A(x) for x in geometry["sonar_origin_body_m"]]
    body_from_imu = [A(x) for x in geometry["body_from_imu_wxyz"]]
    body_from_sonar = [A(x) for x in geometry["body_from_sonar_wxyz"]]
    gravity_acc = list(acc)
    gravity_acc[2] = gravity_acc[2]+geometry["gravity_mps2"]
    body_force = add(rotate(r, gravity_acc, True), add(m.cross(alpha, ri), m.cross(w, m.cross(w, ri))))
    force = rotate(m.matrix(body_from_imu), body_force, True)
    gyro = rotate(m.matrix(body_from_imu), w, True)
    measured_q = m.product(normal, body_from_imu)
    offset = rotate(r, rs)
    beam = rotate(r, rotate(m.matrix(body_from_sonar), [A(0), A(0), A(-1)]))
    p.require(-beam[2].v.hi-beam[2].e > F(1, 10), "runtime ray guard not proved")
    sonar = (pos[2]+offset[2])/(-beam[2])+geometry["range_bias_m"]
    rc = [A(x) for x in geometry["camera_origin_body_m"]]
    camera = m.matrix([A(x) for x in geometry["body_from_camera_wxyz"]])
    camera_body_velocity = add(rotate(r, vel, True), m.cross(w, rc))
    camera_origin = rotate(r, rc)
    camera_beam = rotate(r, rotate(camera, [A(0), A(0), A(1)]))
    depth = (pos[2]+camera_origin[2])/(-camera_beam[2])
    p.require(depth.v.lo-depth.e > 0, "runtime camera depth not proved positive")
    cv, cw = rotate(camera, camera_body_velocity, True), rotate(camera, w, True)
    image = [cv[0]/depth+cw[1], cv[1]/depth-cw[0]]
    return {"position": pos, "velocity": vel, "acceleration": acc,
            "quaternion": measured_q, "omega": w, "alpha": alpha, "force": force,
            "gyro": gyro, "range": [sonar], "image_rate": image}


def exact_power(endpoints, dt):
    return [list(x) for x in zip(*(p.ideal_coefficients(*(p.fraction(v[a]) for v in endpoints), dt)
                                  for a in range(len(endpoints[0]))))]


def endpoint_value(power, dt, order, right):
    return [sum((power[k][a]*F(math.factorial(k), math.factorial(k-order))/dt**order
                 for k in range(order, 6) if right or k == order), F(0)) for a in range(len(power[0]))]


def reference_segment(a, b):
    dt = F(b["time_us"]-a["time_us"], 1000000)
    pos_endpoints = [a["position"], a["velocity"], a["acceleration"], b["position"], b["velocity"], b["acceleration"]]
    q_endpoints = [*m.endpoint_derivatives(a), *m.endpoint_derivatives(b)]
    pc, qc = exact_power(pos_endpoints, dt), exact_power(q_endpoints, dt)
    # Exact identities at BOTH sides of EVERY segment, not sampled near a knot.
    for power, endpoints in ((pc, pos_endpoints), (qc, q_endpoints)):
        for side in (0, 1):
            for order in range(3):
                p.require(endpoint_value(power, dt, order, side) == list(map(p.fraction, endpoints[side*3+order])),
                          "exact Hermite endpoint identity failed")
    return pc, qc, dt


def coefficient_pairs(reference, actual):
    return [[A(m.I(v), abs(p.fraction(actual[k][a])-v)) for a, v in enumerate(row)] for k, row in enumerate(reference)]


def time_mapping_error(a, b, dt_actual, maximum_query_us, query_error=None):
    """All INTEGER-us packet/reference queries within the source domain.

    Source at() selects using rounded knot seconds. Allow selection on either
    side of the exact knot and account for clamping instead of assuming the
    same segment. This bound does not cover flow quadrature node construction.
    """
    ta, tb = F(a["time_us"], 1000000), F(b["time_us"], 1000000)
    ba, bb = p.fraction(a["start_seconds_binary64"]), p.fraction(b["start_seconds_binary64"])
    p.require(bb > ba, "rounded knot seconds not strictly increasing")
    scale_error = abs(p.fraction(1e-6)-F(1, 1000000))
    # Use the entire declared query domain, not a presumed +/-1 us local
    # window: large epochs can round across more than one microsecond.
    p.require(type(maximum_query_us) is int and 0 < maximum_query_us <= 2**53, "unsupported query epoch")
    magnitude_us = F(maximum_query_us)
    if query_error is None:
        query_error = magnitude_us*scale_error+p.round_error(magnitude_us*p.fraction(1e-6))
    subtraction_error = p.round_error(bb-ba)
    ratio = (bb-ba+subtraction_error)/p.fraction(dt_actual)
    division_error = p.round_error(ratio)
    discrepancy = (query_error+abs(ba-ta)+subtraction_error+p.fraction(dt_actual)*division_error
                   +abs((tb-ta)-p.fraction(dt_actual))*(ratio+division_error))
    # Projection onto the exact segment cannot add more than the maximum
    # outside-domain distance; include both rounded boundaries and query error.
    return discrepancy+query_error+max(abs(ba-ta), abs(bb-tb))


def norm_radii(values):
    return m.sqrt_endpoint(sum((x.e*x.e for x in values), F(0)), True)


def flow_roundoff(verified, knots, geometry, bounds, image_error, flow_limits):
    source_dt_us = knots[1]["time_us"]-knots[0]["time_us"]
    p.require(source_dt_us > 0 and 20000 % source_dt_us == 0, "flow proof requires knot-aligned complete source segments")
    p.require(geometry["raw_to_angular_integral"] == .001, "flow scalar calibration mismatch")
    panel_width = F(source_dt_us, 1000000*16)
    node_map, width_error = F(0), F(0)
    for s, _, _, dt_actual in verified:
        a, b = knots[s["index"]-1:s["index"]+1]
        ta, tb = F(a["time_us"], 1000000), F(b["time_us"], 1000000)
        ba, bb = p.fraction(a["start_seconds_binary64"]), p.fraction(b["start_seconds_binary64"])
        l, r = A(m.I(ta), abs(ba-ta)), A(m.I(tb), abs(bb-tb))
        width = (r-l)/16
        width_error = max(width_error, width.e)
        middle = l+A(m.I(F(1, 2), F(31, 2)))*width
        delta = width/A(12).sqrt()
        for node in (middle-delta, middle+delta):
            p.require(node.v.lo-node.e > ba and node.v.hi+node.e < bb, "rounded quadrature node may cross source knot")
            node_map = max(node_map, time_mapping_error(a, b, dt_actual, knots[-1]["time_us"], node.e))
    count = (20000//source_dt_us)*16*2
    analytic, numeric, total = [], [], []
    for axis in range(2):
        remainder = quadrature.gauss_error(bounds["fourth_derivative_abs"][axis], F(1, 50), panel_width)
        rate_error = image_error+bounds["first_derivative_abs"][axis]*node_map
        rate = A(m.I(-bounds["rate_abs"][axis], bounds["rate_abs"][axis]), rate_error)
        width = A(m.I(panel_width), width_error)
        acc = A(0)
        for _ in range(count):
            acc = acc+rate*width*.5
        # Source stores RN(integral/.001); nominal decoding multiplies .001.
        decoded = (acc/.001)*.001
        analytic.append(remainder)
        numeric.append(decoded.e)
        total.append(remainder+decoded.e)
    return {"source_segments_per_exposure": 20000//source_dt_us, "panels_per_segment": 16,
        "nodes_per_exposure": count, "all_nodes_proved_in_source_segment": True,
        "max_node_time_mapping_error_s": p.up(node_map),
        "image_derivative_bounds": {k: list(map(p.up, v)) for k, v in bounds.items()},
        "analytic_Gauss_remainder_rad": list(map(p.up, analytic)),
        "node_time_roundoff_accumulation_and_raw_conversion_rad": list(map(p.up, numeric)),
        "total_error_bound_rad": list(map(p.up, total)),
        "unchanged_flow_integral_budget_rad": list(map(p.up, flow_limits)),
        "budget_checks": [x <= y for x, y in zip(total, flow_limits)],
        "remaining_budget_after_numerics_rad": [m.down(y-x) for x, y in zip(total, flow_limits)],
        "rule": "two_node_Gauss_h5_f4_over_4320_split_at_every_source_knot",
        "source": "https://dlmf.nist.gov/3.5.E19", "nominal_raw_scalar_decode_only": True,
        "physical_flow_calibration": False}


def audit(data, source, depth, policy, certify_flow=False):
    p.require(type(depth) is int and 0 <= depth <= 4, "closure depth must be 0..4")
    started = time.monotonic()
    h, knots, verified, footer = m.load_verified_motion(data, source)
    geometry = h["geometry"]
    p.require(p.vector(geometry, "camera_origin_body_m") == [.035, .01, .04] and
              p.vector(geometry, "body_from_camera_wxyz", 4) == [0, 1, 0, 0] and geometry["range_bias_m"] == .005,
              "source camera/range calibration mismatch")
    gates = json.loads(policy)
    p.require(gates["purpose"] == "development_not_qualification" and gates["physical_calibration"] is False,
              "wrong development contract")
    rates, residuals, worst = {}, {}, {}
    min_norm, max_time_error = F(2), F(0)
    height_lo, height_hi = None, None
    image_bounds = {key: [F(0), F(0)] for key in ("rate_abs", "first_derivative_abs", "fourth_derivative_abs")}
    for s, actual_q, actual_p, dt_actual in verified:
        index = s["index"]
        a, b = knots[index-1:index+1]
        pc, qc, dt = reference_segment(a, b)
        max_time_error = max(max_time_error, time_mapping_error(a, b, dt_actual, knots[-1]["time_us"]))
        cp, cq = coefficient_pairs(pc, actual_p), coefficient_pairs(qc, actual_q)
        td = A(m.I(dt), abs(p.fraction(dt_actual)-dt))
        derivative_order = 5 if certify_flow else 3
        for panel, (pos, ori) in enumerate(zip(m.panel_ranges(pc, dt, depth, derivative_order), m.panel_ranges(qc, dt, depth, derivative_order))):
            result = m.analytic_panel(pos, ori, geometry)
            min_norm = min(min_norm, result.pop("minimum_raw_quaternion_norm"))
            result["linear_acceleration_norm_mps2"] = m.norm_bound(pos[2])
            result["linear_jerk_norm_mps3"] = m.norm_bound(pos[3])
            result["linear_velocity_norm_mps"] = m.norm_bound(pos[1])
            result["planar_component_acceleration_mps2"] = max(x.abs_max() for x in pos[2][:2])
            height_lo = pos[0][2].lo if height_lo is None else min(height_lo, pos[0][2].lo)
            height_hi = pos[0][2].hi if height_hi is None else max(height_hi, pos[0][2].hi)
            for key, value in result.items():
                if value > rates.get(key, F(-1)):
                    rates[key] = value
                    worst[key] = {"segment": index, "panel": panel}
            if certify_flow:
                image = quadrature.derivative_bounds(pos, ori, geometry)
                for key in image_bounds:
                    image_bounds[key] = [max(x, y) for x, y in zip(image_bounds[key], image[key])]
            u = A(m.I(F(panel, 2**depth), F(panel+1, 2**depth)))
            numeric = numeric_state(cp, cq, u, td, geometry)
            for key, value in numeric.items():
                residuals[key] = max(residuals.get(key, F(0)), norm_radii(value))
    # The exact endpoint identities + shared datums + positive norm prove C2
    # across every exact knot. Thus these per-segment rates are global bounds
    # for continuous force/gyro/range, including a query crossing a boundary.
    totals = dict(residuals)
    totals["force"] += rates["force_rate_mps3"]*max_time_error
    totals["gyro"] += rates["gyro_rate_radps2"]*max_time_error
    totals["range"] += rates["range_rate_mps"]*max_time_error
    totals["position"] += rates["linear_velocity_norm_mps"]*max_time_error
    totals["velocity"] += rates["linear_acceleration_norm_mps2"]*max_time_error
    totals["acceleration"] += rates["linear_jerk_norm_mps3"]*max_time_error
    totals["omega"] += rates["gyro_rate_radps2"]*max_time_error
    totals["alpha"] += rates["angular_jerk_radps3"]*max_time_error
    totals["quaternion"] += rates["attitude_rate_radps"]*max_time_error/2
    q_error = residuals["quaternion"]
    p.require(q_error < F(1, 4), "quaternion numerical residual too large")
    totals["attitude_angle_rad"] = 8*q_error/(1-q_error)+rates["attitude_rate_radps"]*max_time_error
    limits = {"force": p.fraction(gates["force_base_error_mps2"]), "gyro": p.fraction(gates["gyro_base_error_radps"]),
              "range": p.fraction(gates["range_base_error_m"]), "attitude_angle_rad": p.fraction(gates["attitude_base_error_rad"])}
    checks = {key: totals[key] <= limit for key, limit in limits.items()}
    flow = flow_roundoff(verified, knots, geometry, image_bounds, residuals["image_rate"],
                        list(map(p.fraction, gates["flow_integral_error_rad"]))) if certify_flow else None
    initial_checks = {"height": p.fraction(gates["initial_height_m"][0]) <= p.fraction(knots[0]["position"][2]) <= p.fraction(gates["initial_height_m"][1]),
        "vertical_speed": p.fraction(gates["initial_vertical_speed_mps"][0]) <= p.fraction(knots[0]["velocity"][2]) <= p.fraction(gates["initial_vertical_speed_mps"][1])}
    verify_sources_unchanged()
    return {"kind": "E12c_continuous_source_and_numeric_residual_not_qualification", "schema_version": 1,
        "source_trace_sha256": h["source_trace_sha256"], "export_payload_sha256": footer["payload_sha256"],
        "forward_source_sha256": h["forward_source_sha256"], "generator_source_sha256": h["generator_source_sha256"],
        "auditor_source_sha256": p.digest(Path(__file__).read_bytes()),
        "motion_auditor_source_sha256": p.digest(Path(m.__file__).read_bytes()),
        "position_auditor_source_sha256": p.digest(Path(p.__file__).read_bytes()),
        "quadrature_source_sha256": p.digest(Path(quadrature.__file__).read_bytes()),
        "unchanged_policy_sha256": p.digest(policy), "subdivision_depth": depth,
        "segment_count": len(verified), "exact_endpoint_identities_checked": len(verified)*2*3*2,
        "reference": "exact_rational_Hermite_integer_us_knots_shared_binary64_endpoint_datums_normalized_quaternion",
        "reference_is_unrecorded_physical_truth": False, "reference_raw_position_and_quaternion_C2_verified": True,
        "normalized_reference_C2_verified": True, "minimum_raw_quaternion_norm": m.down(min_norm),
        "continuous_reference_bounds": {k: p.up(v) for k, v in rates.items()},
        "reference_height_enclosure_m": [m.down(height_lo), p.up(height_hi)], "worst_panels": worst,
        "max_integer_query_time_mapping_error_s": p.up(max_time_error),
        "numerical_residual_norm_bounds": {k: p.up(v) for k, v in residuals.items()},
        "numerical_plus_time_residual_norm_bounds": {k: p.up(v) for k, v in totals.items()},
        "unchanged_sensor_budget_checks": checks,
        "remaining_sensor_budget_after_numerics": {k: m.down(limits[k]-totals[k]) for k in limits},
        "zero_injected_noise_point_source_only": True, "all_instantaneous_sensor_numeric_budgets_pass": all(checks.values()),
        "initial_contract_checks": initial_checks, "flow_quadrature": flow,
        "flow_quadrature_error_certified": flow is not None,
        "full_packet_motion_contract_certified": flow is not None and all(checks.values()) and all(initial_checks.values()) and all(flow["budget_checks"]),
        "observer_invoked": False, "original_limits_changed": False, "runtime_selection_changed": False,
        "control_admission": False, "physical_operations": False, "audit_elapsed_s": time.monotonic()-started}


def reference_point(pc, qc, dt, u, geometry):
    def at(power):
        return [[m.I(sum((power[k][a]*F(math.factorial(k), math.factorial(k-order))*u**(k-order)/dt**order
                          for k in range(order, 6)), F(0))) for a in range(len(power[0]))] for order in range(4)]
    pos, ori = at(pc), at(qc)
    (q, d, dd, _), _ = m.normalized_derivatives(ori)
    w = [2*x for x in m.product(m.conjugate(q), d)[1:]]
    alpha = [2*(x+y) for x, y in zip(m.product(m.conjugate(d), d)[1:], m.product(m.conjugate(q), dd)[1:])]
    r = m.matrix(q)
    accel = list(pos[2])
    accel[2] = accel[2]+geometry["gravity_mps2"]
    ri, rs = [m.I(x) for x in geometry["imu_origin_body_m"]], [m.I(x) for x in geometry["sonar_origin_body_m"]]
    force = add(m.rotate(r, accel, True), add(m.cross(alpha, ri), m.cross(w, m.cross(w, ri))))
    offset, beam = m.rotate(r, rs), m.rotate(r, [m.I(0), m.I(0), m.I(-1)])
    sonar = (pos[0][2]+offset[2])/(-beam[2])+geometry["range_bias_m"]
    return {"position": pos[0], "velocity": pos[1], "acceleration": pos[2],
            "quaternion": q, "omega": w, "alpha": alpha, "force": force, "gyro": w, "range": [sonar]}


def score_numeric_witnesses(report, data, source, truth, packets):
    """Post-proof output check only. Witnesses NEVER enter ranges or radii."""
    h, knots, verified, _ = m.load_verified_motion(data, source)
    trows, prows = [[json.loads(line) for line in raw.splitlines()] for raw in (truth, packets)]
    p.require(trows[0]["source_trace_sha256"] == h["source_trace_sha256"] == prows[0]["source_trace_sha256"], "witness source mismatch")
    p.require(trows[0]["kind"] == "E1_reference_truth_never_an_observer_input" and
              prows[0]["kind"] == "E1_synthetic_native_packets_not_qualification", "wrong witness scope")
    p.require(trows[0]["raw_and_attitude_period_us"] == prows[0]["raw_and_attitude_period_us"] == 5000, "witness cadence mismatch")
    references = [reference_segment(knots[i-1], knots[i]) for i in range(1, len(knots))]
    times = [k["time_us"] for k in knots]
    packets_by_time = {}
    for row in prows[1:]:
        key = (row["acquired_us"], row["role"])
        p.require(key not in packets_by_time, "duplicate witness packet")
        packets_by_time[key] = row
    maxima, misses, checked = {}, [], 0
    def check(role, actual, expected, time_us):
        nonlocal checked
        p.require(len(actual) == len(expected), "witness vector dimension")
        distances = [max(abs(p.fraction(x)-e.lo), abs(p.fraction(x)-e.hi)) for x, e in zip(actual, expected)]
        distance = m.sqrt_endpoint(sum((x*x for x in distances), F(0)), True)
        maxima[role] = max(maxima.get(role, F(0)), distance)
        if distance > p.fraction(report["numerical_plus_time_residual_norm_bounds"][role]):
            misses.append({"time_us": time_us, "role": role, "distance_upper": p.up(distance)})
        checked += 1
    expected_times = list(range(times[0], times[-1]+1, 5000))
    p.require([r["time_us"] for r in trows[1:]] == expected_times, "truncated/reordered truth witnesses")
    for row in trows[1:]:
        time_us = row["time_us"]
        index = min(len(references)-1, max(0, bisect.bisect_right(times, time_us)-1))
        pc, qc, dt = references[index]
        u = F(time_us-times[index], times[index+1]-times[index])
        point = reference_point(pc, qc, dt, u, h["geometry"])
        fields = {"position": "position_world_m", "velocity": "velocity_world_mps", "acceleration": "acceleration_world_mps2",
                  "quaternion": "quaternion_world_from_body_wxyz", "omega": "omega_body_radps", "alpha": "alpha_body_radps2"}
        for role, field in fields.items():
            check(role, row[field], point[role], time_us)
        raw = packets_by_time[(time_us, "imu_raw")]["values"]
        check("force", raw[:3], point["force"], time_us)
        check("gyro", raw[3:], point["gyro"], time_us)
        attitude = packets_by_time[(time_us, "imu_quaternion")]["values"][:4]
        check("quaternion", attitude, point["quaternion"], time_us)
        if (time_us, "sonar") in packets_by_time:
            check("range", packets_by_time[(time_us, "sonar")]["values"][:1], point["range"], time_us)
        if row["analysis_reference_available"]:
            later = row["analysis_time_us"]
            j = min(len(references)-1, max(0, bisect.bisect_right(times, later)-1))
            pc, qc, dt = references[j]
            future = reference_point(pc, qc, dt, F(later-times[j], times[j+1]-times[j]), h["geometry"])
            check("position", row["analysis_position_world_m"], future["position"], later)
            check("velocity", row["analysis_velocity_world_mps"], future["velocity"], later)
    return {"truth_sha256": p.digest(truth), "packets_sha256": p.digest(packets), "checks": checked,
            "row_count": len(trows)-1, "misses": misses, "all_numeric_witnesses_pass": not misses,
            "max_distance_upper_bounds": {k: p.up(v) for k, v in maxima.items()},
            "witnesses_used_to_form_enclosures": False, "flow_integral_scored": False}


def self_test(generator, policy):
    quadrature.self_test()
    # Exact operations, cancellation, denominator failures, sqrt and random
    # scalar paths: each true binary64 error must fit the propagated radius.
    rng = random.Random(1203)
    for _ in range(80):
        x, y = rng.uniform(-10, 10), rng.uniform(.1, 10)
        a, b = A(x), A(y)
        for value, runtime, exact in ((a+b, p.plus(x, y), p.fraction(x)+p.fraction(y)),
                (a*b, p.times(x, y), p.fraction(x)*p.fraction(y)),
                (a/b, p.divide(x, y), p.fraction(x)/p.fraction(y))):
            p.require(value.v.lo <= exact <= value.v.hi and abs(p.fraction(runtime)-exact) <= value.e, "scalar roundoff recurrence")
    p.require((A(1e12)-A(1e12)).v.lo == 0, "cancellation reference")
    try:
        A(1)/A(m.I(1), F(1))
    except ValueError:
        pass
    else:
        raise ValueError("uncertain zero denominator accepted")
    for x in (F(1, 3), F(2), F(4)):
        value = A(m.I(x), abs(p.fraction(p.rn(x))-x)).sqrt()
        p.require(value.v.lo**2 <= x <= value.v.hi**2, "sqrt reference enclosure")
    with tempfile.TemporaryDirectory(prefix="native-e12c-") as td:
        trace = Path(td)/"trace.jsonl"
        rows = [{"schema_version": 1, "kind": "C5_plant_truth_not_native_packets", "point_velocity_frame": "body", "dt_us": 20000}]
        for i in range(5):
            rows.append({"time_us": 1000000+i*20000, "sequence": i+1, "imu_valid": True,
                "position_world_m": [.001*i, .0001*i*i, .14], "velocity_world_mps": [.05, .01*i, 0],
                "gyro_body_radps": [.01*i, .02, .1], "rpy_rad": [.0002*i*i, .0004*i, .002*i],
                "specific_force_body_mps2": [0, 0, 9.8]})
        trace.write_text("".join(json.dumps(x)+"\n" for x in rows))
        data = subprocess.check_output([str(generator), "--export-motion-polynomials", str(trace), "--development-only"])
        report = audit(data, trace.read_bytes(), 1, policy, certify_flow=True)
        p.require(report["exact_endpoint_identities_checked"] == 48 and report["normalized_reference_C2_verified"]
                  and report["all_instantaneous_sensor_numeric_budgets_pass"] and report["flow_quadrature_error_certified"]
                  and not report["control_admission"], "continuous source scope")
        packets, truth = Path(td)/"packets.jsonl", Path(td)/"truth.jsonl"
        subprocess.check_output([str(generator), str(trace), str(packets), str(truth), "--development-only", "--imu-rate", "200"])
        witnesses = score_numeric_witnesses(report, data, trace.read_bytes(), truth.read_bytes(), packets.read_bytes())
        p.require(witnesses["all_numeric_witnesses_pass"] and witnesses["row_count"] == 17, "real producer residual witnesses")
        bad_truth = [json.loads(x) for x in truth.read_bytes().splitlines()]
        bad_truth[2]["alpha_body_radps2"][0] += .01
        bad_bytes = "".join(json.dumps(x)+"\n" for x in bad_truth).encode()
        p.require(not score_numeric_witnesses(report, data, trace.read_bytes(), bad_bytes, packets.read_bytes())["all_numeric_witnesses_pass"], "corrupt numeric witness accepted")
        # Force every original budget below the proved nonzero numerical error;
        # the tool reports failure instead of changing those limits.
        tight = json.loads(policy)
        for key in ("force_base_error_mps2", "gyro_base_error_radps", "attitude_base_error_rad", "range_base_error_m"):
            tight[key] = 1e-30
        p.require(not audit(data, trace.read_bytes(), 0, json.dumps(tight).encode())["all_instantaneous_sensor_numeric_budgets_pass"], "budget failure hidden")
    print("E12c continuous source/roundoff/quadrature self-test passed; physical/control qualification remain open")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("export", nargs="?", type=Path)
    parser.add_argument("--source-trace", type=Path)
    parser.add_argument("--depth", type=int, default=2, choices=range(5))
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--generator", type=Path)
    parser.add_argument("--witness-truth", type=Path)
    parser.add_argument("--witness-packets", type=Path)
    parser.add_argument("--certify-flow", action="store_true")
    args = parser.parse_args()
    policy = (p.HERE.parent.parent/"docs/testing-baselines/gates/native-gait-observer-development-v2.json").read_bytes()
    if args.self_test:
        p.require(args.generator is not None and args.export is None and args.source_trace is None, "self-test requires generator")
        self_test(args.generator, policy)
    else:
        p.require(args.export is not None and args.source_trace is not None and args.generator is None, "export and source required")
        p.require((args.witness_truth is None) == (args.witness_packets is None), "both witness files required")
        data, source = args.export.read_bytes(), args.source_trace.read_bytes()
        report = audit(data, source, args.depth, policy, args.certify_flow)
        if args.witness_truth is not None:
            report["numeric_witness_scoring"] = score_numeric_witnesses(report, data, source, args.witness_truth.read_bytes(), args.witness_packets.read_bytes())
        print(json.dumps(report, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OverflowError, OSError, subprocess.SubprocessError) as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(2)
