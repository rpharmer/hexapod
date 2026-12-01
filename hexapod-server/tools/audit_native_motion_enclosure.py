#!/usr/bin/env python3
"""E12b OFFLINE per-segment analytic normalized-quaternion/range/force audit.

Exact polynomial subdivision supplies outward-rounded interval Taylor jets.
Normalization uses a positive norm enclosure, never sampled extrema. All
quaternion product terms and both changing lever-arm cross products remain.
This does NOT certify binary64 normalization/force evaluation, inter-segment
continuity, measurement-error budgets or a complete observer motion contract.
"""
import argparse
from fractions import Fraction as F
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import audit_native_position_enclosure as p


def down(x):
    return -p.up(-x)


class I:
    """Outward binary64 endpoints; every arithmetic result checked as rational."""
    def __init__(self, lo=0, hi=None):
        lo = lo if isinstance(lo, F) else p.fraction(lo)
        hi = lo if hi is None else hi if isinstance(hi, F) else p.fraction(hi)
        p.require(lo <= hi, "reversed interval")
        self.lo, self.hi = p.fraction(down(lo)), p.fraction(p.up(hi))

    def __add__(self, other):
        other = as_i(other)
        return I(self.lo+other.lo, self.hi+other.hi)

    __radd__ = __add__

    def __neg__(self):
        return I(-self.hi, -self.lo)

    def __sub__(self, other):
        return self + -as_i(other)

    def __rsub__(self, other):
        return as_i(other) + -self

    def __mul__(self, other):
        other = as_i(other)
        values = [a*b for a in (self.lo, self.hi) for b in (other.lo, other.hi)]
        return I(min(values), max(values))

    __rmul__ = __mul__

    def __truediv__(self, other):
        other = as_i(other)
        p.require(other.lo > 0 or other.hi < 0, "interval division through zero")
        return self * I(1/other.hi, 1/other.lo)

    def square(self):
        return I(0 if self.lo <= 0 <= self.hi else min(self.lo**2, self.hi**2),
                 max(self.lo**2, self.hi**2))

    def abs_max(self):
        return max(abs(self.lo), abs(self.hi))


def as_i(x):
    return x if isinstance(x, I) else I(x)


def sqrt_endpoint(x, upper):
    p.require(x >= 0, "negative square root")
    y = math.sqrt(float(x))
    # The library's result is just an initial guess. Exact square comparisons
    # establish the directed result; libm correctness is not assumed.
    for _ in range(16):
        if (p.fraction(y)**2 >= x) if upper else (p.fraction(y)**2 <= x):
            return p.fraction(y)
        y = math.nextafter(y, math.inf if upper else -math.inf)
    raise ValueError("cannot enclose square root")


def root(x):
    return I(sqrt_endpoint(x.lo, False), sqrt_endpoint(x.hi, True))


def product(a, b):
    return [a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
            a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
            a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
            a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]]


def conjugate(q):
    return [q[0], -q[1], -q[2], -q[3]]


def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def norm_bound(v):
    return sqrt_endpoint(sum((x.abs_max()**2 for x in v), F(0)), True)


def matrix(q):
    w, x, y, z = q
    return [[1-2*(y.square()+z.square()), 2*(x*y-w*z), 2*(x*z+w*y)],
            [2*(x*y+w*z), 1-2*(x.square()+z.square()), 2*(y*z-w*x)],
            [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x.square()+y.square())]]


def rotate(r, v, transpose=False):
    return [sum(((r[j][i] if transpose else r[i][j])*v[j] for j in range(3)), I()) for i in range(3)]


def split(control):
    layer, left, right = list(control), [control[0]], [control[-1]]
    while len(layer) > 1:
        layer = [(a+b)/2 for a, b in zip(layer, layer[1:])]
        left.append(layer[0])
        right.append(layer[-1])
    return left, list(reversed(right))


def panel_ranges(power, dt, depth, max_order=3):
    # All four derivative orders use the SAME panel. Derivatives are in
    # seconds, not the subdivided parameter; no spurious dt rescaling.
    controls = []
    p.require(type(max_order) is int and 0 <= max_order <= 5, "unsupported polynomial derivative order")
    for order in range(max_order+1):
        for axis in range(len(power[0])):
            derivative = [(power[k][axis] if isinstance(power[k][axis], F) else p.fraction(power[k][axis]))*F(math.factorial(k), math.factorial(k-order))/dt**order
                          for k in range(order, 6)]
            controls.append(p.bernstein(derivative))
    def visit(c, remaining):
        if not remaining:
            n = len(power[0])
            flat = [I(min(x), max(x)) for x in c]
            yield [flat[k*n:(k+1)*n] for k in range(max_order+1)]
            return
        pairs = [split(x) for x in c]
        yield from visit([x[0] for x in pairs], remaining-1)
        yield from visit([x[1] for x in pairs], remaining-1)
    return visit(controls, depth)


def normalized_derivatives(raw):
    # Taylor coefficients = derivative / factorial. sqrt and quotient
    # recurrences retain changing coefficients to third order, rather than
    # differentiating a constant rotation or midpoint normalization.
    q = [[x/math.factorial(k) for x in raw[k]] for k in range(4)]
    sq = [sum((q[k][a].square() for a in range(4)), I()) if k == 0 else
          sum((q[j][a]*q[k-j][a] for j in range(k+1) for a in range(4)), I()) for k in range(4)]
    s = [root(sq[0])]
    p.require(s[0].lo > F(1, 2), "normalization not proved positive")
    for k in range(1, 4):
        s.append((sq[k]-sum((s[j]*s[k-j] for j in range(1, k)), I()))/(2*s[0]))
    normal = []
    for k in range(4):
        normal.append([(q[k][a]-sum((normal[j][a]*s[k-j] for j in range(k)), I()))/s[0] for a in range(4)])
    return [[x*math.factorial(k) for x in normal[k]] for k in range(4)], s[0].lo


def analytic_panel(position, orientation, geometry):
    (q, q1, q2, q3), lower_norm = normalized_derivatives(orientation)
    w = [2*x for x in product(conjugate(q), q1)[1:]]
    a = [2*(x+y) for x, y in zip(product(conjugate(q1), q1)[1:], product(conjugate(q), q2)[1:])]
    da = [2*(x+2*y+z) for x, y, z in zip(product(conjugate(q2), q1)[1:],
          product(conjugate(q1), q2)[1:], product(conjugate(q), q3)[1:])]
    r = matrix(q)
    accel = list(position[2])
    accel[2] = accel[2]+geometry["gravity_mps2"]
    body_force = rotate(r, accel, True)
    body_jerk = rotate(r, position[3], True)
    ri = [I(x) for x in geometry["imu_origin_body_m"]]
    # d(R^T a)/dt = R^T jerk - omega x R^T a.
    # d(alpha x r + omega x (omega x r))/dt retains BOTH products.
    terms = [body_jerk, [-x for x in cross(w, body_force)], cross(da, ri),
             cross(a, cross(w, ri)), cross(w, cross(a, ri))]
    force_rate = norm_bound([sum((x[j] for x in terms), I()) for j in range(3)])
    rs = [I(x) for x in geometry["sonar_origin_body_m"]]
    beam_body = [I(0), I(0), I(-1)]
    beam, offset = rotate(r, beam_body), rotate(r, rs)
    down_ray = -beam[2]
    p.require(down_ray.lo > F(1, 10), "downward ray not proved")
    height = position[0][2]+offset[2]
    p.require(height.lo > 0, "positive sonar height not proved")
    height_rate = position[1][2]+rotate(r, cross(w, rs))[2]
    down_rate = -rotate(r, cross(w, beam_body))[2]
    range_rate = (height_rate/down_ray-height*down_rate/(down_ray*down_ray)).abs_max()
    return {"minimum_raw_quaternion_norm": lower_norm, "attitude_rate_radps": norm_bound(w),
            "gyro_rate_radps2": norm_bound(a), "angular_jerk_radps3": norm_bound(da),
            "force_rate_mps3": force_rate, "range_rate_mps": range_rate}


def binary_product(a, b):
    # Same scalar expression order as the independent producer, with each
    # multiply/add/subtract individually reconstructed from exact rationals.
    mul, add, sub = p.times, p.plus, p.minus
    return [sub(sub(sub(mul(a[0], b[0]), mul(a[1], b[1])), mul(a[2], b[2])), mul(a[3], b[3])),
            sub(add(add(mul(a[0], b[1]), mul(a[1], b[0])), mul(a[2], b[3])), mul(a[3], b[2])),
            add(add(sub(mul(a[0], b[2]), mul(a[1], b[3])), mul(a[2], b[0])), mul(a[3], b[1])),
            add(sub(add(mul(a[0], b[3]), mul(a[1], b[2])), mul(a[2], b[1])), mul(a[3], b[0]))]


def endpoint_derivatives(k):
    q, w, a = p.vector(k, "quaternion", 4), [0]+p.vector(k, "omega"), [0]+p.vector(k, "alpha")
    q1 = [p.times(x, .5) for x in binary_product(q, w)]
    q2 = [p.times(p.plus(x, y), .5) for x, y in zip(binary_product(q1, w), binary_product(q, a))]
    return q, q1, q2


def load_verified_motion(data, source):
    """Shared source/operation validation; no enclosure, scorer or observer."""
    h, knots, segments, footer = p.decode(data, source, motion=True)
    geometry = h["geometry"]
    for key in ("body_from_imu_wxyz", "body_from_sonar_wxyz"):
        p.require(p.vector(geometry, key, 4) == [1, 0, 0, 0], "audit supports only declared identity sensor rotations")
    for key, expected in (("imu_origin_body_m", [.04, -.025, .04]), ("sonar_origin_body_m", [.02, -.01, .015])):
        p.require(p.vector(geometry, key) == expected, "source geometry mismatch")
    p.require(geometry["gravity_mps2"] == 9.80665, "source gravity mismatch")
    original = [json.loads(x) for x in source.splitlines()][1:]
    previous_q = None
    for i, k in enumerate(knots):
        p.require(p.vector(k, "omega") == p.vector(original[i], "gyro_body_radps"), "source gyro mismatch")
        roll, pitch, yaw = p.vector(original[i], "rpy_rad")
        # RPY transcendentals produce endpoint DATUMS; this is a source identity
        # cross-check, not a proof that libm evaluates exact sin/cos correctly.
        def axis(v, angle):
            half = p.divide(angle, 2)
            return [math.cos(half)]+[p.times(x, math.sin(half)) for x in v]
        q = binary_product(binary_product(axis([0, 0, 1], yaw), axis([0, 1, 0], pitch)), axis([1, 0, 0], roll))
        if previous_q is not None:
            dot = 0
            for x, y in zip(q, previous_q):
                dot = p.plus(dot, p.times(x, y))
            if dot < 0:
                q = [p.times(x, -1) for x in q]
        p.require(p.vector(k, "quaternion", 4) == q, "source quaternion reconstruction mismatch")
        previous_q = q
        l, r = knots[max(0, i-1)], knots[min(len(knots)-1, i+1)]
        inv = p.divide(1, p.duration(l, r))
        p.require(p.vector(k, "alpha") == [p.times(p.plus(x, p.times(y, -1)), inv)
                  for x, y in zip(r["omega"], l["omega"])], "endpoint alpha formation mismatch")
    verified = []
    for index, s in enumerate(segments, 1):
        p.require(s["type"] == "segment" and type(s["index"]) is int and s["index"] == index, "segment ordering mismatch")
        a, b = knots[index-1:index+1]
        dt = p.duration(a, b)
        p.require(s["dt_binary64"] == dt, "segment duration mismatch")
        c = [p.vector({"v": x}, "v", 4) for x in s["orientation_power"]]
        p.require(len(c) == 6, "quaternion polynomial dimension")
        da, db = endpoint_derivatives(a), endpoint_derivatives(b)
        for axis in range(4):
            expected = p.coefficients(*(v[axis] for v in (*da, *db)), dt)
            p.require([x[axis] for x in c] == expected, "quaternion coefficient formation mismatch")
        # Position coefficients are independently reconstructed as well. The
        # position-only auditor additionally checks its rounded evaluation.
        pc = [p.vector({"v": x}, "v") for x in s["power"]]
        p.require(len(pc) == 6, "position polynomial dimension")
        for axis in range(3):
            expected = p.coefficients(*(k[key][axis] for k in (a, b) for key in ("position", "velocity", "acceleration")), dt)
            p.require([x[axis] for x in pc] == expected, "position coefficient mismatch")
        verified.append((s, c, pc, dt))
    return h, knots, verified, footer


def audit(data, source, depth):
    p.require(type(depth) is int and 0 <= depth <= 6, "motion subdivision depth must be 0..6")
    started = time.monotonic()
    h, knots, verified, footer = load_verified_motion(data, source)
    geometry = h["geometry"]
    maxima, worst = {}, {}
    min_norm = F(2)
    for s, c, pc, dt in verified:
        index = s["index"]
        a, b = knots[index-1:index+1]
        for panel, (pos, ori) in enumerate(zip(panel_ranges(pc, p.fraction(dt), depth), panel_ranges(c, p.fraction(dt), depth))):
            result = analytic_panel(pos, ori, geometry)
            min_norm = min(min_norm, result.pop("minimum_raw_quaternion_norm"))
            for key, value in result.items():
                if value > maxima.get(key, F(-1)):
                    maxima[key] = value
                    worst[key] = {"segment": index, "panel": panel, "start_us": a["time_us"], "end_us": b["time_us"]}
    return {"kind": "E12b_analytic_segment_motion_enclosure_not_qualification", "schema_version": 1,
        "source_trace_sha256": h["source_trace_sha256"], "export_payload_sha256": footer["payload_sha256"],
        "forward_source_sha256": h["forward_source_sha256"], "generator_source_sha256": h["generator_source_sha256"],
        "auditor_source_sha256": p.digest(Path(__file__).read_bytes()),
        "position_auditor_source_sha256": p.digest(Path(p.__file__).read_bytes()),
        "subdivision_depth": depth, "segment_count": len(verified), "panel_count": len(verified)*2**depth,
        "minimum_raw_quaternion_norm": down(min_norm), "analytic_segment_bounds": {k: p.up(v) for k, v in maxima.items()},
        "worst_panels": worst, "nonzero_imu_lever_m": geometry["imu_origin_body_m"],
        "coefficient_formation_verified": True, "analytic_normalization_enclosed": True,
        "proof_scope": "continuous_analytic_curve_inside_each_segment_from_binary64_endpoint_datums",
        "binary64_normalized_state_evaluation_certified": False, "cross_segment_continuity_certified": False,
        "full_motion_envelope_certified": False, "original_model_replaced": False,
        "physical_motion_qualified": False, "control_admission": False, "observer_invoked": False,
        "physical_operations": False, "audit_elapsed_s": time.monotonic()-started}


def self_test(generator):
    x = I(F(-1, 3), F(2, 3))
    p.require(x.square().lo == 0 and x.square().hi >= F(4, 9), "interval square")
    for value in (F(0), F(1, 3), F(2), F(1000001, 1000000)):
        r = root(I(value))
        p.require(r.lo*r.lo <= value <= r.hi*r.hi, "verified square root")
    raw = [[I(1), I(0), I(0), I(0)]]+[[I(0)]*4 for _ in range(3)]
    n, lower = normalized_derivatives(raw)
    p.require(lower == 1 and n[0][0].lo == 1 and n[1][0].lo == 0, "static normalization")
    # Exact rotating quaternion derivatives at t=0 about Z, omega=2, alpha=0.
    rotating = [[I(1), I(0), I(0), I(0)], [I(0), I(0), I(0), I(1)],
                [I(-1), I(0), I(0), I(0)], [I(0), I(0), I(0), I(-1)]]
    derivatives, _ = normalized_derivatives(rotating)
    w = product(conjugate(derivatives[0]), derivatives[1])
    p.require(w[3].lo <= 1 <= w[3].hi, "rotating normalization")
    bad = [[I(0)]*4 for _ in range(4)]
    try:
        normalized_derivatives(bad)
    except ValueError:
        pass
    else:
        raise ValueError("singular normalization accepted")
    geometry = {"imu_origin_body_m": [.04, -.025, .04], "sonar_origin_body_m": [.02, -.01, .015], "gravity_mps2": 9.80665}
    position = [[I(0), I(0), I(.14)]]+[[I(0)]*3 for _ in range(3)]
    static = analytic_panel(position, raw, geometry)
    p.require(static["force_rate_mps3"] == 0 and static["range_rate_mps"] == 0, "static analytic rates")
    for scalar, accepted in ((F(51, 100), True), (F(49, 100), False)):
        small = [[I(scalar), I(0), I(0), I(0)]]+[[I(0)]*4 for _ in range(3)]
        try:
            normalized_derivatives(small)
        except ValueError:
            p.require(not accepted, "safe normalization rejected")
        else:
            p.require(accepted, "unsafe normalization accepted")
    horizontal = [[I(1), I(0), I(1), I(0)]]+[[I(0)]*4 for _ in range(3)]
    try:
        analytic_panel(position, horizontal, geometry)
    except ValueError:
        pass
    else:
        raise ValueError("horizontal sonar ray accepted")
    position[3][0] = I(3)
    p.require(analytic_panel(position, raw, geometry)["force_rate_mps3"] >= 3, "translational jerk")
    # Noncommuting q(t)=Rz(2t)Rx(3t) at zero. Body omega=(3,0,2),
    # alpha=(0,6,0), alpha_dot=(0,0,-18). Both lever derivative terms matter.
    noncommuting = [[I(1), I(0), I(0), I(0)], [I(0), I(F(3, 2)), I(0), I(1)],
                   [I(F(-13, 4)), I(0), I(3), I(0)],
                   [I(0), I(F(-63, 8)), I(0), I(F(-31, 4))]]
    position[3][0] = I(0)
    n, _ = normalized_derivatives(noncommuting)
    w = [2*x for x in product(conjugate(n[0]), n[1])[1:]]
    a = [2*(x+y) for x, y in zip(product(conjugate(n[1]), n[1])[1:], product(conjugate(n[0]), n[2])[1:])]
    da = [2*(x+2*y+z) for x, y, z in zip(product(conjugate(n[2]), n[1])[1:],
          product(conjugate(n[1]), n[2])[1:], product(conjugate(n[0]), n[3])[1:])]
    for enclosure, expected in zip(w+a+da, [3, 0, 2, 0, 6, 0, 0, 0, -18]):
        p.require(enclosure.lo <= expected <= enclosure.hi, "noncommuting angular derivatives")
    lever = [I(x) for x in geometry["imu_origin_body_m"]]
    expected_terms = [[-x for x in cross([I(3), I(0), I(2)], [I(0), I(0), I(9.80665)])],
        cross([I(0), I(0), I(-18)], lever),
        cross([I(0), I(6), I(0)], cross([I(3), I(0), I(2)], lever)),
        cross([I(3), I(0), I(2)], cross([I(0), I(6), I(0)], lever))]
    expected = norm_bound([sum((x[j] for x in expected_terms), I()) for j in range(3)])
    result = analytic_panel(position, noncommuting, geometry)
    p.require(result["force_rate_mps3"] >= expected and float(result["force_rate_mps3"]) <= float(expected)*(1+1e-12),
              "noncommuting force-rate/lever terms")
    with tempfile.TemporaryDirectory(prefix="native-e12-motion-") as td:
        source = Path(td)/"trace.jsonl"
        rows = [{"schema_version": 1, "kind": "C5_plant_truth_not_native_packets", "point_velocity_frame": "body", "dt_us": 5000}]
        for i in range(5):
            rows.append({"time_us": 1000000+i*5000, "sequence": i+1, "imu_valid": True,
                "position_world_m": [i*.001, .0001*i*i, .14], "velocity_world_mps": [.2, .04*i, 0],
                "gyro_body_radps": [.01*i, .02, .1], "rpy_rad": [.00005*i*i, .0001*i, .0005*i],
                "specific_force_body_mps2": [0, 0, 9.8]})
        source.write_text("".join(json.dumps(x)+"\n" for x in rows))
        data = subprocess.check_output([str(generator), "--export-motion-polynomials", str(source), "--development-only"])
        report = audit(data, source.read_bytes(), 2)
        p.require(report["minimum_raw_quaternion_norm"] > .5 and not report["full_motion_envelope_certified"], "motion proof scope")
        changed = [json.loads(x) for x in data.splitlines()]
        changed[6]["orientation_power"][2][1] += .001
        payload = b"".join((json.dumps(x)+"\n").encode() for x in changed[:-1])
        corrupt = payload+(json.dumps({"type": "integrity", "payload_sha256": p.digest(payload)})+"\n").encode()
        try:
            audit(corrupt, source.read_bytes(), 2)
        except ValueError:
            pass
        else:
            raise ValueError("altered quaternion accepted")
    print("E12 analytic-segment motion self-test passed; not full motion/control admission")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("export", nargs="?", type=Path)
    parser.add_argument("--source-trace", type=Path)
    parser.add_argument("--depth", type=int, default=2, choices=range(7))
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--generator", type=Path)
    args = parser.parse_args()
    if args.self_test:
        p.require(args.generator is not None and args.export is None and args.source_trace is None, "self-test requires generator")
        self_test(args.generator)
    else:
        p.require(args.export is not None and args.source_trace is not None and args.generator is None, "export and source required")
        print(json.dumps(audit(args.export.read_bytes(), args.source_trace.read_bytes(), args.depth), allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OverflowError, OSError, subprocess.SubprocessError) as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(2)
