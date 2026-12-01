#!/usr/bin/env python3
"""E12 independent position-only enclosure, exact rationals, no estimator.

Inputs are binary64 endpoint data of the explicitly defined synthetic curve.
This checks coefficient formation before doing exact Bernstein subdivision;
it does NOT trust a rounded control polygon. The continuous polynomial bound
and the extra bound on the generator's rounded acceleration evaluation are
reported separately. Neither is a full orientation/force/range certificate.
"""
import argparse
import copy
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import time

EPS = F(1, 2**53)
HALF_SUBNORMAL = F(1, 2**1075)
HERE = Path(__file__).resolve().parent


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(x):
    require(type(x) in (int, float) and math.isfinite(x), "nonfinite/nonnumeric input")
    y = float(x)
    require(math.isfinite(y), "not binary64 finite")
    return y


def fraction(x):
    return F.from_float(number(x))


def rn(x):
    """Nearest-even binary64 from an exact operation; overflow is rejection."""
    y = float(x)
    require(math.isfinite(y), "binary64 operation overflow")
    return y


def plus(a, b):
    return rn(fraction(a) + fraction(b))


def minus(a, b):
    return rn(fraction(a) - fraction(b))


def times(a, b):
    return rn(fraction(a) * fraction(b))


def divide(a, b):
    require(b != 0, "zero divisor")
    return rn(fraction(a) / fraction(b))


def up(x):
    y = rn(x)
    if fraction(y) < x:
        y = math.nextafter(y, math.inf)
    require(math.isfinite(y), "outward conversion overflow")
    return y


def vector(row, key, count=3):
    x = row[key]
    require(type(x) is list and len(x) == count, "vector dimension mismatch")
    return [number(v) for v in x]


def duration(a, b):
    d = b["time_us"] - a["time_us"]
    require(0 < d <= 2**53, "unsupported segment time")
    return times(d, 1e-6)


def coefficients(p0, v0, a0, p1, v1, a1, dt):
    """Independent replay of the scalar C++ coefficient operation schedule."""
    c0, c1 = p0, times(dt, v0)
    c2 = times(times(times(.5, dt), dt), a0)
    d = minus(minus(minus(p1, c0), c1), c2)
    v = minus(minus(times(dt, v1), c1), times(2, c2))
    a = minus(times(times(dt, dt), a1), times(2, c2))
    return [c0, c1, c2, plus(minus(times(10, d), times(4, v)), times(.5, a)),
            minus(plus(times(-15, d), times(7, v)), a),
            plus(minus(times(6, d), times(3, v)), times(.5, a))]


def ideal_coefficients(p0, v0, a0, p1, v1, a1, dt):
    c0, c1, c2 = p0, dt*v0, dt*dt*a0/2
    d, v, a = p1-c0-c1-c2, dt*v1-c1-2*c2, dt*dt*a1-2*c2
    return [c0, c1, c2, 10*d-4*v+a/2, -15*d+7*v-a, 6*d-3*v+a/2]


def evaluate_acceleration(c, u, dt):
    n = plus(times(2, c[2]), times(u, plus(times(6, c[3]),
        times(u, plus(times(12, c[4]), times(times(u, 20), c[5]))))))
    return divide(n, times(dt, dt))


def bernstein(power):
    n = len(power)-1
    return [sum((power[k]*F(math.comb(j, k), math.comb(n, k))
                 for k in range(j+1)), F(0)) for j in range(n+1)]


def subdivided_abs_bound(control, depth):
    if not depth:
        return max(map(abs, control))
    layer = list(control)
    left, right = [layer[0]], [layer[-1]]
    while len(layer) > 1:
        layer = [(a+b)/2 for a, b in zip(layer, layer[1:])]
        left.append(layer[0])
        right.append(layer[-1])
    return max(subdivided_abs_bound(left, depth-1),
               subdivided_abs_bound(list(reversed(right)), depth-1))


def round_error(magnitude):
    # Universal absolute RN bound also covers gradual underflow. Restrict
    # intermediate magnitudes away from overflow before using this formula.
    require(magnitude < fraction(sys.float_info.max)/2, "unsafe intermediate magnitude")
    return EPS*magnitude + HALF_SUBNORMAL


def evaluation_error(c, dt):
    """All u in [0,1], explicit Horner rounding + rounded dt*dt divisor.

    Each pair is (bound on exact magnitude, bound on accumulated error).
    Every operation's new rounding uses magnitude+inherited error. Clamped
    u is any binary64 in [0,1], so no exact-timestamp assumption is required.
    """
    def scaled_coefficient(k, scale):
        mag = abs(F(scale)*c[k])
        return mag, round_error(mag)

    # C++ spells the innermost product u*20*c5 (left associative), not
    # u*(20*c5). Its first multiplication error is scaled by |c5|.
    mag = 20*abs(c[5])
    err = round_error(F(20))*abs(c[5])
    err += round_error(mag+err)
    for k, scale in ((4, 12), (3, 6), (2, 2)):
        cmag, cerr = scaled_coefficient(k, scale)
        mag += cmag
        err += cerr
        err += round_error(mag+err)
        if k > 2:
            err += round_error(mag+err)  # multiplication by |u|<=1
    exact_d = dt*dt
    rounded_d = fraction(rn(exact_d))
    require(rounded_d > 0, "underflowed timestep square")
    return err/rounded_d + mag*abs(1/rounded_d-1/exact_d) + round_error((mag+err)/rounded_d)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def decode(data, source, motion=False):
    lines = data.splitlines(keepends=True)
    require(len(lines) >= 5 and all(x.endswith(b"\n") for x in lines), "truncated export")
    def pairs(items):
        require(len(dict(items)) == len(items), "duplicate JSON key")
        return dict(items)
    rows = [json.loads(x, object_pairs_hook=pairs,
                       parse_constant=lambda _: (_ for _ in ()).throw(ValueError("nonfinite JSON"))) for x in lines]
    h, footer = rows[0], rows[-1]
    require(footer == {"type": "integrity", "payload_sha256": digest(b"".join(lines[:-1]))}, "payload checksum mismatch")
    expected_kind = "E12_motion_polynomial_export_not_qualification" if motion else "E12_position_polynomial_export_not_qualification"
    require(h["schema_version"] == 1 and h["kind"] == expected_kind, "unsupported export")
    require(h["arithmetic"] == "IEEE754_binary64_nearest_even_no_contraction", "unsupported arithmetic")
    expected_scope = "position_and_orientation_binary64_endpoint_inputs_not_physical_motion" if motion else "position_only_binary64_endpoint_inputs_not_physical_motion"
    require(h["scope"] == expected_scope, "wrong proof scope")
    for key in ("full_motion_envelope_certified", "observer_invoked", "control_admission", "physical_operations"):
        require(h[key] is False, "authority/scope label changed")
    require(h["generator_source_sha256"] == digest((HERE/"generate_native_gait_packets.cpp").read_bytes()), "generator source mismatch")
    require(h["forward_source_sha256"] == digest((HERE/"support/native_gait_forward.hpp").read_bytes()), "forward source mismatch")
    require(h["source_trace_sha256"] == digest(source), "trace source mismatch")
    nc, ns = h["knot_count"], h["segment_count"]
    require(type(nc) is int and type(ns) is int and nc == ns+1 and ns > 0 and len(rows) == nc+ns+2, "export count mismatch")
    knots, segments = rows[1:nc+1], rows[nc+1:-1]
    original = [json.loads(x) for x in source.splitlines()]
    require(original[0]["kind"] == "C5_plant_truth_not_native_packets" and original[0]["point_velocity_frame"] == "body", "wrong trace kind/frame")
    require(type(original[0]["schema_version"]) is int and original[0]["schema_version"] == 1, "trace version")
    require(type(original[0]["dt_us"]) is int and original[0]["dt_us"] > 0, "trace period")
    require(len(original) == nc+1, "source knot count mismatch")
    for i, k in enumerate(knots):
        require(k["type"] == "knot" and type(k["time_us"]) is int and 0 < k["time_us"] <= 2**53
                and type(k["sequence"]) is int and k["sequence"] > 0, "invalid knot identity")
        require(k["time_us"] == original[i+1]["time_us"] and k["sequence"] == original[i+1]["sequence"], "source identity mismatch")
        require(original[i+1]["imu_valid"] is True, "invalid source IMU")
        require(vector(k, "position") == vector(original[i+1], "position_world_m") and
                vector(k, "velocity") == vector(original[i+1], "velocity_world_mps"), "source position/velocity mismatch")
        vector(k, "acceleration")
        require(k["start_seconds_binary64"] == times(k["time_us"], 1e-6), "time mapping mismatch")
        if i:
            require(k["time_us"]-knots[i-1]["time_us"] == original[0]["dt_us"] and k["sequence"] > knots[i-1]["sequence"], "reordered/nonuniform knots")
    for i, k in enumerate(knots):
        l, r = knots[max(0, i-1)], knots[min(nc-1, i+1)]
        inv = divide(1, duration(l, r))
        expected = [times(plus(r["velocity"][axis], times(l["velocity"][axis], -1)), inv) for axis in range(3)]
        require(k["acceleration"] == expected, "endpoint acceleration formation mismatch")
    return h, knots, segments, footer


def audit(data, source, depth):
    require(type(depth) is int and 0 <= depth <= 8, "subdivision depth must be 0..8")
    started = time.monotonic()
    h, knots, segments, footer = decode(data, source)
    maxima = [F(0)]*3
    whole = [F(0)]*3
    rounded = [F(0)]*3
    formation_error = F(0)
    timebase_error = F(0)
    eval_error = F(0)
    worst, checked_samples = None, 0
    bounds = []
    for index, s in enumerate(segments, 1):
        require(s["type"] == "segment" and type(s["index"]) is int and s["index"] == index, "invalid segment identity")
        a, b = knots[index-1:index+1]
        dt = duration(a, b)
        require(number(s["dt_binary64"]) == dt, "segment duration mismatch")
        require(type(s["power"]) is list and len(s["power"]) == 6, "polynomial dimension mismatch")
        c = [vector({"p": x}, "p") for x in s["power"]]
        segment_bounds = []
        for axis in range(3):
            endpoints = [a["position"][axis], a["velocity"][axis], a["acceleration"][axis],
                         b["position"][axis], b["velocity"][axis], b["acceleration"][axis]]
            scalar = [x[axis] for x in c]
            require(scalar == coefficients(*endpoints, dt), "coefficient formation mismatch")
            exact_c = list(map(fraction, scalar))
            exact_dt = fraction(dt)
            raw = [exact_c[k]*((k-1)*k) for k in range(2, 6)]
            control = bernstein(raw)
            bound = subdivided_abs_bound(control, depth)/(exact_dt*exact_dt)
            unrefined = max(map(abs, control))/(exact_dt*exact_dt)
            er = evaluation_error(exact_c, exact_dt)
            ideal = ideal_coefficients(*map(fraction, endpoints), exact_dt)
            formation = sum((abs(exact_c[k]-ideal[k])*k*(k-1) for k in range(2, 6)), F(0))/(exact_dt*exact_dt)
            # Compare the ideal Hermite input construction at integer-microsecond
            # dt with the one at rounded dt, not just an assumed scale factor.
            physical_dt = F(b["time_us"]-a["time_us"], 1000000)
            ideal_time = ideal_coefficients(*map(fraction, endpoints), physical_dt)
            time_error = sum((abs(ideal[k]/exact_dt**2-ideal_time[k]/physical_dt**2)*k*(k-1) for k in range(2, 6)), F(0))
            formation_error = max(formation_error, formation)
            timebase_error = max(timebase_error, time_error)
            eval_error = max(eval_error, er)
            if axis < 2 and bound > max(maxima[:2]):
                worst = {"segment": index, "axis": axis, "start_us": a["time_us"], "end_us": b["time_us"]}
            maxima[axis] = max(maxima[axis], bound)
            whole[axis] = max(whole[axis], unrefined)
            rounded[axis] = max(rounded[axis], bound+er)
            segment_bounds.append(up(bound+er))
        require(type(s["samples"]) is list and len(s["samples"]) == 5, "evaluation witness count")
        for sample, expected_u in zip(s["samples"], (0., .125, .5, .875, 1.)):
            require(number(sample["u"]) == expected_u, "evaluation witness parameter")
            actual = vector(sample, "acceleration")
            for axis in range(3):
                expected = evaluate_acceleration([x[axis] for x in c], expected_u, dt)
                require(actual[axis] == expected, "evaluation operation mismatch")
                require(abs(fraction(expected)) <= fraction(segment_bounds[axis]), "evaluation outside proved enclosure")
                checked_samples += 1
        bounds.append({"segment": index, "evaluated_acceleration_abs_component_mps2": segment_bounds})
    return {"kind": "E12_independent_position_enclosure_not_qualification", "schema_version": 1,
        "source_trace_sha256": h["source_trace_sha256"], "export_payload_sha256": footer["payload_sha256"],
        "forward_source_sha256": h["forward_source_sha256"], "generator_source_sha256": h["generator_source_sha256"],
        "auditor_source_sha256": digest(Path(__file__).read_bytes()), "subdivision_depth": depth,
        "segment_count": len(segments), "binary64_evaluation_witnesses": checked_samples,
        "whole_hull_acceleration_abs_components_mps2": list(map(up, whole)),
        "polynomial_acceleration_abs_components_mps2": list(map(up, maxima)),
        "evaluated_acceleration_abs_components_mps2": list(map(up, rounded)),
        "planar_evaluated_acceleration_mps2": up(max(rounded[:2])),
        "max_horner_and_divisor_rounding_error_mps2": up(eval_error),
        "max_coefficient_formation_effect_mps2": up(formation_error),
        "max_integer_vs_binary64_dt_effect_mps2": up(timebase_error),
        "time_mapping_scope": "any_clamped_binary64_u_in_0_1_all_segments_not_exact_timestamps",
        "coefficient_formation_verified": True, "position_arithmetic_enclosure_verified": True,
        "quaternion_normalization_certified": False, "force_rate_certified": False,
        "full_motion_envelope_certified": False, "original_model_replaced": False,
        "physical_motion_qualified": False, "control_admission": False, "observer_invoked": False,
        "physical_operations": False, "worst_planar_segment": worst,
        "segments": bounds, "audit_elapsed_s": time.monotonic()-started}


def self_test(generator):
    # Known interior extrema, endpoints, cancellation and subdivision behavior.
    p = [F(0), F(4), F(-4), F(0)]  # 4u(1-u), maximum 1 at u=1/2.
    require(subdivided_abs_bound(bernstein(p), 0) == F(4, 3), "whole hull analytic test")
    for depth in range(1, 7):
        require(subdivided_abs_bound(bernstein(p), depth) == 1, "interior extremum test")
        require(subdivided_abs_bound(bernstein([-x for x in p]), depth) == 1, "negative extremum test")
    require(subdivided_abs_bound(bernstein([F(2), F(0), F(0), F(0)]), 4) == 2, "constant acceleration")
    rng = random.Random(1201)
    for _ in range(80):
        c = [F.from_float(rng.uniform(-100, 100)) for _ in range(6)]
        dt = fraction(.005)
        bound = subdivided_abs_bound(bernstein([c[k]*k*(k-1) for k in range(2, 6)]), 2)/dt**2
        er = evaluation_error(c, dt)
        for u in (0., .125, .5, .875, 1.):
            runtime = fraction(evaluate_acceleration(list(map(float, c)), u, float(dt)))
            exact = sum((c[k]*k*(k-1)*fraction(u)**(k-2) for k in range(2, 6)), F(0))/dt**2
            require(abs(runtime-exact) <= er and abs(runtime) <= bound+er, "rounded Horner error test")
    require(up(F(1, 3)) >= F(1, 3) and fraction(up(F(1, 3))) >= F(1, 3), "outward conversion")
    require(rn(F(1)+EPS) == 1 and rn(F(1)+3*EPS) == 1+4*float(EPS), "nearest-even ties")
    require(round_error(F(0)) == HALF_SUBNORMAL, "subnormal budget")
    # Real producer/checker integration; only temporary synthetic input files.
    with tempfile.TemporaryDirectory(prefix="native-e12-position-") as td:
        trace = Path(td)/"trace.jsonl"
        rows = [{"schema_version": 1, "kind": "C5_plant_truth_not_native_packets", "point_velocity_frame": "body", "dt_us": 5000}]
        for i in range(5):
            rows.append({"time_us": 1000000+i*5000, "sequence": i+1, "imu_valid": True,
                "position_world_m": [1e8+i*.001, (-1)**i*1e-5, .14],
                "velocity_world_mps": [.2, .01*i, 0], "gyro_body_radps": [0, 0, .1],
                "rpy_rad": [0, 0, .0005*i], "specific_force_body_mps2": [0, 0, 9.8]})
        trace.write_text("".join(json.dumps(x)+"\n" for x in rows))
        source = trace.read_bytes()
        data = subprocess.check_output([str(generator), "--export-position-polynomials", str(trace), "--development-only"])
        result = audit(data, source, 4)
        require(result["segment_count"] == 4 and result["binary64_evaluation_witnesses"] == 60 and
                result["max_coefficient_formation_effect_mps2"] > 0 and
                not result["full_motion_envelope_certified"] and not result["control_admission"], "integration/cancellation scope")
        parsed = [json.loads(x) for x in data.splitlines()]
        def encoded(changed):
            payload = b"".join((json.dumps(x)+"\n").encode() for x in changed[:-1])
            return payload+(json.dumps({"type": "integrity", "payload_sha256": digest(payload)})+"\n").encode()
        def reject(mutator):
            changed = copy.deepcopy(parsed)
            mutator(changed)
            try:
                audit(encoded(changed), source, 2)
            except (ValueError, KeyError, TypeError, OverflowError):
                return
            raise ValueError("modified export incorrectly accepted")
        reject(lambda r: r[6]["power"][3].__setitem__(0, r[6]["power"][3][0]+.001))
        reject(lambda r: r[6]["samples"][0]["acceleration"].__setitem__(1, 1000))
        reject(lambda r: r[6].__setitem__("index", 2))
        reject(lambda r: r[6].__setitem__("dt_binary64", .006))
        reject(lambda r: r[1]["acceleration"].__setitem__(0, .1))
        reject(lambda r: r[1].__setitem__("start_seconds_binary64", 0))
        reject(lambda r: r[0].__setitem__("forward_source_sha256", "0"*64))
        reject(lambda r: r[0].__setitem__("control_admission", True))
        reject(lambda r: r[6]["power"].pop())
        reject(lambda r: r[6]["power"][0].__setitem__(0, float("nan")))
        reject(lambda r: r[6]["power"][0].__setitem__(0, True))
        for bad in (data[:-3], data.replace(b'"segment"', b'"segmenT"', 1)):
            try:
                audit(bad, source, 2)
            except (ValueError, KeyError):
                continue
            raise ValueError("truncated/corrupt export accepted")
    print("E12 position enclosure self-test passed; no full-motion/control admission")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("export", nargs="?", type=Path)
    parser.add_argument("--source-trace", type=Path)
    parser.add_argument("--depth", type=int, default=6, choices=range(9))
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--generator", type=Path)
    args = parser.parse_args()
    if args.self_test:
        require(args.generator is not None and args.export is None and args.source_trace is None, "self-test requires only generator")
        self_test(args.generator)
    else:
        require(args.export is not None and args.source_trace is not None and args.generator is None, "export and --source-trace required")
        print(json.dumps(audit(args.export.read_bytes(), args.source_trace.read_bytes(), args.depth), allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OverflowError, OSError, subprocess.SubprocessError) as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(2)
