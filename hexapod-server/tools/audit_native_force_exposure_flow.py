#!/usr/bin/env python3
"""E21 exact analytic source and all-query interval audit; no hardware admission.

The source is a continuous polynomial, not inferred from endpoint samples.
Fraction comparisons certify the emitted binary64 impulse error and query
containment without a scoring epsilon. This is not the retained C2 gait pilot.
"""
import argparse
import copy
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
GATES = ROOT / "docs/testing-baselines/gates"
POLICIES = [GATES / "native-force-exposure-flow-development-v1.json",
            GATES / "native-force-exposure-fixed-attitude-development-v1.json"]
COMPILED_SOURCES = sorted((ROOT / "hexapod-server/include/observation").rglob("*.hpp")) + [
    ROOT / "hexapod-server/tests/test_native_force_exposure_flow.cpp",
    ROOT / "hexapod-server/tests/support/native_qualification_adapter.hpp",
    ROOT / "hexapod-server/tests/support/native_qualification_forward.hpp",
    ROOT / "hexapod-server/tools/support/native_gait_forward.hpp"]
SOURCES = [Path(__file__), *COMPILED_SOURCES, *POLICIES]


def digest(data):
    return hashlib.sha256(data).hexdigest()


def require(ok, message):
    if not ok:
        raise ValueError(message)


def number(x):
    require(type(x) in (int, float) and math.isfinite(x), "non-finite/non-numeric value")
    return F(x)


def box(value):
    require(type(value) is list and len(value) == 2, "invalid interval")
    lo, hi = map(number, value)
    require(lo <= hi, "reversed interval")
    return lo, hi


def audit(data):
    require(data["kind"] == "E21_analytic_force_exposure_flow_not_qualification", "wrong report type")
    for flag in ("hardware_io", "control_authority", "native_qualified", "uncertainty_qualified"):
        require(data[flag] is False, "scope/authority changed")
    require(len(data["models"]) == 2, "model comparison incomplete")
    compiled = {str(p.relative_to(ROOT)): digest(p.read_bytes()) for p in COMPILED_SOURCES}
    require(data["compiled_source_sha256"] == compiled, "stale binary/compiled source manifest mismatch")
    base = json.loads(POLICIES[0].read_bytes())
    require(base["profile_revision"] == 1221 and base["period_us"] == 5000 and base["flow_duration_us"] == 20000
            and base["query_delay_us"] == 2000 and base["acceleration_peak_mps2"] == 9.5,
            "analytic source declaration changed")
    amp, h, T, u = F(19, 2), F(1, 200), F(1, 50), F(2, 5)
    gravity = F(9.80665)  # source uses this exact binary64 constant
    require(amp**2 + gravity**2 < F(base["true_specific_force_norm_bound_mps2"])**2,
            "source force norm exceeds declaration")
    require(4*amp/h < F(base["force_rate_bound_mps3"]), "analytic force derivative bound fails")
    # Integrating four quadratic pulses gives zero net displacement:
    # initial velocity=-A*T/3; velocity increases 2*A*h/3 per cell.
    displacement = sum((-amp*T/3 + k*2*amp*h/3)*h + amp*h*h/3 for k in range(4))
    require(displacement == 0, "analytic optical-flow integral not zero")
    results = []
    for model, policy in zip(data["models"], POLICIES):
        declaration = json.loads(policy.read_bytes())
        require(model["profile_revision"] == declaration["profile_revision"], "wrong profile")
        require(model["declaration_sha256"] == digest(policy.read_bytes()), "declaration checksum mismatch")
        if model["profile_revision"] == 1222:
            require(declaration["base_sha256"] == digest(POLICIES[0].read_bytes()), "fixed-attitude parent mismatch")
            require(declaration["attitude_rate_bound_radps"] == declaration["angular_acceleration_bound_radps2"] == 0,
                    "fixed-attitude assumption changed")
        require(len(model["queries"]) == 64, "missing/extra query")
        seen, ambiguous = set(), 0
        peak_width = [F(0), F(0)]
        budget_widths = {kind: {key: [F(0)]*length for key, length in
                          (("matrix", 4), ("angle", 2), ("offset", 2), ("motion", 2), ("after", 2))}
                         for kind in ("instantaneous_budget", "exposure_budget")}
        peak_source_error_squared = F(0)
        for query in model["queries"]:
            cycle, sign = query["cycle"], query["sign"]
            require(type(cycle) is int and 0 <= cycle < 32 and sign in (-1, 1), "bad query identity")
            require((cycle, sign) not in seen, "duplicate query")
            seen.add((cycle, sign))
            require(query["now_us"] == 1022000 + cycle*20000, "changed query time")
            require(query["imu_origin_body_m"] == [.04, -.025, .04], "nonzero IMU origin changed")
            A = amp*sign*(-1 if cycle % 2 else 1)
            next_A = -A
            truth = -next_A*T/3 + next_A*h*(2*u*u - 4*u**3/3)
            require(len(query["sensor_axis_integrals_mps"]) == 4, "missing source exposure")
            for values in query["sensor_axis_integrals_mps"]:
                require(len(values) == 3, "bad force dimension")
                error_squared = sum((number(v)-exact)**2 for v, exact in zip(values, (2*A*h/3, F(0), gravity*h)))
                require(error_squared <= F(base["integral_norm_error_mps"])**2, "uncertified source impulse error")
                peak_source_error_squared = max(peak_source_error_squared, error_squared)
            for key in ("instantaneous_planar", "with_exposure_planar"):
                require(len(query[key]) == 2, "planar output missing")
                for axis, value in enumerate(query[key]):
                    lo, hi = box(value)
                    exact = truth if axis == 0 else F(0)
                    require(lo <= exact <= hi, "exact rational chassis reference excluded")
            for kind, fields in budget_widths.items():
                require(set(query[kind]) == set(fields), "incomplete algebra budget")
                for key, widths in fields.items():
                    require(len(query[kind][key]) == len(widths), "wrong budget dimension")
                    for axis, value in enumerate(query[kind][key]):
                        lo, hi = box(value)
                        widths[axis] = max(widths[axis], hi-lo)
            a, b = box(query["instantaneous"]), box(query["with_exposure"])
            require(query["instantaneous"] == query["instantaneous_planar"][0]
                    and query["with_exposure"] == query["with_exposure_planar"][0], "inconsistent output views")
            require(a[0] <= -truth <= a[1], "instantaneous input spuriously distinguishes alias")
            require(a[0] <= b[0] <= b[1] <= a[1], "discarded original constraint")
            require(b[1]-b[0] < (a[1]-a[0])*F(9, 10), "no exposure contraction")
            ambiguous += b[0] <= -truth <= b[1]
            peak_width[0] = max(peak_width[0], a[1]-a[0])
            peak_width[1] = max(peak_width[1], b[1]-b[0])
        require(ambiguous == model["opposite_alias_still_contained_queries"], "ambiguity count mismatch")
        require(float(peak_width[0]) == model["maximum_instantaneous_width_mps"]
                and float(peak_width[1]) == model["maximum_exposure_width_mps"], "width summary mismatch")
        if model["profile_revision"] == 1222:
            require(ambiguous == 0, "fixed-attitude conditional model fails its pair screen")
        require(number(model["compute_p99_us"]) > 0, "invalid cost report")
        results.append({"profile_revision": model["profile_revision"], "queries_scored": len(seen),
                        "maximum_widths_mps": list(map(float, peak_width)),
                        "opposite_alias_still_contained_queries": ambiguous,
                        "source_error_squared_exact": str(peak_source_error_squared),
                        "maximum_algebra_budget_widths": {kind: {key: list(map(float, values)) for key, values in fields.items()}
                                                          for kind, fields in budget_widths.items()},
                        "compute_p99_us": model["compute_p99_us"]})
    return {"kind": "E21_exact_analytic_source_audit_not_qualification", "models": results,
            "source_error_check": "exact rational norm; no sampled quadrature estimate",
            "reference_check": "all 128 queries, both planar axes, exact rational containment; no epsilon",
            "hardware_semantics_verified": False, "native_qualified": False, "control_authority": False}


def negative_tests(data):
    for kind in range(8):
        bad = copy.deepcopy(data)
        model = bad["models"][0]
        query = model["queries"][0]
        if kind == 0:
            model["queries"].pop()
        if kind == 1:
            model["queries"][1] = copy.deepcopy(query)
        if kind == 2:
            query["sensor_axis_integrals_mps"][0][0] += 1e-3
        if kind == 3:
            model["declaration_sha256"] = "0"*64
        if kind == 4:
            query["with_exposure_planar"][1] = [1, 2]
        if kind == 5:
            bad["control_authority"] = True
        if kind == 6:
            query["now_us"] += 1
        if kind == 7:
            bad["compiled_source_sha256"].pop(next(iter(bad["compiled_source_sha256"])))
        try:
            audit(bad)
        except ValueError:
            continue
        raise ValueError("negative audit accepted malformed report")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--replay", type=Path, help="test_native_force_exposure_flow binary, no device I/O")
    source.add_argument("--report-input", type=Path)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    before = {str(p.relative_to(ROOT)): digest(p.read_bytes()) for p in SOURCES}
    raw = subprocess.check_output([str(args.replay.resolve())]) if args.replay else args.report_input.read_bytes()
    data = json.loads(raw, parse_constant=lambda _: (_ for _ in ()).throw(ValueError("non-finite JSON")))
    report = audit(data)
    if args.self_test:
        negative_tests(data)
    after = {str(p.relative_to(ROOT)): digest(p.read_bytes()) for p in SOURCES}
    require(before == after, "audit source changed during run")
    report["source_sha256"] = before
    report["input_sha256"] = digest(raw)
    if args.replay:
        report["replay_sha256"] = digest(args.replay.read_bytes())
    report["negative_schema_checks"] = 8 if args.self_test else 0
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OSError, subprocess.CalledProcessError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(1)
